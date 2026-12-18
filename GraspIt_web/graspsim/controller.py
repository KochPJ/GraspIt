from omni.isaac.motion_generation import (
    LulaTaskSpaceTrajectoryGenerator,
    LulaKinematicsSolver,
    ArticulationTrajectory
)
from omni.isaac.core.controllers.articulation_controller import ArticulationController
import curobo
print('Version: ', curobo.__version__)
from curobo.geom.types import WorldConfig
from curobo.types.base import TensorDeviceType
from curobo.geom.sdf.world import CollisionCheckerType

from curobo.wrap.reacher.motion_gen import (
    MotionGen,
    MotionGenConfig,
    MotionGenPlanConfig,
    MotionGenResult
)
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation as R
from omni.isaac.core.utils.rotations import euler_angles_to_quat, rot_matrix_to_quat, quat_to_euler_angles, matrix_to_euler_angles
import lula
from omni.isaac.core.utils.extensions import get_extension_path_from_name
import os

from curobo.util.logger import log_error
from curobo.util_file import load_yaml
from curobo.util.usd_helper import UsdHelper
from curobo.types.state import JointState
from curobo.types.math import Pose
from curobo.wrap.reacher.types import ReacherSolveType
from curobo.rollout.cost.pose_cost import PoseCostMetric

from omni.isaac.core.utils.rotations import quat_to_rot_matrix
from omni.isaac.core.articulations import Articulation
from omni.isaac.core.utils.types import ArticulationAction, JointsState
from utils import get_robot_cfg, get_current_stage
from robot import RobotSpec, resolve_extension_path
import camera_mount
import esdf
import gpu_memory
import grasp_files
import motion_gen_settings
from constants import IK_MAX_JUMP, IK_ORIENTATION_TOLERANCE, IK_POSITION_TOLERANCE, PHYSICS_DT
import fingers

from typing import Callable, Dict, List, Optional, Tuple, Union
import torch
import numpy as np
from omni.isaac.core.objects import sphere
import curobo
import copy
import json

# Start variance (graspsim.py --start_variance_*): rounds of drawing new starts for those cuRobo's IK
# did not solve, before they start from the start joints; and how far an IK solution's joints
# may lie from the start joints [rad] - farther, the arm took another configuration.
START_ATTEMPTS = 10
START_MAX_JOINT_CHANGE = 1.0

# How often a batch's plan_batch is tried again after an error before its grasps count as not
# planned: before, it was tried again for ever, and an error that comes back each time stopped the
# run (scenes_5/scene_85: an hour of the same error).
PLAN_ATTEMPTS = 20

# Straight approach (setups.Setup.approach, _plan_approach): the weights cuRobo holds the pose with
# on the way from the pre-grasp in - orientation and position across the approach axis, in the
# grasp's frame; along its z free.
APPROACH_HOLD = [1.0, 1.0, 1.0, 1.0, 1.0, 0.0]
# How far a pre-grasp may be off the grasp's approach axis for cuRobo to take it as a start of
# the held way in - it refuses the whole batch over one at 5 mm or 0.05 (its angular distance)
APPROACH_START_OFFSET = 0.004
APPROACH_START_TURN = 0.04  # cuRobo's angular distance is half the angle in radians: about 4.6°
# Holding is only a cost: a way in farther off the approach axis than this [m], or turning the
# gripper on it by more than this [deg] (against where it starts - cuRobo itself takes a grasp
# pose reached within about 5.7°), is not taken.
APPROACH_MAX_OFFSET = 0.005
APPROACH_MAX_TURN = 3.0
# The way in's own MotionGen (two plans) is a slim one: its start already on the axis and close,
# 8 IK seeds and no finetuning found as many ways in as cuRobo's 32 seeds with finetuning
# (scenes_test/scene_0, batch 60, the same 900 poses: 449 against 443 grasps) in half the GPU
# memory (gpu_memory.WAY_IN). cuRobo's own warmup always finetunes - _warmup_way_in does not.
APPROACH_IK_SEEDS = 8
# One plan (setups.Setup.approach_mode "one_plan", _plan_one_approach): from which fraction of the
# plan's steps cuRobo's grasp approach metric holds the way in - of 0.5 to 0.8 the one with the most
# straight ways in (2026-11-10, scenes_test/scene_0, 5 cm: 54 % of the grasps; 0.5 21 %, 0.7 25 %,
# 0.8 2 %)
ONE_PLAN_TSTEP_FRACTION = 0.6


def _own_success(init):
    """cuRobo 0.7.6's MotionGenResult with a success tensor of its own. _plan_from_solve_state_batch
    makes its result from the IK's success tensor itself; where the graph search finds a path for
    none of the IK solutions it sets the result's success to False - the IK's too - and goes on to
    trajectory optimization with the IK's goals by that success: RuntimeError "shape mismatch:
    value tensor of shape [n, 6] cannot be broadcast to indexing result of shape [0, 6]", and the
    batch's other attempts are lost with it. With a copy it optimizes from those goals, as
    _plan_from_solve_state does for a single plan."""
    def __init__(self, *args, **kwargs):
        init(self, *args, **kwargs)
        if isinstance(self.success, torch.Tensor):
            self.success = self.success.clone()
    return __init__


MotionGenResult.__init__ = _own_success(MotionGenResult.__init__)

print(curobo.__version__)


def _turn_gripper_spheres(robot_cfg: dict, link: str, turn: np.ndarray) -> None:
    """The gripper's collision spheres - those of `link` (the ee link), as the config has them for
    the gripper mounted as usual - turned with it about the link's z (RobotSpec.tcp_yaw). The
    link's own spheres lie on its axis, they stay."""
    spheres = robot_cfg["kinematics"].get("collision_spheres")
    if not isinstance(spheres, dict) or link not in spheres:
        raise ValueError(f"Kollisionssphären von {link} nicht in der Config: der gedrehte Greifer braucht sie dort")
    spheres[link] = [
        {**sphere, "center": [float(v) for v in turn @ np.asarray(sphere["center"], dtype=float)]}
        for sphere in spheres[link]
    ]


def _stretch_finger_spheres(robot_cfg: dict, link: str, extension: int) -> None:
    """The finger spheres of `link` (the ee link: tool0's frame, z the approach) for fingers
    `extension` mm longer (fingers.py) - those whose centre lies beyond fingers.FINGER_BASE, which
    the housing's do not. Each goes where its centre stretches to (fingers.stretch). The config's
    stand about a radius apart along z, in rows: stretched, they get `scale` times as far apart -
    up to half again as far they still overlap well (scale 1.4 for 20 mm longer); beyond that each
    becomes round(scale) spheres a radius apart, so that a row keeps its spacing and planning does
    not get slower for nothing. A sphere that reached over the fingertip gets one more where its
    top stretches to: the tip stays covered."""
    spheres = robot_cfg["kinematics"].get("collision_spheres")
    if not isinstance(spheres, dict) or link not in spheres:
        raise ValueError(f"Kollisionssphären von {link} nicht in der Config: die längeren Finger brauchen sie dort")
    scale = fingers.scale(extension)
    count = max(1, round(scale))
    stretched = []
    for sphere in spheres[link]:
        x, y, z = (float(v) for v in sphere["center"])
        radius = float(sphere["radius"])
        if z <= fingers.FINGER_BASE or radius <= 0:
            stretched.append(sphere)
            continue
        centre = fingers.stretch(z, extension)
        step = radius * scale / count
        heights = [centre + (i - (count - 1) / 2) * step for i in range(count)]
        tip = fingers.stretch(z + radius, extension) - radius
        if z + radius >= fingers.FINGER_TIP and heights[-1] < tip - 1e-6:
            heights.append(tip)
        stretched.extend({**sphere, "center": [x, y, h]} for h in heights)
    print(f"cuRobo: Fingerkugeln von {link} für {fingers.label(extension)}: "
          f"{len(spheres[link])} -> {len(stretched)} Kugeln")
    spheres[link] = stretched


def _add_cameras(robot_cfg: dict, robot_spec: RobotSpec) -> None:
    """The cameras on the hand and what holds them as a link of cuRobo's config (camera_mount.py) -
    so that the trajectories keep them clear of everything, as they do the gripper."""
    kinematics = robot_cfg["kinematics"]
    spheres = kinematics.get("collision_spheres")
    if isinstance(spheres, str):
        # A file of its own beside the config (franka.yml: franka_mesh.yml), which cuRobo would read
        path = os.path.join(os.path.dirname(os.path.abspath(robot_spec.robot_cfg_path)), spheres)
        kinematics["collision_spheres"] = load_yaml(path)["collision_spheres"]
    added = camera_mount.apply(robot_cfg, robot_spec.cameras, robot_spec.name, robot_spec.tcp_yaw)
    names = ", ".join(mount.file for mount in robot_spec.cameras)
    print(f"cuRobo: Kamera{'s' if len(robot_spec.cameras) > 1 else ''} {names} auf {camera_mount.LINK}: "
          f"{len(added)} Kugeln")


class RobotController(object):
    def __init__(self, name: str,
                 articulation: Articulation,
                 robot_positions: Optional[List[np.ndarray]] = None, 
                 robot_orientations: Optional[List[np.ndarray]] = None,
                 offset_position: Optional[np.ndarray] = None, 
                 offset_orientation: Optional[np.ndarray] = None, 
                 batch: Optional[int] = None,
                 warmup: bool = None,
                 end_effector_initial_height: float = 0.3,
                 robot_spec: RobotSpec = None,
                 motion_gen: Optional[dict] = None,
                 plan: Optional[dict] = None) -> None:
        """motion_gen / plan: cuRobo's MotionGenConfig / MotionGenPlanConfig settings (graspsim.py's
        --motion_gen_* / --plan_* options); a setting left out keeps its default from
        motion_gen_settings.py - the values this controller always used.
        warmup: cuRobo warmed up (warmup()) for `batch` once it first plans."""

        self.articulation = articulation
        self.robot_spec = robot_spec
        self._n_arm_joints = robot_spec.num_arm_joints
        self._ee_frame = robot_spec.ee_frame
        # The point the grasp poses are for, in the ee frame (RobotSpec.tcp_offset), and how the
        # TCP is turned there (RobotSpec.tcp_yaw: a gripper mounted turned about its approach axis)
        self._tcp_offset = np.array(robot_spec.tcp_offset, dtype=float)
        self._tcp_turn = robot_spec.tcp_turn
        self.batch = batch
        self.spheres = None
        self.cmd_plan = []

        self.usd_help = UsdHelper()
        self.usd_help.load_stage(get_current_stage())
        # On the run's GPU: CUDA sees that one alone (gpu.app_config)
        self.tensor_args = TensorDeviceType(device=torch.device("cuda", torch.cuda.current_device()))

        robot_cfg = get_robot_cfg(robot_cfg_path=robot_spec.robot_cfg_path)
        if robot_spec.cameras:
            # With the spheres as the config has them; what follows leaves the cameras' alone
            _add_cameras(robot_cfg, robot_spec)
        if robot_spec.finger_extension:
            # Along z, about which tcp_yaw turns them: either first
            _stretch_finger_spheres(robot_cfg, robot_spec.curobo_ee_frame or self._ee_frame, robot_spec.finger_extension)
        if robot_spec.tcp_yaw:
            _turn_gripper_spheres(robot_cfg, robot_spec.curobo_ee_frame or self._ee_frame, self._tcp_turn)
        j_names = robot_cfg["kinematics"]["cspace"]["joint_names"]
        default_config = robot_cfg["kinematics"]["cspace"]["retract_config"]

        world_cfg = WorldConfig()
        # self.usd_help.add_world_to_stage(world_cfg, base_frame=base_frame)

        mg = {**motion_gen_settings.defaults(motion_gen_settings.MOTION_GEN), **(motion_gen or {})}
        print(f"cuRobo MotionGenConfig: {mg}")
        # ESDF: the objects as a grid of distances (esdf.py) in cuRobo's VOXEL checker, which also
        # checks the cuboids; its grid cache is allocated here, before the warmup captures it.
        self._esdf_voxel_size = mg["esdf_voxel_size"] if mg["collision_checker_type"] == esdf.CHECKER else None
        collision_cache = {"obb": mg["collision_cache_obb"], "mesh": mg["collision_cache_mesh"]}
        if self._esdf_voxel_size:
            collision_cache["voxel"] = esdf.cache(self._esdf_voxel_size)
        def motion_gen_config(**overrides) -> MotionGenConfig:
            return MotionGenConfig.load_from_robot_config(
                copy.deepcopy(robot_cfg),
                # The VOXEL checker takes one world, not a list of them
                WorldConfig() if self._esdf_voxel_size else [WorldConfig()],
                self.tensor_args,
                collision_checker_type=(
                    CollisionCheckerType.VOXEL if self._esdf_voxel_size
                    else CollisionCheckerType[mg["collision_checker_type"]]
                ),
                num_trajopt_seeds=mg["num_trajopt_seeds"],
                interpolation_dt=mg["interpolation_dt"],
                collision_cache=collision_cache,
                optimize_dt=mg["optimize_dt"],
                trajopt_dt=mg["trajopt_dt"],
                trajopt_tsteps=mg["trajopt_tsteps"],
                trim_steps=None,
                ee_link_name=robot_spec.curobo_ee_frame or self._ee_frame,
                collision_activation_distance=mg["collision_activation_distance"],
                maximum_trajectory_dt=mg["maximum_trajectory_dt"],
                interpolation_steps=mg["interpolation_steps"],
                # maximum_trajectory_dt=2.0,
                # self_collision_check=False
                **overrides,
                )

        positions = []
        orientations = []

        # base_robot_position
        if not robot_positions:
            raise ValueError("robot_positions is empty.\n")
        for position in robot_positions:
            if position.shape == (3,):
                pose_tensor = self.tensor_args.to_device(torch.from_numpy(position))
                positions.append(pose_tensor)
            else:
                raise ValueError(
                    "Passed array is not of the right shape.\n"
                    "Expected shape (3,) but got array with shape {}.".format(self.base_robot_position.shape)
                )
        self.base_robot_position = torch.stack(positions)

        # offset_position
        if offset_position is not None:
            if offset_position.shape == (3,):
                self.offset_position = self.tensor_args.to_device(torch.from_numpy(offset_position))
            else:
                raise ValueError(
                    "Passed array is not of the right shape.\n"
                    "Expected shape (3,) but got array with shape {}.".format(offset_position.shape)
                )
        else:
            self.offset_position = self.tensor_args.to_device(torch.from_numpy(np.array([0, 0, 0])))

        # base_robot_orientation
        if not robot_orientations:
            raise ValueError("robot_orientations is empty.\n")
        for orientation in robot_orientations:
            if orientation.shape == (4,):
                rot_matrix = quat_to_rot_matrix(orientation)
                orientations.append(self.tensor_args.to_device(torch.from_numpy(rot_matrix)))
            else:
                raise ValueError(
                    "Passed array is not of the right shape.\n"
                    "Expected shape (4,) but got array with shape {}.".format(orientation.shape)
                )
        self.base_robot_orientation = torch.stack(orientations)

        # offset_orientation
        if offset_orientation is not None:
            if offset_orientation.shape == (4,):
                rot_matrix = quat_to_rot_matrix(offset_orientation)
                self.offset_orientation = self.tensor_args.to_device(torch.from_numpy(rot_matrix))
            else:
                raise ValueError(
                    "Passed array is not of the right shape.\n"
                    "Expected shape (4,) but got array with shape {}.".format(offset_orientation.shape)
                )
        else:
            rot_matrix = quat_to_rot_matrix(np.array([1, 0, 0, 0]))
            self.offset_orientation = self.tensor_args.to_device(torch.from_numpy(rot_matrix))

        self.motion_gen = MotionGen(motion_gen_config())
        # How far from an object a sphere's centre can still collide: the largest sphere and the
        # distance at which the collision cost starts - the ESDF grid reaches that far
        self._esdf_reach = (
            float(self.motion_gen.kinematics.kinematics_config.link_spheres[:, 3].max())
            + mg["collision_activation_distance"]
        )
        
        plan = {**motion_gen_settings.defaults(motion_gen_settings.PLAN), **(plan or {})}
        print(f"cuRobo MotionGenPlanConfig: {plan}")
        self.plan_config = MotionGenPlanConfig(
            enable_graph=plan["enable_graph"],
            enable_graph_attempt=plan["enable_graph_attempt"],
            max_attempts=plan["max_attempts"],
            enable_finetune_trajopt=plan["enable_finetune_trajopt"],
            parallel_finetune=plan["parallel_finetune"],
            # time_dilation_factor=0.5,
            pose_cost_metric=PoseCostMetric(reach_full_pose=plan["reach_full_pose"]),
            num_trajopt_seeds=plan["num_trajopt_seeds"],
            # num_ik_seeds=50,
            # enable_opt=False
            timeout=plan["timeout"],
        )
        # Straight approach (_plan_approach): from the pre-grasp in, as cuRobo's plan_grasp does it
        # for a single grasp - with the planning settings of the way to the pre-grasp
        self.approach = float(robot_spec.approach or 0.0)
        # How (setups.Setup.approach_mode): "two_plans" (_plan_approach) or "one_plan"
        # (_plan_one_approach); with two plans the way in retimed to approach_speed (_retimed)
        self.approach_mode = robot_spec.approach_mode if self.approach else None
        self.approach_speed = float(robot_spec.approach_speed or 0.0) if self.approach_mode == "two_plans" else 0.0
        self._approach_config = None
        # The held way in on a MotionGen of its own: in cuRobo 0.7.6 a plan with a held pose
        # (PoseCostMetric hold_partial_pose) leaves the MotionGen worse at the free plans after it,
        # although its reset_metric() restores the pose cost's weights - on the same MotionGen a
        # batch's way to its pre-grasps found about half as many as before the first way in
        # (2026-11-10, scenes_test/scene_0: from 89 % down to 45 %). Its own solvers and world, a
        # slim one (APPROACH_IK_SEEDS, no finetuning).
        self._approach_motion_gen = (MotionGen(motion_gen_config(num_ik_seeds=APPROACH_IK_SEEDS))
                                     if self.approach_mode == "two_plans" else None)
        if self.approach_mode == "two_plans":
            self._approach_config = self.plan_config.clone()
            self._approach_config.enable_finetune_trajopt = False
            self._approach_config.pose_cost_metric = PoseCostMetric(
                hold_partial_pose=True,
                hold_vec_weight=self.tensor_args.to_device(APPROACH_HOLD),
                reach_full_pose=plan["reach_full_pose"],
                project_to_goal_frame=True,
            )
            speed = (f", hinein mit {self.approach_speed * 100:g} cm/s" if self.approach_speed
                     else ", hinein in cuRobos Tempo")
            print(f"cuRobo: gerade Anfahrt, die letzten {self.approach * 100:g} cm entlang der Anfahrachse - "
                  f"zwei Bahnen (Vorgreifpose, dann hinein){speed}")
        elif self.approach_mode == "one_plan":
            # cuRobo's grasp approach: the way through the pre-grasp and in held in one plan. Its
            # very first plan on a MotionGen found nothing at all (2026-11-10) - warmup plans first.
            self._approach_config = self.plan_config.clone()
            self._approach_config.pose_cost_metric = PoseCostMetric.create_grasp_approach_metric(
                offset_position=self.approach, linear_axis=2, tstep_fraction=ONE_PLAN_TSTEP_FRACTION,
                project_to_goal_frame=True, tensor_args=self.tensor_args,
            )
            print(f"cuRobo: gerade Anfahrt, die letzten {self.approach * 100:g} cm entlang der Anfahrachse - "
                  "eine Bahn (cuRobos Griffanfahrt)")

        # Before the first plan (plan), not here: a run that only tests loaded trajectories never
        # plans, and the warmup at the planning batch can take more GPU memory than such a run has
        # (a Franka at batch 100 beside the livestream: CUDA out of memory).
        self._warmup_pending = bool(warmup)

        self._end_effector_initial_height = end_effector_initial_height

        # taskspace_trajectory_generator controller
        mg_extension_path = get_extension_path_from_name("omni.isaac.motion_generation")
        kinematics_config_dir = os.path.join(
            mg_extension_path, "motion_policy_configs"
        )
        robot_description_path = resolve_extension_path(
            robot_spec.robot_description_path, "omni.isaac.motion_generation"
        )
        urdf_path = resolve_extension_path(robot_spec.urdf_path, "omni.isaac.motion_generation")
        self._taskspace_trajectory_generator = LulaTaskSpaceTrajectoryGenerator(
            robot_description_path=robot_description_path,
            urdf_path=urdf_path,
        )
        self._taskspace_trajectory_generator.get_path_conversion_config().max_iterations = 1000
        self._taskspace_trajectory_generator.get_path_conversion_config().max_position_deviation = 0.01

        # Kinematic Solver
        print(kinematics_config_dir)
        self._kinematics_solver = LulaKinematicsSolver(
            robot_description_path=robot_description_path,
            urdf_path=urdf_path,
        )

        # Rotation of the robot base in the world frame
        self.base_rotation = robot_spec.base_rotation

        # TODO: put in config file
        # Pendulum Config
        self.speed = np.pi/2
        self.max_speed = 2 * np.pi / 2
        self._period_complete = False

    @property
    def get_js_names(self) -> List[str]:
        return self.articulation.dof_names

    def warmup(self, batch: Optional[int] = None) -> None:
        print("warming up...")
        batch = batch or self.batch
        motion_gens = self._motion_gens()
        sizes = self.planner_sizes
        # cuRobo lays its buffers out for the batch here, each MotionGen its own (gpu_memory.py):
        # where the GPU has too little, the run stops with what would fit
        free_at_start = gpu_memory.check(batch, sizes)
        first_gb = None
        for k, motion_gen in enumerate(motion_gens):
            free_before, _ = gpu_memory.free()
            try:
                if motion_gen is self._approach_motion_gen:
                    self._warmup_way_in(batch)
                else:
                    # As the plans will run: cuRobo's CUDA graphs are captured for these settings.
                    motion_gen.warmup(enable_graph=self.plan_config.enable_graph, warmup_js_trajopt=False,
                                      parallel_finetune=self.plan_config.parallel_finetune, batch=batch)
            except Exception as e:
                if gpu_memory.is_out_of_memory(e):
                    raise gpu_memory.error(batch, sizes, free_at_start, first_gb) from e
                raise
            free_after, _ = gpu_memory.free()
            used = free_before - free_after
            first_gb = first_gb or used
            print(f"cuRobo: Planer {k + 1} belegt {used:.1f} GB, frei noch {free_after:.1f} GB")
            if k + 1 < len(motion_gens) and first_gb * sizes[k + 1] > gpu_memory.SHARE * free_after:
                # The next one takes its share of that: stopped now, not at its warmup's CUDA error
                raise gpu_memory.error(batch, sizes, free_at_start, first_gb)
        print("Curobo is Ready")

    def _warmup_way_in(self, batch: int) -> None:
        """The way in's MotionGen warmed up as MotionGen.warmup does it for a batch - without its
        finetuning, which would lay out the finetuning's buffers the way in never uses."""
        motion_gen = self._approach_motion_gen
        retract = motion_gen.get_retract_config().view(1, -1)
        enable_graph = self.plan_config.enable_graph
        if enable_graph:
            start = retract.clone()
            start[..., 0] += 0.1
            motion_gen.graph_planner.warmup(retract.clone(), start)
        start_state = JointState.from_position(retract.clone(), joint_names=motion_gen.rollout_fn.joint_names
                                               ).repeat_seeds(batch)
        state = motion_gen.rollout_fn.compute_kinematics(start_state)
        goal = Pose(state.ee_pos_seq, quaternion=state.ee_quat_seq)
        start_state.position[..., 0] += 0.1
        for _ in range(3):
            motion_gen.plan_batch(start_state, goal, MotionGenPlanConfig(
                max_attempts=10, enable_finetune_trajopt=False, enable_graph=enable_graph,
                enable_graph_attempt=20 if enable_graph else None,
            ), link_poses=state.link_pose)
        
    def get_obstacles(self, only_paths: Optional[List[str]] = None, ignore_paths: Optional[List[str]] = None) -> WorldConfig:
        obstacles = self.usd_help.get_obstacles_from_stage(only_paths=only_paths, 
                                                           ignore_paths=ignore_paths).get_collision_check_world()
        return obstacles
        
    @property
    def planner_sizes(self) -> List[float]:
        """The MotionGens that plan, each as its share of a full one's GPU memory (gpu_memory.py):
        with two plans the way in's slim one beside."""
        return [1.0] + ([gpu_memory.WAY_IN] if self._approach_motion_gen is not None else [])

    def _motion_gens(self) -> List[MotionGen]:
        """The planner's MotionGens: the one, and the straight approach's own way in."""
        return [self.motion_gen] + ([self._approach_motion_gen] if self._approach_motion_gen is not None else [])

    def update_world(self, obstacles) -> None:
        for motion_gen in self._motion_gens():
            if not self._esdf_voxel_size:
                motion_gen.update_world(obstacles)
                continue
            # ESDF: the cuboids as they are, the meshes as the grid
            motion_gen.update_world(WorldConfig(cuboid=obstacles.cuboid))
            esdf.load(motion_gen.world_coll_checker, obstacles.mesh or [], self._esdf_voxel_size,
                      self._esdf_reach, self.tensor_args)

    def reset_seed(self):
        for motion_gen in self._motion_gens():
            motion_gen.reset_seed()
    
    def plan(self, ik_goals: Union[Pose, List[Pose]], joints_state: JointsState=None, max_trajectories: int = 0,
             start_variance: Optional[dict] = None, rng: Optional[np.random.Generator] = None,
             progress: Optional[Callable[[int, int, int, int, bool], None]] = None,
             objects: Optional[set] = None,
             done: Optional[Dict[int, Tuple[List[List[ArticulationAction]], np.ndarray, int]]] = None,
             planned: Optional[Callable[[int, List[List[ArticulationAction]], np.ndarray, int], None]] = None,
             order: Optional[Callable[[int, int], np.ndarray]] = None,
             ) -> tuple[List[List[List[ArticulationAction]]], List[np.ndarray]]:
        """
        max_trajectories: per object at most this many (0: all) - once a batch brings them, the
        object's remaining grasps are not planned.
        objects: only these object indices are planned, the others get no trajectories (None: all).
        start_variance: each grasp planned from start joints of its own near joints_state
        (graspsim.py: start_variance; _sample_starts), drawn with `rng`. None: all from joints_state.
        progress: called before an object's first batch and after each batch with (object index,
        its grasp poses, poses planned so far, trajectories found so far, whether it is done).
        done: objects a run stopped while planning had planned (viewer.py, partial_output), taken as
        they are: (trajectories, grasp indices, poses planned) - `rng` as it was after the last.
        planned: called after each object planned with (object index, its trajectories, grasp
        indices, poses planned).
        order: called before an object's first batch with (object index, its grasp poses): the
        order they are tried in, as their indices (None: as the grasps file has them). The grasp
        indices returned are the file's either way, the trajectories in the order tried.
        """
        
        if isinstance(ik_goals, Pose):
            ik_goal =  [ik_goals]

        if joints_state is None:
            joints_state = self.articulation.get_joints_state()

        if np.any(np.isnan(joints_state.positions)):
            log_error("isaac sim has returned NAN joint position values.")

        cu_js = JointState(
            position=self.tensor_args.to_device(joints_state.positions),
            velocity=self.tensor_args.to_device(joints_state.velocities),
            acceleration=self.tensor_args.to_device(joints_state.velocities),
            jerk=self.tensor_args.to_device(joints_state.velocities),
            joint_names=self.get_js_names,
        )
        cu_js.velocity *= 0.0
        cu_js.acceleration *= 0.0
        cu_js.jerk *= 0.0
        cu_js = cu_js.get_ordered_joint_state(self.motion_gen.kinematics.joint_names)
        cu_js = cu_js.unsqueeze(0).repeat_seeds(self.batch)
        
        # ik_goals = [ik_goals[2]]

        all_cmd_plans = []
        all_idx_lists = []

        for ik_goal_idx, ik_goal in enumerate(ik_goals):
            cmd = []
            idx = []
            if objects is not None and ik_goal_idx not in objects:
                all_cmd_plans.append(cmd)
                all_idx_lists.append(np.array([], dtype=int))
                continue
            if done is not None and ik_goal_idx in done:
                cmd, found, tried = done[ik_goal_idx]
                print(f"{ik_goal_idx}: {len(cmd)} trajectories planned before")
                if progress is not None:
                    progress(ik_goal_idx, len(ik_goal.position), tried, len(cmd), True)
                all_cmd_plans.append(cmd)
                all_idx_lists.append(found)
                continue
            ik_goal = self._tcp_goal_to_ee(ik_goal)
            n_poses = len(ik_goal.position)
            print(f"{ik_goal_idx}: n_poses: ", n_poses)
            if progress is not None:
                progress(ik_goal_idx, n_poses, 0, 0, False)
            goal_position, goal_quaternion = ik_goal.position, ik_goal.quaternion
            sequence = None
            if order is not None:
                sequence = np.asarray(order(ik_goal_idx, n_poses))
                picked = torch.as_tensor(sequence, device=goal_position.device)
                goal_position, goal_quaternion = goal_position[picked], goal_quaternion[picked]

            # Update robot position for each object
            for motion_gen in self._motion_gens():
                fixed = motion_gen.robot_cfg.kinematics.kinematics_config.fixed_transforms
                fixed[0, :3, 3] = self.base_robot_position[ik_goal_idx] + self.offset_position
                fixed[0, :3, :3] = self.base_robot_orientation[ik_goal_idx]
            
            for i in range(int(np.ceil(n_poses / self.batch))):
                if max_trajectories and len(cmd) >= max_trajectories:
                    print(f"{ik_goal_idx}: {len(cmd)} trajectories, max_trajectories {max_trajectories} - next object")
                    break
                if self._warmup_pending:
                    # Before the first IK (_sample_starts) or plan_batch
                    self._warmup_pending = False
                    self.warmup(batch=self.batch)
                start_idx = i * self.batch
                end_idx = min((i + 1) * self.batch, n_poses)
                position = goal_position[start_idx:end_idx]
                quaternion = goal_quaternion[start_idx:end_idx]
                print(start_idx, ":", end_idx," = ",start_idx-end_idx)
                print("len(position):", len(position))
                
                # check if padding is needed
                if len(position) < self.batch:
                    additional_poses = self.batch - len(position)
                    placeholder_pose = self.base_robot_position[ik_goal_idx]+self.tensor_args.to_device(torch.tensor([0.45, 0, 0.3]))
                    print(placeholder_pose)
                    placeholder_quat = self.tensor_args.to_device(euler_angles_to_quat(np.array([0, np.pi, 0])))
                    position = torch.concatenate((position, torch.tile(placeholder_pose, (additional_poses, 1))))
                    quaternion = torch.concatenate((quaternion, torch.tile(placeholder_quat, (additional_poses, 1))))

                goal_pose = Pose(position=position, quaternion=quaternion, normalize_rotation=False)
                print(goal_pose.batch)
                start_state = cu_js.trim_trajectory(start_idx=0, end_idx=self.batch)
                if start_variance is not None:
                    starts = self._sample_starts(cu_js.position[0], end_idx - start_idx, start_variance, rng)
                    start_state = self._start_state(starts, cu_js)
                
                # One path per grasp of the batch (not the padding), None where none was found
                n = end_idx - start_idx
                if self.approach_mode == "one_plan":
                    paths = self._plan_one_approach(start_state, goal_pose, n)
                elif self.approach_mode == "two_plans":
                    paths = self._plan_approach(start_state, goal_pose, n)
                else:
                    paths = self._plan_direct(start_state, goal_pose, n)
                if paths is None:
                    print(f"{ik_goal_idx}: Griffe {start_idx}-{end_idx} nach {PLAN_ATTEMPTS} Fehlern nicht geplant")
                    idx.extend([False] * n)
                    if progress is not None:
                        progress(ik_goal_idx, n_poses, end_idx, len(cmd), False)
                    continue

                idx.extend(path is not None for path in paths)
                found_paths = [path for path in paths if path is not None]
                if found_paths:
                    actions_batch = [self._to_articulation_actions(self._full_js(path)) for path in found_paths]
                    print(f"{len(actions_batch)} grasps found.")

                    cmd.extend(actions_batch)

                if progress is not None:
                    progress(ik_goal_idx, n_poses, end_idx, len(cmd), False)

            self.reset_seed()
            found = np.where(np.array(idx))[0]
            if sequence is not None:
                found = sequence[found]
            if max_trajectories:
                # The last batch may have brought more
                cmd, found = cmd[:max_trajectories], found[:max_trajectories]
            if progress is not None:
                progress(ik_goal_idx, n_poses, len(idx), len(cmd), True)
            if planned is not None:
                planned(ik_goal_idx, cmd, found, len(idx))
            all_cmd_plans.append(cmd)
            all_idx_lists.append(found)

        print('Finish')
        return all_cmd_plans, all_idx_lists
    
    def _plan_batch(self, start_state: JointState, goal_pose: Pose, plan_config: MotionGenPlanConfig,
                    motion_gen: Optional[MotionGen] = None) -> Optional[MotionGenResult]:
        """cuRobo's plan_batch (of `motion_gen`, else the planner's), tried again after an error -
        None after PLAN_ATTEMPTS of them."""
        motion_gen = motion_gen or self.motion_gen
        for attempt in range(1, PLAN_ATTEMPTS + 1):
            try:
                return motion_gen.plan_batch(start_state, goal_pose, plan_config)
            except Exception as e:
                print(f"Fehler aufgetreten: {e}. Versuche es erneut... ({attempt}/{PLAN_ATTEMPTS})")
        return None

    def _plan_direct(self, start_state: JointState, goal_pose: Pose, n: int
                     ) -> Optional[List[Optional[JointState]]]:
        """The first n grasps of the batch straight to their pose, however cuRobo comes in: a path
        each (interpolated, cuRobo's joints) or None where it found none. None after errors."""
        result = self._plan_batch(start_state, goal_pose, self.plan_config)
        if result is None:
            return None
        success = result.success[:n].cpu().tolist()
        if not any(success):
            return [None] * n
        trajs = result.get_paths()
        return [trajs[s] if ok else None for s, ok in enumerate(success)]

    def _plan_approach(self, start_state: JointState, goal_pose: Pose, n: int
                       ) -> Optional[List[Optional[JointState]]]:
        """As _plan_direct, with the straight approach (setups.Setup.approach): each grasp planned
        to its pre-grasp - its pose moved back by `approach` along its own z, the approach axis -
        and from there in to it, cuRobo holding the orientation and the position across the axis
        (APPROACH_HOLD). A grasp counts where both were found and the way in stayed on the axis
        (APPROACH_MAX_OFFSET, APPROACH_MAX_TURN); its path is both, one after the other."""
        rotation = goal_pose.get_rotation()
        first = self._plan_batch(start_state, self._pre_grasp(goal_pose), self.plan_config)
        if first is None:
            return None
        reached = first.success[:n].cpu().tolist()
        paths: List[Optional[JointState]] = [None] * n
        if not any(reached):
            print(f"Gerade Anfahrt: Vorgreifpose 0/{n}")
            return paths
        firsts = first.get_paths()
        ends = start_state.position.clone()
        for i, ok in enumerate(reached):
            if ok:
                ends[i] = firsts[i].position[-1]

        # cuRobo refuses the whole batch for one start off its grasp's approach axis: the grasps
        # that did not reach their pre-grasp, and the padding, go in as one that did.
        valid = torch.zeros(len(ends), dtype=torch.bool, device=ends.device)
        valid[:n] = torch.as_tensor(reached, device=ends.device)
        valid &= self._on_approach_axis(ends, goal_pose)
        if not bool(valid.any()):
            print(f"Gerade Anfahrt: Vorgreifpose {sum(reached)}/{n}, keine auf der Anfahrachse")
            return paths
        pick = torch.where(valid, torch.arange(len(ends), device=ends.device), torch.nonzero(valid)[0, 0])
        zeros = torch.zeros_like(ends)
        second = self._plan_batch(
            JointState(position=ends[pick].clone(), velocity=zeros, acceleration=zeros.clone(),
                       jerk=zeros.clone(), joint_names=start_state.joint_names),
            Pose(position=goal_pose.position[pick].clone(), quaternion=goal_pose.quaternion[pick].clone(),
                 normalize_rotation=False),
            self._approach_config,
            self._approach_motion_gen,
        )
        if second is None:
            return None
        straight = (second.success[: len(ends)] & valid)[:n].cpu().tolist()
        seconds = second.get_paths() if any(straight) else []
        off_axis = 0
        deviations = []
        turns = []
        speeds = []
        for i, ok in enumerate(straight):
            if not ok:
                continue
            offset, turn = self._approach_deviation(seconds[i], goal_pose.position[i], rotation[i])
            deviations.append(offset)
            turns.append(turn)
            if offset > APPROACH_MAX_OFFSET or turn > APPROACH_MAX_TURN:
                off_axis += 1
                continue
            way, way_in = firsts[i], seconds[i]
            if self.approach_speed:
                way_in, speed = self._retimed(way_in)
                speeds.append(speed)
            paths[i] = JointState(
                position=torch.cat([way.position, way_in.position[1:]]),
                velocity=torch.cat([way.velocity, way_in.velocity[1:]]),
                acceleration=torch.cat([way.acceleration, way_in.acceleration[1:]]),
                jerk=torch.cat([way.jerk, way_in.jerk[1:]]),
                joint_names=way.joint_names,
            )
        largest = (f", Abweichung bis {max(deviations) * 1000:.1f} mm, Drehung bis {max(turns):.1f}°"
                   if deviations else "")
        timed = ""
        if speeds:
            kept = sum(1 for s in speeds if s == 0.0)
            timed_speeds = [s for s in speeds if s > 0.0]
            slower = sum(1 for s in timed_speeds if s < 0.95 * self.approach_speed)
            timed = (f", hinein mit {self.approach_speed * 100:g} cm/s"
                     + (f" ({slower} langsamer, Gelenkgrenzen: ab {min(timed_speeds) * 100:.1f} cm/s)" if slower else "")
                     + (f" ({kept} in cuRobos Tempo gelassen)" if kept else ""))
        print(f"Gerade Anfahrt: Vorgreifpose {sum(reached)}/{n}, auf der Achse {int(valid[:n].sum())}, "
              f"hinein {sum(straight)}, davon {off_axis} zu weit von der Achse{largest}{timed} - "
              f"{sum(p is not None for p in paths)} Griffe")
        return paths

    def _plan_one_approach(self, start_state: JointState, goal_pose: Pose, n: int
                           ) -> Optional[List[Optional[JointState]]]:
        """As _plan_direct, with the straight approach in one plan (setups.Setup.approach_mode
        "one_plan"): cuRobo's grasp approach metric holds orientation and axis over the plan's
        last steps (ONE_PLAN_TSTEP_FRACTION), through the pre-grasp without stopping there. A
        grasp counts where its plan's last `approach` along the axis stays within
        APPROACH_MAX_OFFSET of it and APPROACH_MAX_TURN of the grasp's orientation."""
        result = self._plan_batch(start_state, goal_pose, self._approach_config)
        if result is None:
            return None
        found = result.success[:n].cpu().tolist()
        paths: List[Optional[JointState]] = [None] * n
        if not any(found):
            print(f"Griffanfahrt: 0/{n} gefunden")
            return paths
        trajs = result.get_paths()
        rotation = goal_pose.get_rotation()
        off_axis = never_back = 0
        deviations, turns = [], []
        for i, ok in enumerate(found):
            if not ok:
                continue
            deviation = self._one_plan_deviation(trajs[i], goal_pose.position[i], rotation[i], goal_pose.quaternion[i])
            if deviation is None:
                never_back += 1
                continue
            offset, turn = deviation
            deviations.append(offset)
            turns.append(turn)
            if offset > APPROACH_MAX_OFFSET or turn > APPROACH_MAX_TURN:
                off_axis += 1
                continue
            paths[i] = trajs[i]
        largest = (f", Abweichung bis {max(deviations) * 1000:.1f} mm, Drehung bis {max(turns):.1f}°"
                   if deviations else "")
        never = f", {never_back} nie {self.approach * 100:g} cm vor dem Griff" if never_back else ""
        print(f"Griffanfahrt: {sum(found)}/{n} gefunden, davon {off_axis} nicht gerade hinein{largest}{never} - "
              f"{sum(p is not None for p in paths)} Griffe")
        return paths

    def _one_plan_deviation(self, path: JointState, goal_position: torch.Tensor, goal_rotation: torch.Tensor,
                            goal_quaternion: torch.Tensor) -> Optional[Tuple[float, float]]:
        """The last `approach` of a plan along the goal's z axis - from where the ee frame was
        last that far back on it: how far it strays from the axis [m] and from the goal's
        orientation [deg] at most; None where it never was that far back."""
        state = self.motion_gen.kinematics.get_state(path.position)
        local = (state.ee_position - goal_position) @ goal_rotation
        back = torch.nonzero(local[:, 2] <= -self.approach + 5e-4).view(-1)
        if len(back) == 0:
            return None
        k = int(back[-1])
        offset = torch.linalg.norm(local[k:, :2], dim=-1).max()
        dot = (state.ee_quaternion[k:] * goal_quaternion).sum(dim=-1).abs().clamp(max=1.0)
        turn = torch.rad2deg(2 * torch.acos(dot)).max()
        return float(offset), float(turn)

    def _retimed(self, way_in: JointState) -> Tuple[JointState, float]:
        """The way in timed anew (setups.Setup.approach_speed): the same way - its joints by how
        far they have come along it in joint space - with a smooth timing of its own, from rest to
        rest (a quintic: no jump in velocity or acceleration at either end), so that the TCP moves
        at approach_speed on average as graspsim and the demo recorder play it, one waypoint per
        physics step (PHYSICS_DT); slower where the joints' velocity or acceleration limits
        (cuRobo's) would be exceeded so. cuRobo's own timing of the way in ends with an abrupt
        stop at the grasp - squeezed, that alone held it at cuRobo's speed. (By the TCP's way
        instead, a wrist turning where the TCP hardly moves made the joints jump.) Velocities
        and the rest per interpolation_dt, as cuRobo's are. The mean speed it got; cuRobo's way in
        as it was, and 0, where no timing within the limits came out faster than cuRobo's (a
        bend in joint space - the wrist turning before the TCP moves - asks for a slow pass).
        2026-11-11, 60 ways in of 5 cm (cuRobo: 3.8 cm/s): asked for 10 cm/s, 9.7 cm/s; for 15,
        10.2 - from rest to rest the joints' accelerations bind there."""
        positions = way_in.position.detach().cpu().numpy().astype(float)
        ee = self.motion_gen.kinematics.get_state(way_in.position).ee_position.detach().cpu().numpy().astype(float)
        length = float(np.linalg.norm(np.diff(ee, axis=0), axis=1).sum())
        joint_steps = np.linalg.norm(np.diff(positions, axis=0), axis=1)
        if len(positions) < 3 or length <= 1e-4 or joint_steps.sum() <= 1e-6:
            return way_in, self.approach_speed
        as_planned = length / ((len(positions) - 1) * PHYSICS_DT)
        along = np.concatenate([[0.0], np.cumsum(joint_steps)])
        # Standing waypoints (cuRobo's rest at either end) out: `along` strictly increasing
        keep = np.concatenate([[True], np.diff(along) > 1e-9])
        along, positions = along[keep], positions[keep]
        total = along[-1]

        def joints_at(distance: np.ndarray) -> np.ndarray:
            return np.stack([np.interp(distance, along, positions[:, j]) for j in range(positions.shape[1])], axis=1)

        velocity_limit, acceleration_limit = self._joint_limits()
        steps = max(3, int(np.ceil(length / (self.approach_speed * PHYSICS_DT))))
        fits = False
        for _ in range(6):
            tau = np.linspace(0.0, 1.0, steps + 1)
            sampled = joints_at(total * tau ** 3 * (10.0 - 15.0 * tau + 6.0 * tau ** 2))
            velocity = np.abs(np.diff(sampled, axis=0)).max(axis=0) / PHYSICS_DT
            acceleration = np.abs(np.diff(sampled, n=2, axis=0)).max(axis=0) / PHYSICS_DT ** 2
            # Velocities go with 1/steps, accelerations with 1/steps²
            factor = max(float((velocity / velocity_limit).max()),
                         float(np.sqrt((acceleration / acceleration_limit).max())))
            if factor <= 1.0:
                fits = True
                break
            steps = int(np.ceil(steps * factor * 1.02))
        if not fits or length / (steps * PHYSICS_DT) < min(as_planned, self.approach_speed):
            return way_in, 0.0
        dt = self.motion_gen.interpolation_dt
        velocity = np.gradient(sampled, dt, axis=0)
        acceleration = np.gradient(velocity, dt, axis=0)
        jerk = np.gradient(acceleration, dt, axis=0)
        as_tensor = lambda a: self.tensor_args.to_device(torch.as_tensor(a, dtype=torch.float32))
        retimed = JointState(position=as_tensor(sampled), velocity=as_tensor(velocity),
                             acceleration=as_tensor(acceleration), jerk=as_tensor(jerk),
                             joint_names=way_in.joint_names)
        return retimed, length / (steps * PHYSICS_DT)

    def _joint_limits(self) -> Tuple[np.ndarray, np.ndarray]:
        """cuRobo's velocity and acceleration limits of the planned joints, in their order."""
        limits = self.motion_gen.kinematics.get_joint_limits()

        def magnitude(tensor: torch.Tensor) -> np.ndarray:
            both = tensor.abs()
            # [2, dof] or [dof, 2]: lower and upper - the smaller of the two
            both = both if both.shape[0] == 2 else both.T
            return both.min(dim=0).values.detach().cpu().numpy().astype(float)

        return magnitude(limits.velocity), magnitude(limits.acceleration)

    def _pre_grasp(self, goal_pose: Pose) -> Pose:
        """Each pose moved back by `approach` along its own z, the approach axis."""
        return Pose(
            position=goal_pose.position - self.approach * goal_pose.get_rotation()[..., 2],
            quaternion=goal_pose.quaternion.clone(),
            normalize_rotation=False,
        )

    def _on_approach_axis(self, joints: torch.Tensor, goal_pose: Pose) -> torch.Tensor:
        """Per row of the batch, whether the ee frame at `joints` stands where cuRobo takes it as
        the start of the held way in to `goal_pose` (MotionGen.update_pose_cost_metric): turned
        as the goal, on its z - with a margin (APPROACH_START_*)."""
        state = self.motion_gen.compute_kinematics(JointState.from_position(joints, self.motion_gen.kinematics.joint_names))
        local = goal_pose.compute_local_pose(state.ee_pose)
        turn = local.angular_distance(Pose.from_list([0, 0, 0, 1, 0, 0, 0], tensor_args=self.tensor_args))
        offset = local.position[..., :2].abs().max(dim=-1).values
        return (turn.view(-1) <= APPROACH_START_TURN) & (offset.view(-1) <= APPROACH_START_OFFSET)

    def _approach_deviation(self, path: JointState, goal_position: torch.Tensor, goal_rotation: torch.Tensor
                            ) -> Tuple[float, float]:
        """How far the ee frame strays along `path` from the goal's z axis [m], and how far it
        turns on the way from where it starts at most [deg]."""
        state = self.motion_gen.kinematics.get_state(path.position)
        local = (state.ee_position - goal_position) @ goal_rotation
        offset = torch.linalg.norm(local[:, :2], dim=-1).max()
        dot = (state.ee_quaternion * state.ee_quaternion[:1]).sum(dim=-1).abs().clamp(max=1.0)
        turn = torch.rad2deg(2 * torch.acos(dot)).max()
        return float(offset), float(turn)

    def _start_state(self, starts: torch.Tensor, cu_js: JointState) -> JointState:
        """A batch's start state: these start joints, padded with the start joints of `cu_js`."""
        position = cu_js.position[: self.batch].clone()
        position[: len(starts)] = starts
        zeros = torch.zeros_like(position)
        return JointState(
            position=position, velocity=zeros, acceleration=zeros.clone(), jerk=zeros.clone(),
            joint_names=cu_js.joint_names,
        )

    def _sample_starts(self, home: torch.Tensor, n: int, variance: dict, rng: np.random.Generator) -> torch.Tensor:
        """n start joints near `home` (cuRobo's joint order), for the current base: the TCP of
        `home` moved by a random offset (uniform within +-xy, +-xy, +-z, world axes) and turned by
        a random rotation (+-rot degrees about each TCP axis), solved by cuRobo's IK from `home`,
        as plan_batch solves its goals - collision free, within the joint limits. Draws again for
        those not solved or solved in another arm configuration; after START_ATTEMPTS rounds they
        keep `home`."""
        tcp_offset = self.tensor_args.to_device(self._tcp_offset)
        home_state = self.motion_gen.kinematics.get_state(home.view(1, -1))
        home_rotation = Pose(position=home_state.ee_position, quaternion=home_state.ee_quaternion).get_rotation()[0]
        home_tcp = home_state.ee_position[0] + home_rotation @ tcp_offset
        span = np.array([variance["xy"], variance["xy"], variance["z"]])
        max_angle = np.radians(variance["rot"])

        starts = home.repeat(n, 1)
        todo = np.arange(n)
        for _ in range(START_ATTEMPTS):
            if not len(todo):
                break
            unsolved = []
            for first in range(0, len(todo), self.batch):
                chunk = todo[first:first + self.batch]
                k = len(chunk)
                offsets = self.tensor_args.to_device(rng.uniform(-1.0, 1.0, (self.batch, 3)) * span)
                turns = R.from_rotvec(rng.uniform(-1.0, 1.0, (self.batch, 3)) * max_angle).as_matrix()
                # About the TCP's axes - turned against the ee frame's where the gripper is (tcp_yaw)
                turns = self.tensor_args.to_device(self._tcp_turn @ turns @ self._tcp_turn.T)
                rotation = home_rotation @ turns
                # The TCP turns about itself: the ee frame lies tcp_offset behind it.
                position = home_tcp + offsets - rotation @ tcp_offset
                goal = Pose(position=position, rotation=rotation)
                home_batch = home.repeat(self.batch, 1)
                start = JointState(position=home_batch, velocity=torch.zeros_like(home_batch),
                                   acceleration=torch.zeros_like(home_batch), jerk=torch.zeros_like(home_batch),
                                   joint_names=self.motion_gen.kinematics.joint_names)
                result = self._batch_ik(goal, start)
                solution = result.solution.view(self.batch, -1, home.shape[-1])[:k, 0]
                success = result.success.view(self.batch, -1)[:k, 0]
                close = (solution - home).abs().max(dim=-1).values < START_MAX_JOINT_CHANGE
                ok = (success & close).cpu().numpy()
                starts[torch.as_tensor(chunk[ok], device=starts.device)] = solution[torch.as_tensor(ok, device=solution.device)]
                unsolved.extend(chunk[~ok].tolist())
            todo = np.array(unsolved, dtype=int)
        if len(todo):
            print(f"Start variance: {len(todo)} of {n} grasps start from the start joints (no start found)")
        moved = (starts - home).abs().max(dim=-1).values
        print(f"Start variance: {n} starts, joints moved by up to {moved.max().item():.3f} rad (mean {moved.mean().item():.3f})")
        return starts

    def _batch_ik(self, goal: Pose, start: JointState):
        """cuRobo's IK for a batch of goals, run as MotionGen.plan_batch runs it before planning
        (_plan_batch_attempts, _plan_from_solve_state_batch): the same solve state, batch size and
        seeds, so it uses the CUDA graphs captured for planning."""
        plan_config = self.plan_config
        solve_state = self.motion_gen._get_solve_state(ReacherSolveType.BATCH, plan_config, goal, start)
        if plan_config.enable_graph or (
            plan_config.enable_graph_attempt is not None
            and plan_config.max_attempts >= plan_config.enable_graph_attempt
        ):
            solve_state.num_trajopt_seeds = 1
            solve_state.num_graph_seeds = 1
        self.motion_gen.update_batch_size(seeds=solve_state.num_trajopt_seeds, batch=solve_state.batch_size)
        return self.motion_gen._solve_ik_from_solve_state(
            goal, solve_state, start, plan_config.use_nn_ik_seed, plan_config.partial_ik_opt
        )

    def _tcp_goal_to_ee(self, goal: Pose) -> Pose:
        """Grasp poses are for the TCP: the ee frame goes there, turned back by tcp_yaw about the
        pose's z where the gripper is mounted turned, and moved back by tcp_offset along its own
        axes."""
        if not np.any(self._tcp_offset) and np.array_equal(self._tcp_turn, np.eye(3)):
            return goal
        offset = self.tensor_args.to_device(self._tcp_offset)
        if np.array_equal(self._tcp_turn, np.eye(3)):
            rotation = goal.get_rotation()
            return Pose(
                position=goal.position - rotation @ offset,
                quaternion=goal.quaternion,
                normalize_rotation=False,
            )
        rotation = goal.get_rotation() @ self.tensor_args.to_device(self._tcp_turn.T)
        return Pose(position=goal.position - rotation @ offset, rotation=rotation, normalize_rotation=False)

    def save_trajectorys(self, cmd_plans: List[List[List[ArticulationAction]]], idx_lists: List[np.ndarray], filename: str ='output.json',
                         start_variance: Optional[dict] = None, grasps: Optional[str] = None):
        """
        start_variance: the one the trajectories were planned with (plan), recorded beside them.
        grasps: the grasps file their poses come from (grasp_files), recorded as well.
        """
        serialized_data = {
            # First: grasp_files.made_from_file reads only the start of the file
            **({grasp_files.FIELD: grasps} if grasps is not None else {}),
            'cmd_plans': [[[action.get_dict() for action in batch] for batch in cmd_plan] for cmd_plan in cmd_plans],
            'idx_lists': [idx.tolist() for idx in idx_lists],
            'robot_positions': [pos.tolist() for pos in self.base_robot_position],
            'robot_orientation': [ori.tolist() for ori in self.base_robot_orientation]
        }
        if start_variance is not None:
            serialized_data['start_variance'] = start_variance

        # Whole or not at all: a run stopped while writing leaves the file as it was
        with open(filename + '.tmp', 'w') as f:
            json.dump(serialized_data, f, indent=4)
        os.replace(filename + '.tmp', filename)

    def dict_to_articulation_action(self, data: dict) -> ArticulationAction:
        """
        """
        return ArticulationAction(
            joint_positions=np.array(data.get("joint_positions")) if data.get("joint_positions") is not None else None,
            joint_velocities=np.array(data.get("joint_velocities")) if data.get("joint_velocities") is not None else None,
            joint_efforts=np.array(data.get("joint_efforts")) if data.get("joint_efforts") is not None else None
        )

    def load_trajectorys(self, filename: str ='output.json', start_variance: Optional[dict] = None,
                         grasps: Optional[str] = None, any_start_variance: bool = False
                         ) -> tuple[List[List[List[ArticulationAction]]], List[np.ndarray]]:
        """
        ValueError if the trajectories were planned with another start variance than this - unless
        `any_start_variance` (a retest: they are tested as they were planned) - or, given
        `grasps`, for the poses of another grasps file (grasp_files.made_from).
        """
        with open(filename, 'r') as f:
            data = json.load(f)
        if data.get('start_variance') != start_variance:
            if not any_start_variance:
                raise ValueError(f"planned with start variance {data.get('start_variance')}, this run has {start_variance}")
            print(f"Planned with start variance {data.get('start_variance')}, this run has {start_variance}: "
                  "tested as planned (--retest)")
        if grasps is not None and grasp_files.made_from(data) != grasps:
            raise ValueError(f"planned for the grasps of {grasp_files.made_from(data)}, this run takes {grasps}")
        
        cmd_plans = [
            [
                [self.dict_to_articulation_action(action_dict) for action_dict in batch] for batch in cmd_plan
            ]
            for cmd_plan in data['cmd_plans']
        ]
        
        idx_lists = [np.array(idx_list) for idx_list in data['idx_lists']]
        
        return cmd_plans, idx_lists
    
    def _full_js(self, path: JointState) -> JointState:
        """A planned path with cuRobo's locked joints as well, in the articulation's order of the
        joints both have."""
        full = self.motion_gen.get_full_js(path)
        return full.get_ordered_joint_state([x for x in self.get_js_names if x in full.joint_names])
    
    def _to_articulation_actions(self, cmd_plan: JointState) -> List[ArticulationAction]:
        """
        Joints that are not part of the plan (e.g. fingers of a gripper not modelled
        in cuRobo) are set to NaN so that they are ignored when the action is applied.
        """
        dof_names = self.get_js_names
        plan_idx = [dof_names.index(name) for name in cmd_plan.joint_names]
        positions = cmd_plan.position.cpu().numpy()
        velocities = cmd_plan.velocity.cpu().numpy()

        if plan_idx == list(range(len(dof_names))):
            return [ArticulationAction(positions[i], velocities[i]) for i in range(len(cmd_plan))]

        actions = []
        for i in range(len(cmd_plan)):
            full_positions = np.full(len(dof_names), np.nan)
            full_velocities = np.full(len(dof_names), np.nan)
            full_positions[plan_idx] = positions[i]
            full_velocities[plan_idx] = velocities[i]
            actions.append(ArticulationAction(full_positions, full_velocities))
        return actions
    
    def _joint_state_to_device(self, joints_state: JointsState) -> JointsState:
        """
        """
        cu_js = JointState(
            position=self.tensor_args.to_device(joints_state.positions),
            velocity=self.tensor_args.to_device(joints_state.velocities),
            acceleration=self.tensor_args.to_device(joints_state.velocities),
            jerk=self.tensor_args.to_device(joints_state.velocities),
            joint_names=self.get_js_names,
        )
        cu_js.velocity *= 0.0
        cu_js.acceleration *= 0.0
        cu_js.jerk *= 0.0
        cu_js = cu_js.get_ordered_joint_state(self.motion_gen.kinematics.joint_names)
        return cu_js
    
    def path_trajectory(self,
                        articulation: Articulation,
                        start_positions: np.ndarray,
                        steps: List[np.ndarray],
                        speed: float = 1.0) -> List[ArticulationAction]:
        """Lula's time-optimal trajectory of the ee frame from where `start_positions` (the arm's)
        put it, by `steps` one after the other - translations in the robot's base frame, the
        orientation kept - played `speed` times as fast (<= 1: slower than Lula's limits allow).
        [] if Lula finds none. The lift and the linear test (grasp_tests.py)."""
        start_positions = np.asarray(start_positions, dtype=float)[:self._n_arm_joints]
        position, rotation = self.fk(start_positions)
        w, x, y, z = rot_matrix_to_quat(rotation)

        composite_path_spec = lula.create_composite_path_spec(start_positions)
        task_space_spec = lula.create_task_space_path_spec(lula.Pose3(lula.Rotation3(w, x, y, z), position))
        position = np.array(position, dtype=float)
        for step in steps:
            position = position + step
            task_space_spec.add_translation(position)
        composite_path_spec.add_task_space_path_spec(
            task_space_spec, lula.CompositePathSpec.TransitionMode.FREE
        )

        trajectory = None
        try:
            trajectory = self._taskspace_trajectory_generator.compute_task_space_trajectory_from_path_spec(
                composite_path_spec, self._ee_frame
            )
        except Exception as e:  # Lula raises for a path it cannot follow
            print(f"Lula: {e}")
        if trajectory is None:
            print("No trajectory could be computed")
            return []
        return ArticulationTrajectory(articulation, trajectory, PHYSICS_DT * speed).get_action_sequence()

    def pose_trajectory(self,
                        articulation: Articulation,
                        start_positions: np.ndarray,
                        poses: List[tuple]) -> List[ArticulationAction]:
        """The arm through `poses` of the ee frame - (position, rotation matrix) in the robot's
        base frame - one per physics step, each found by Lula's IK from the step before. [] where
        IK finds none or a joint would jump (another configuration of the arm). Rotate and shake
        (grasp_tests.py): they follow their sine exactly, which Lula's time-optimal trajectories
        would not."""
        joint_names = self._kinematics_solver.get_joint_names()
        indices = np.array([articulation.get_dof_index(name) for name in joint_names])
        previous = np.asarray(start_positions, dtype=float)[:self._n_arm_joints]
        positions = []
        for position, rotation in poses:
            solution, success = self._kinematics_solver.compute_inverse_kinematics(
                self._ee_frame, np.asarray(position, dtype=float), rot_matrix_to_quat(rotation),
                warm_start=previous, position_tolerance=IK_POSITION_TOLERANCE,
                orientation_tolerance=IK_ORIENTATION_TOLERANCE,
            )
            if not success or np.max(np.abs(solution - previous)) > IK_MAX_JUMP:
                print(f"IK: no smooth solution at step {len(positions)} of {len(poses)}")
                return []
            positions.append(solution)
            previous = solution
        actions = []
        for k, q in enumerate(positions):
            before, after = positions[max(k - 1, 0)], positions[min(k + 1, len(positions) - 1)]
            span = (min(k + 1, len(positions) - 1) - max(k - 1, 0)) * PHYSICS_DT
            velocities = (after - before) / span if span > 0 else np.zeros_like(q)
            actions.append(ArticulationAction(joint_positions=q, joint_velocities=velocities, joint_indices=indices))
        return actions

    def pendulum_forward(
        self,
        franka_art_controller: ArticulationController,
        current_joint_positions: Optional[np.ndarray],
        current_joint_velocities: Optional[np.ndarray],
        reached_max: bool,
        reached_min: bool,
        joint_limits: tuple[float, float],
        idx: int,
        speed: float,
    ) -> tuple[ArticulationAction, bool, bool, bool]:
        """
        joint_limits: (min, max) position of the pendulum joint `idx` (a dof index), which turns
        at `speed` [rad/s] between them.
        """
        min_joint_position, max_joint_position = joint_limits
        franka_art_controller.switch_dof_control_mode(
            dof_index=idx, mode="velocity"
        )
        target_joint_velocities = [None] * current_joint_velocities.shape[0]

        # Überprüfen, ob die max oder min Position erreicht wurde
        if current_joint_positions[idx] > max_joint_position:
            reached_max = True
            spin_left = False
        elif current_joint_positions[idx] < min_joint_position:
            reached_min = True
            spin_left = True
        else:
            # Beibehalten der aktuellen Geschwindigkeit
            spin_left = current_joint_velocities[idx] > 0

        # Prüfen, ob beide Endpunkte erreicht wurden
        period_complete = reached_max and reached_min

        # Geschwindigkeit basierend auf der Drehrichtung setzen
        if spin_left:
            target_joint_velocities[idx] = speed
        else:
            target_joint_velocities[idx] = -speed

        # Wenn eine Periode abgeschlossen ist, zurücksetzen
        if period_complete:
            reached_max = False
            reached_min = False

        target_joints = ArticulationAction(joint_velocities=target_joint_velocities)

        return target_joints, period_complete, reached_max, reached_min
    
    def spin_ee_forward(
        self,
        franka_art_controller: ArticulationController,
        current_joint_positions: Optional[np.ndarray],
        current_joint_velocities: Optional[np.ndarray] = None,
    ) -> ArticulationAction:
        """
        """
        last_arm_joint = self._n_arm_joints - 1
        franka_art_controller.switch_dof_control_mode(
                dof_index=last_arm_joint, mode="velocity"
        )
        target_joint_velocities = [None] * current_joint_velocities.shape[0]

        target_joint_velocities[last_arm_joint] = self.speed

        target_joints = ArticulationAction(joint_velocities=target_joint_velocities)

        return target_joints

    def fk(self, joint_positions: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """
        """
        position, rotation = self._kinematics_solver.compute_forward_kinematics(
            self._ee_frame, np.asarray(joint_positions)[:self._n_arm_joints]
        )
        return position, rotation

    def tcp(self, joint_positions: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """The TCP (position, rotation) in the robot base frame: the ee frame's, moved by
        tcp_offset and turned by tcp_yaw - the same as fk() where the robot has neither."""
        position, rotation = self.fk(joint_positions)
        return position + rotation @ self._tcp_offset, rotation @ self._tcp_turn

    def ee_pose(self, tcp_position: np.ndarray, tcp_rotation: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Where the ee frame is for this TCP pose (in the robot base frame) - tcp() backwards."""
        rotation = tcp_rotation @ self._tcp_turn.T
        return tcp_position - rotation @ self._tcp_offset, rotation

    def _world_to_base(self, vector: np.ndarray) -> np.ndarray:
        """Express a world-frame direction in the robot base frame."""
        return self.base_rotation.T @ vector

    def visulize_collsion_spheres(self, step_index, articulation: Articulation) -> None:
        """
        """
        if step_index % 2 == 0:
            joints_state = articulation.get_joints_state()
            js_names = articulation.dof_names
            if np.any(np.isnan(joints_state.positions)):
                log_error("isaac sim has returned NAN joint position values.")
            cu_js = JointState(
                position=self.tensor_args.to_device(joints_state.positions),
                velocity=self.tensor_args.to_device(joints_state.velocities),
                acceleration=self.tensor_args.to_device(joints_state.velocities),
                jerk=self.tensor_args.to_device(joints_state.velocities),
                joint_names=js_names,
            )
            cu_js.velocity *= 0.0
            cu_js.acceleration *= 0.0
            cu_js.jerk *= 0.0
            cu_js = cu_js.get_ordered_joint_state(self.motion_gen.kinematics.joint_names)
            cu_js = cu_js.unsqueeze(0).repeat_seeds(self.batch)
            sph_list = self.motion_gen.kinematics.get_robot_as_spheres(cu_js.position)

            if self.spheres is None:
                self.spheres = []
                # create spheres:

                for si, s in enumerate(sph_list[0]):
                    sp = sphere.VisualSphere(
                        prim_path="/curobo/robot_sphere_" + str(si),
                        position=np.ravel(s.position),
                        radius=float(s.radius),
                        color=np.array([0, 0.8, 0.2]),
                    )
                    self.spheres.append(sp)
            else:
                for si, s in enumerate(sph_list[0]):
                    if not np.isnan(s.position[0]):
                        self.spheres[si].set_world_pose(position=np.ravel(s.position))
                        self.spheres[si].set_radius(float(s.radius))
    
    def reset(self) -> None:
        """
        """
        self.motion_gen.reset(reset_seed=True)
