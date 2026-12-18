"""Simulation Viewer – orchestrates environments, robot control, and scene management."""

import os
import itertools
import json
import zlib
from typing import Dict, List, Optional

import numpy as np
from scipy.spatial.transform import Rotation as R
import toml

from pxr import Usd
import omni.usd

from omni.isaac.core import World
from omni.isaac.core.articulations import Articulation
from omni.isaac.core.utils.types import ArticulationAction
from omni.isaac.core.prims import RigidPrimView
from omni.isaac.core.prims.geometry_prim import GeometryPrim
from omni.isaac.core.objects.cuboid import DynamicCuboid, FixedCuboid
from omni.isaac.core.objects import cuboid, sphere
from omni.isaac.core.utils.prims import get_prim_at_path, delete_prim
from omni.isaac.core.utils.rotations import (
    euler_angles_to_quat,
    rot_matrix_to_quat,
    matrix_to_euler_angles,
)
from omni.isaac.core.utils.viewports import set_camera_view
from omni.isaac.sensor.scripts.effort_sensor import EffortSensor
from omni.isaac.cloner import GridCloner

from curobo.util_file import load_yaml

import esdf
import gpu_memory
import grasp_files
import grasp_results
import grasp_tests
import partial_output
import placement
import run_status
import setups
import test_sets
from setups import Setup
from test_sets import TestSet
from geometry import DynamicObject
from controller import RobotController
from scene import Scene
from environment import Environment, EnvironmentScheduler
from observer import RobotObserver
from utils import limited_filename
from robot import (
    RobotSpec,
    load_robot_spec,
    create_base_robot,
    create_cloned_robot,
    configure_robot_prims,
    finger_dof_indices,
    set_robot_local_position,
)
from constants import *


def _file_stamp(path: str) -> Optional[list]:
    """A file's size and modification time - None where there is none."""
    try:
        stat = os.stat(path)
    except OSError:
        return None
    return [stat.st_size, stat.st_mtime_ns]


# ---------------------------------------------------------------------------
# SimViewer
# ---------------------------------------------------------------------------


class SimViewer:
    """Orchestrates the simulation: environments, robot control, and scene transitions.

    Args:
        world: Isaac Sim World object.
        scene_paths: List of paths to scene files.
        root_path: Root USD path for cloned environments.
        robot_config: Path to the robot TOML config file.
        robot: Robot name ("franka" or "ur5e"). Overrides ``robot`` from the config.
        debug: Load only one environment (robot + scene) without computing or
            executing grasp trajectories.
        max_env: Environments simulated side by side (``1`` with ``debug``).
        controller_batch_size: Grasps cuRobo plans at once.
        motion_gen: cuRobo MotionGenConfig settings (motion_gen_settings.MOTION_GEN),
            the defaults where left out.
        plan: cuRobo MotionGenPlanConfig settings (motion_gen_settings.PLAN), the
            defaults where left out.
        setup: The robot, where it stands at the table and its start joints (setups.py),
            instead of graspsim's own placement relative to each object. Its output goes into
            setups/<name>/ next to each scene.yaml.
        plan_only: Only plan and save each scene's trajectories, without executing them.
        max_trajectories: Per object at most this many trajectories, planned and tested (0: all) -
            of grasps picked at random (_random_order).
            For debugging; the output gets _max<N> in its name (utils.limited_filename).
        start_variance: Each trajectory from start joints of its own near the start joints
            (graspsim.py: start_variance; controller.plan), recorded with the output. Each grasp
            test starts from its trajectory's first waypoint. None: all from the start joints.
        test_set: The tests after closing (test_sets.py), the standard's where None. Its results
            go into its own dataset file (test_sets.dataset_file).
        objects: Only these object indices are planned and tested (None: all).
        trial: A trial run from the page: nothing is written - neither dataset nor trajectories.
        replan: Every scene planned anew, its planned trajectories not taken (graspsim.py --rerun).
        retest: The scenes done already tested anew (graspsim.py --retest): planned trajectories
            taken whatever start variance they were planned with.
        mesh_detail: The objects' meshes (graspsim.py --mesh_detail, mesh_detail.py): full, or
            each object's simplified copy where it has one - recorded with the output.
    """

    def __init__(
        self,
        world: World,
        scene_paths: List[str],
        root_path: str,
        robot_config: str,
        robot: Optional[str] = None,
        debug: bool = False,
        max_env: int = MAX_ENV,
        controller_batch_size: int = CONTROLLER_BATCH_SIZE,
        motion_gen: Optional[dict] = None,
        plan: Optional[dict] = None,
        setup: Optional[Setup] = None,
        plan_only: bool = False,
        max_trajectories: int = 0,
        start_variance: Optional[dict] = None,
        test_set: Optional[TestSet] = None,
        objects: Optional[set] = None,
        trial: bool = False,
        replan: bool = False,
        retest: bool = False,
        mesh_detail: str = "full",
    ) -> None:
        self.world = world
        self.mesh_detail = mesh_detail
        # The scene's objects loaded from their simplified copy (setup_world)
        self.simplified_meshes: List[str] = []
        self.setup = setup
        self.test_set = test_set if test_set is not None else test_sets.standard()
        self.tests = self.test_set.tests
        self.objects = objects
        self.trial = trial
        self.replan = replan
        self.retest = retest
        run_status.emit(
            "test_set",
            name=self.test_set.name,
            tests=[{"name": t["name"], "type": t["type"]} for t in self.tests],
            trial=trial,
        )
        self.plan_only = plan_only
        self.max_trajectories = max_trajectories
        self.start_variance = start_variance
        self.debug = debug
        self.max_env = max_env
        self.controller_batch_size = controller_batch_size
        self.motion_gen_settings = motion_gen
        self.plan_settings = plan
        self.scene_paths = scene_paths
        self.scene_roots = [os.path.dirname(path) for path in scene_paths]

        self.scene_path_idx = 0
        self.root_path = root_path
        self.n_env = 1 if debug else max_env

        self.robot_config = self._load_robot_config(robot_config)
        self.robot_spec: RobotSpec = load_robot_spec(
            self.robot_config, setup.robot if setup is not None else robot
        )
        if setup is not None:
            # Upright on the table, turned as the setup has it - not tilted towards each object.
            self.robot_spec = self.robot_spec.with_setup(setup)
            print(f"Robot: {self.robot_spec.name}, setup {setup.name}")
        else:
            print(f"Robot: {self.robot_spec.name}")

        # --- State tracking ---
        self._init_phase_state()
        self._init_action_sequences()
        self._init_object_state()

        self.table_height = DEFAULT_TABLE_HEIGHT

        # --- Joint force tracking ---
        # TODO: Move into a dedicated Robot class
        self.joint_forces: Dict[str, RigidPrimView] = {}
        self.collision_table: Optional[FixedCuboid] = None

        # --- Grid Cloner ---
        self.cloner = GridCloner(spacing=SPACING, num_per_row=NUM_PER_ROW)
        self.target_paths = self.cloner.generate_paths(root_path=root_path, num_paths=self.n_env)
        self.base_path = self.target_paths[0]
        self.base_robot_path = self.base_path + self.robot_spec.subpath
        self.work_positions, self.work_orientations = self.cloner.get_clone_transforms(self.n_env)
        self.base_work_position = self.work_positions[0]
        self.base_work_orientation = self.work_orientations[0]

        self._log_work_positions()

        # --- Setup ---
        self.envs: List[Environment] = []
        self.setup_physics_context()
        self.setup_world()
        self.config_robot()

        # --- Robot positioning ---
        self.robot_positions = self.calculate_robot_positions(
            self.envs[0].scene, self.robot_spec.init_position, self.table_height
        )
        if debug:
            # Objects without grasps have a zero placeholder pose, which would put
            # the robot below the table -> use the first object with grasps.
            self.obj_id = self._first_object_with_grasps(self.envs[0].scene)
        self.set_roboter_position(self.robot_positions[self.obj_id])

        self._log_robot_positions()

        # One per object, as the controller reads them (like robot_positions) - not one per
        # environment: with fewer environments than objects, planning ran out of them.
        self.robot_orientations = [self.envs[0].robot.get_local_pose()[1]] * len(self.robot_positions)

        self.world.scene.enable_bounding_boxes_computations()
        set_camera_view(
            eye=CAMERA_EYE,
            target=CAMERA_TARGET,
            camera_prim_path=CAMERA_PRIM_PATH,
        )

        if debug:
            # No controller/observer/scheduler and no physics callback:
            # nothing gets planned or executed, the scene can just be inspected.
            print("Debug mode: 1 environment, no grasp planning/execution")
            return

        # --- Controller ---
        self.controller = RobotController(
            name="collision_free_trajectory_generator",
            articulation=self.envs[0].articulation,
            robot_positions=self.robot_positions,
            robot_orientations=self.robot_orientations,
            offset_position=np.array(self.base_work_position),
            batch=self.controller_batch_size,
            warmup=True,
            robot_spec=self.robot_spec,
            motion_gen=self.motion_gen_settings,
            plan=self.plan_settings,
        )
        self.warmup = False

        # --- Observer ---
        self.robot_observer = RobotObserver(
            envs=self.envs,
            work_positions=self.work_positions,
            robot_positions=self.robot_positions,
            controller=self.controller,
            leftfinger=self.joint_forces[self.robot_spec.finger_links[0]],
            rightfinger=self.joint_forces[self.robot_spec.finger_links[1]],
            hand_link=self.robot_spec.hand_link,
            num_tests=len(self.tests),
        )

        # --- Environment Scheduler ---
        self.environment_scheduler = EnvironmentScheduler(envs=self.envs, start_id=self.obj_id)

        # --- Physics callback ---
        # What stopped the run in physics_step: graspsim.py raises it
        self.failure: Optional[BaseException] = None
        self.world.add_physics_callback("physics_steps", callback_fn=self.physics_step)

        self.load_trajectories = not self.replan

    # ------------------------------------------------------------------
    # Initialization helpers
    # ------------------------------------------------------------------

    @staticmethod
    def _load_robot_config(path: str) -> dict:
        """Load robot configuration from a TOML file, or return empty dict."""
        if not path:
            return {}
        with open(path, "r") as f:
            return toml.load(f)

    @staticmethod
    def _first_object_with_grasps(scene: Scene) -> int:
        has_grasps = scene.has_grasps()
        if not any(has_grasps):
            print("[WARN] No object in the scene has grasps, using object 0")
            return 0
        obj_id = has_grasps.index(True)
        print(f"Robot placed for object {obj_id} ({scene.names[obj_id]})")
        return obj_id

    def _init_phase_state(self) -> None:
        """Initialize phase-0 state variables."""
        self.slip: dict = {}
        self.grasp: dict = {}
        self.grasp_single: dict = {}
        # Objects a run stopped in this scene had tested (partial_output): not tested again
        self._resumed: set = set()

        self.cmd_plan = None
        self.succ_idx = None
        self.cmd_idx_list = [0] * self.max_env
        self._settle_time = [0] * self.max_env
        self._t_close = [0] * self.max_env

    def _init_action_sequences(self) -> None:
        """Initialize the tests' state for all environments: which test (0: the lift), its run
        (grasp_tests.TestRun) and the arm's joint targets the test before ended with."""
        self._test_index = [0] * self.n_env
        self._test_run: List[Optional[grasp_tests.TestRun]] = [None] * self.n_env
        self._test_end_positions: List[Optional[np.ndarray]] = [None] * self.n_env

    def _init_object_state(self) -> None:
        """Initialize object iteration state."""
        self.obj_id = 0
        self.prev_obj_id = self.obj_id
        self.prev_state = None
        self.n_obj: Optional[int] = None
        self._next_scene = False
        self._finished = False

        # For the page (run_status): grasp poses per object, the current object's tested grasps,
        # the environments as last reported and when
        self._status_poses: List[int] = []
        self._tested: set = set()
        self._status_envs: Optional[list] = None
        self._status_envs_step = 0

    # ------------------------------------------------------------------
    # Logging helpers
    # ------------------------------------------------------------------

    def _log_work_positions(self) -> None:
        print("------ Work Positions -------")
        for wp in self.work_positions:
            print(wp)

    def _log_robot_positions(self) -> None:
        print("------ Robot Positions -------")
        for rp in self.robot_positions:
            print(rp)

    def setup_physics_context(
        self,
        physics_dt: float = PHYSICS_DT,
        gpu_dynamics: bool = False,
        stabilization: bool = False,
        gravity: float = GRAVITY,
    ) -> None:
        """Configure physics context options (timestep, gravity, GPU dynamics)."""
        physics_context = self.world.get_physics_context()
        physics_context.enable_gpu_dynamics(gpu_dynamics)
        physics_context.enable_stablization(stabilization)  # NOTE: API typo is upstream
        physics_context.set_physics_dt(physics_dt)
        physics_context.set_gravity(gravity)

    def setup_world(self) -> None:
        """Set up all environments: base scene, clones, robots, and collision geometry.

        Note:
            If views have been added to the world scene (e.g., ``world.scene.add(prims)``),
            they will be automatically initialized when the world is reset.

        Warning:
            ``prim.initialize()`` must be called before interacting with any other
            class method. This happens implicitly via ``world.reset()``.
        """
        scene_path_file = self.scene_paths[self.scene_path_idx]
        print(f"Loading scene: {scene_path_file}")

        base_scene = Scene.from_dict(
            load_yaml(scene_path_file), self.root_path, scene_path_file, robot=self.robot_spec.name,
            finger_extension=self.robot_spec.finger_extension, mesh_detail=self.mesh_detail,
        )
        self.simplified_meshes = list(base_scene.simplified)
        if self.mesh_detail != "full":
            print(f"Simplified meshes: {', '.join(self.simplified_meshes) or 'none'}")
        # Which of the sampler's files (grasp_files): what the scene's output says it was made from
        self.grasp_file = os.path.basename(base_scene.grasp_path)
        self.grasp_path = base_scene.grasp_path
        print(f"Grasps: {base_scene.grasp_path}")

        self._add_ground_plane()
        self._setup_base_environment(base_scene)
        self._clone_environments(base_scene)
        self._create_collision_table(base_scene)

        for env in self.envs:
            self.world.scene.add(env)

    def clean_world(self) -> None:
        """Remove all environments, collision geometry, and joint force views from the world."""
        self._remove_collision_table()
        self._remove_joint_force_views()
        self._remove_environments()

    def update_obstacle_world(self) -> None:
        """Query obstacles from the base environment and update the motion planner's world."""
        obstacles = self.controller.get_obstacles(
            only_paths=[self.base_path],
            ignore_paths=[self.base_path + p for p in self.robot_spec.prim_subpaths],
        )

        self._log_obstacles(obstacles)
        self.controller.update_world(obstacles)

    # ------------------------------------------------------------------
    # setup_world helpers
    # ------------------------------------------------------------------

    def _add_ground_plane(self) -> None:
        """Add a ground plane if it doesn't already exist."""
        name = "default_ground_plane"
        if not self.world.scene.object_exists(name=name):
            self.world.scene.add_default_ground_plane(name=name)

    def _setup_base_environment(self, base_scene: Scene) -> None:
        """Create the base (source) environment with robot, articulation, and scene objects."""
        base_path = self.target_paths[0]

        # Robot
        base_robot = create_base_robot(
            self.robot_spec,
            env_path=base_path,
            name=f"{self.robot_spec.name}_0",
        )
        base_articulation = Articulation(
            prim_path=self.base_robot_path,
            name="articulation_0",
            enable_dof_force_sensors=True,
        )

        # Clone source prim to all target paths
        self.cloner.clone(
            source_prim_path=base_path,
            prim_paths=self.target_paths,
            copy_from_source=True,
        )

        # Scene objects
        table = self._create_table(base_path, env_index=0)
        objects = self._create_scene_objects(base_path, base_scene.names, env_index=0)

        base_scene.objects = objects
        base_scene.table = table

        self.envs.append(
            Environment(
                prim_path=base_path,
                name="environment_0",
                scene=base_scene,
                robot=base_robot,
                robot_articulation=base_articulation,
            )
        )

    def _clone_environments(self, base_scene: Scene) -> None:
        """Create cloned environments for parallel evaluation."""
        for i, path in enumerate(self.target_paths[1:], start=1):
            table = self._create_table(path, env_index=i)
            objects = self._create_scene_objects(path, base_scene.names, env_index=i)

            scene = Scene(
                objects=objects,
                table=table,
                work_path=path,
                names=base_scene.names,
                name="scene",
                prim_path=f"{path}{SCENE_SUBPATH}",
            )

            robot_path = f"{path}{self.robot_spec.subpath}"
            robot = create_cloned_robot(
                self.robot_spec,
                prim_path=robot_path,
                name=f"{self.robot_spec.name}_{i}",
            )
            articulation = Articulation(
                prim_path=robot_path,
                name=f"articulation_{i}",
                enable_dof_force_sensors=True,
            )

            self.envs.append(
                Environment(
                    prim_path=path,
                    name=f"environment_{i}",
                    scene=scene,
                    robot=robot,
                    robot_articulation=articulation,
                )
            )

    def _create_table(self, env_path: str, env_index: int) -> DynamicObject:
        """Create a table DynamicObject for a given environment."""
        return DynamicObject(
            prim_path=f"{env_path}{SCENE_SUBPATH}/table",
            name=f"table_{env_index}",
            collision=True,
            rigid_body_physics=False,
            approximation=None,
            use_visual_material=False,
            visual_material=False,
            use_physics_material=True,
        )

    def _create_scene_objects(
        self, env_path: str, names: List[str], env_index: int
    ) -> List[DynamicObject]:
        """Create all scene objects (excluding the table) for a given environment."""
        objects = []
        for name in names:
            obj = DynamicObject(
                prim_path=f"{env_path}{SCENE_SUBPATH}/{name}",
                name=f"{name}_{env_index}",
                color=np.random.rand(1, 3),
                use_visual_material=True,
                use_physics_material=True,
            )
            objects.append(obj)
        return objects

    def _create_collision_table(self, base_scene: Scene) -> None:
        """Create a thin fixed cuboid on the table surface for collision detection."""
        table = self.envs[0].scene.table
        bb = table.compute_bb()

        scale = np.array(bb[3:]) - np.array(bb[:3])
        scale[2] = 0.01  # Thin slab on the table surface

        position = table.get_world_pose()[0]
        position[2] = bb[-1] - scale[2]
        print("position :", position, scale)
        self.collision_table = FixedCuboid(
            prim_path=f"{self.target_paths[0]}{SCENE_SUBPATH}/collision_table",
            name="collision_table",
            position=position,
            scale=scale,
            visible=True,
        )
        self.world.scene.add(self.collision_table)

    # ------------------------------------------------------------------
    # clean_world helpers
    # ------------------------------------------------------------------

    def _remove_collision_table(self) -> None:
        """Delete the collision table prim and unregister it from the scene."""
        collision_table = self.world.scene.get_object("collision_table")
        delete_prim(collision_table.prim_path)
        self.world.scene.remove_object(collision_table.name, registry_only=True)

    def _remove_joint_force_views(self) -> None:
        """Unregister all joint force views from the scene."""
        for link in self.robot_spec.contact_links:
            if link in self.joint_forces:
                self.world.scene.remove_object(
                    self.joint_forces[link].name, registry_only=True
                )
        self.joint_forces.clear()

    def _remove_environments(self) -> None:
        """Delete all environment prims and unregister them from the scene."""
        for env in self.envs:
            env.delete()
            self.world.scene.remove_object(env.name, registry_only=True)
        self.envs.clear()

    # ------------------------------------------------------------------
    # Logging helpers
    # ------------------------------------------------------------------

    @staticmethod
    def _log_obstacles(obstacles) -> None:
        """Print obstacle information for debugging."""
        print("---------- Obstacles ----------")
        for obj in obstacles.objects:
            print("------------------------------------------------------------")
            print(f"  Name:        {obj.name}")
            print(f"  Position:    {obj.pose[:3]}")
            print(f"  Orientation: {obj.pose[3:]}")

    def config_robot(self) -> None:
        """Configure robot collision geometry, contact sensors, and joint limits.

        This method:
        1. Creates contact force views for tracked links.
        2. Configures convex decomposition for fingers (and hand).
        3. Disables collision on non-essential links.
        4. Overrides joint limits and adds armature for stabilization.

        What exactly is configured is defined by the robot spec (see robot.py).
        """
        self._setup_contact_force_views()

        for path in self.target_paths:
            configure_robot_prims(self.robot_spec, path)

    def _setup_contact_force_views(self) -> None:
        """Create RigidPrimViews to track contact forces on robot links."""
        # Wildcard path to match all cloned environments
        env_paths_expr = self.target_paths[0][:-1] + "*"

        for link in self.robot_spec.contact_links:
            view = RigidPrimView(
                prim_paths_expr=f"{env_paths_expr}/{link}",
                name=f"{link.replace('/', '_')}_view",
                reset_xform_properties=False,
                track_contact_forces=True,
                prepare_contact_sensors=True,
                contact_filter_prim_paths_expr=self.target_paths,
            )
            self.joint_forces[link] = view
            self.world.scene.add(view)

    # ------------------------------------------------------------------
    # Robot positioning
    # ------------------------------------------------------------------

    def set_roboter_position(self, position: np.ndarray) -> None:
        """Set the local position of all robots across all environments.

        Args:
            position: Target position as a 3D numpy array [x, y, z].
        """
        for env in self.envs:
            set_robot_local_position(
                self.robot_spec, env.robot, env.prim_path, position, env.articulation
            )

    def calculate_robot_positions(
        self,
        scene: Scene,
        init_robot_pos: np.ndarray,
        table_height: float = DEFAULT_TABLE_HEIGHT,
    ) -> List[np.ndarray]:
        """Calculate individual robot positions for each object in the scene.

        The robot is positioned relative to the mean grasp pose of each object,
        offset by the initial robot position and table height.

        Args:
            scene: Scene containing the objects and their grasp information.
            init_robot_pos: Base robot position [x, y, z] (without table height).
                With ``base_on_table`` the grasp height is not added to z.
            table_height: Height of the table surface.

        Returns:
            List of 3D position arrays, one per object.
        """
        if self.setup is not None:
            return self._setup_robot_positions(scene)

        # Get mean grasp positions with table-height offset removed
        ee_offset = np.array([0, 0, -table_height])
        grasps = scene.get_grasps(end_effector_offset=ee_offset)
        mean_positions = [
            np.mean(grasp.position.cpu().numpy(), axis=0) for grasp in grasps
        ]

        # Compose final robot positions
        base_position = np.array([
            init_robot_pos[0],
            init_robot_pos[1],
            init_robot_pos[2] + table_height,
        ])

        if self.robot_spec.base_on_table:
            for offset in mean_positions:
                offset[2] = 0.0

        return [base_position + offset for offset in mean_positions]
    
    def _setup_robot_positions(self, scene: Scene) -> List[np.ndarray]:
        """With a setup: the same base for every object, on this scene's table top where the
        setup puts it (placement.py) - in the environment's frame, the scene.yaml's."""
        env_origin = np.asarray(self.base_work_position, dtype=float)
        aabb = np.asarray(scene.table.compute_bb(), dtype=float) - np.concatenate([env_origin, env_origin])
        self.table_top = placement.TableTop.from_aabb(aabb)
        x, y = self.setup.where.spot(self.table_top)
        self.setup_base = np.array([x, y, self.table_top.z])
        print(f"Setup {self.setup.name}: robot base {self.setup_base}, table top {self.table_top}")
        return [self.setup_base.copy() for _ in range(scene.num_objects)]

    def reset(self) -> None:
        """Reset all environments, robots, and internal state to initial conditions.

        Should be called after ``world.reset()`` to bring the viewer back to a
        clean state for the next scene or evaluation run.
        """
        if self._next_scene:
            # world.reset() puts every prim where the one at its path was when the simulation first
            # started: an object that an earlier scene of the run has as well stood at its place
            # there - beside its grasps, or inside a higher table - until the scene's second object.
            for env in self.envs:
                env.scene.reset()
        self._reset_robots()
        self._init_phase_state()
        self._init_action_sequences()
        self._init_object_state()

    def _reset_robots(self) -> None:
        """Post-reset all robots and articulations across environments."""
        default_positions = self.robot_spec.default_joint_positions
        for env in self.envs:
            if self.setup is not None:
                # The setup's start joints, by name - in the articulation's own order.
                default_positions = self.setup.home_positions(env.articulation.dof_names)
            if default_positions is not None:
                env.robot.set_joints_default_state(positions=np.array(default_positions))
                env.articulation.set_joints_default_state(positions=np.array(default_positions))
            env.robot.post_reset()
            env.articulation.post_reset()

    # ------------------------------------------------------------------
    # Single-environment reset
    # ------------------------------------------------------------------

    def reset_environment(self, env_index: int) -> None:
        """Reset a single environment to prepare it for the next object evaluation.

        This resets the robot control mode, scene placement, and all per-environment
        tracking state (timers, action sequences, pendulum counters).

        Args:
            env_index: Index of the environment to reset.
        """
        env = self.envs[env_index]

        self._reset_robot_control_mode(env)
        self._reset_scene_placement(env)
        self._reset_env_tracking_state(env_index)

        if env.get_env_state() == Environment.State.TERMINATED:
            env.set_env_state(Environment.State.FINISHED)

    def _reset_robot_control_mode(self, env: Environment) -> None:
        """Switch robot back to position control (the pendulum's joints are velocity controlled)
        and post-reset."""
        controller = env.robot.get_articulation_controller()
        for test in self.tests:
            if test["type"] == "pendulum":
                controller.switch_dof_control_mode(
                    dof_index=env.articulation.get_dof_index(test["robots"][self.robot_spec.name]["joint"]),
                    mode="position",
                )
        controller.switch_control_mode(mode="position")
        env.robot.post_reset()
        env.articulation.post_reset()

    def _reset_scene_placement(self, env: Environment) -> None:
        """Reset the scene and shift it away from the workspace."""
        env.scene.reset()
        env.shift_scene(offset=SCENE_SHIFT_BACK)
        env.scene._scene_permeability = False

    def _reset_env_tracking_state(self, env_index: int) -> None:
        """Reset all per-environment tracking variables to their initial values."""
        self._settle_time[env_index] = 0.0
        self._t_close[env_index] = 0.0

        self._test_index[env_index] = 0
        self._test_run[env_index] = None
        self._test_end_positions[env_index] = None
        self.envs[env_index].test_index = None

        self.cmd_idx_list[env_index] = 0

    # ------------------------------------------------------------------
    # Environment termination
    # ------------------------------------------------------------------

    def terminate_environment(self, env_index: int) -> None:
        """Force-terminate an environment by stopping the robot and maxing out timers.

        This is used when an environment reaches a failure condition and should
        no longer execute any actions in the current evaluation cycle.

        Args:
            env_index: Index of the environment to terminate.
        """
        env = self.envs[env_index]

        # Stop all joint motion
        env.robot.set_joint_velocities(np.zeros(env.articulation.num_dof))

        # Max out timers to skip settle/close phases
        self._settle_time[env_index] = MAX_SETTLE_TIME
        self._t_close[env_index] = MAX_CLOSE_TIME

        # No test left to run
        self._test_index[env_index] = len(self.tests)
        self._test_run[env_index] = None

    @property
    def get_step_index(self) -> int:
        """
        """
        return self.world.current_time_step_index

    def physics_step(self, step_size: float) -> None:
        """Execute one simulation step: plan, act, observe, and clean up.

        Called automatically before every physics frame via the world callback. Kit only logs
        what the callback raises and goes on stepping, so a run whose planning failed would try
        it again every step: such an error - and the GPU running out of memory anywhere - is kept
        (failure) for graspsim.py's loop to stop the run with, and the steps after it do nothing.

        Args:
            step_size: Time elapsed since the last physics step (depends on physics_dt).
        """
        if self.failure is not None:
            return
        try:
            self._physics_step()
        except Exception as e:
            if self.cmd_plan is not None and not gpu_memory.is_out_of_memory(e):
                raise
            if gpu_memory.is_out_of_memory(e) and not isinstance(e, gpu_memory.GpuMemoryError):
                failure = gpu_memory.error(self.controller.batch, self.controller.planner_sizes, None)
                failure.__cause__ = e
                e = failure
            self.failure = e

    def raise_failure(self) -> None:
        """What made physics_step stop the run, if anything (graspsim.py: after each step)."""
        if self.failure is not None:
            raise self.failure

    def _physics_step(self) -> None:
        step_index = self.get_step_index

        if self.cmd_plan is None:
            self._plan_or_load_trajectories()
            if self.plan_only:
                self._on_scene_planned()
                return

        self.robot_observer.update(step_index, self.obj_id)
        self.obj_id, state, finished = self.environment_scheduler.step()

        next_obj = self.prev_obj_id != self.obj_id

        if next_obj:
            self._on_object_transition()

        if not finished:
            self._run_active_simulation(state, next_obj)
        else:
            self._on_scene_finished()

        # self.controller.visulize_collsion_spheres(step_index, self.envs[0].articulation)

    # ------------------------------------------------------------------
    # Trajectory planning / loading
    # ------------------------------------------------------------------

    def _plan_or_load_trajectories(self) -> None:
        """Load cached trajectories or compute new ones via motion planning."""
        self._next_scene = False
        self._emit_scene()

        loaded = self._try_load_trajectories() if self.load_trajectories else False
        if loaded and self.trial and self.objects is not None and not any(
            self.cmd_plan[o] for o in self.objects if o < len(self.cmd_plan)
        ):
            # Planned before, but nothing for the trial's objects: tried anew (and not saved)
            print(f"Trial run: no trajectories planned for objects {sorted(self.objects)} - planning them")
            loaded = False

        if not loaded:
            self._compute_and_save_trajectories()
        self._tested = set()
        run_status.emit(
            "trajectories",
            counts=[len(plans) for plans in self.cmd_plan],
            source="loaded" if loaded else "planned",
        )
        if not (self.plan_only or self.trial):
            self._resume_tests()
        self._initialize_scheduler_from_plan()

        # Shift all scenes out of the workspace initially
        for env in self.envs:
            env.shift_scene(offset=SCENE_SHIFT_BACK)

    def _try_load_trajectories(self) -> bool:
        """Attempt to load pre-computed trajectories from disk - with max_trajectories those of
        a run with the same limit, else a full run's, of which max_trajectories picked at random.

        Returns:
            True if loading succeeded, False otherwise.
        """
        names = [self._result_name(TRAJECTORIES_FILENAME), TRAJECTORIES_FILENAME]
        if self.trial:
            # A trial takes whatever was planned for the scene, the largest run's first
            directory = os.path.dirname(self._output_path(TRAJECTORIES_FILENAME))
            robot = None if self.setup is not None else self.robot_spec.name
            limits = sorted(grasp_results.trajectory_limits(directory, robot), reverse=True)
            names += [limited_filename(TRAJECTORIES_FILENAME, n) for n in limits if n]
        for filename in [self._output_path(name) for name in dict.fromkeys(names)]:
            if self.setup is not None and not setups.output_made_for(
                os.path.dirname(filename), self.setup, self.start_variance
            ):
                print(
                    f"No trajectories for setup {self.setup.name} as it is now and start variance "
                    f"{self.start_variance}: {filename}"
                )
                return False
            if not os.path.isfile(filename):
                print(f"No trajectories yet: {filename}")
                continue
            try:
                self.cmd_plan, self.succ_idx = self.controller.load_trajectorys(
                    filename=filename, start_variance=self.start_variance, grasps=self.grasp_file,
                    any_start_variance=self.retest,
                )
            except Exception as e:
                print(f"Fehler beim Laden der Trajektorien: {e}")
                continue
            print(f"Trajectories loaded: {filename}")
            self._limit_plan(filename)
            return True
        return False

    def _random_order(self, obj: int, n: int) -> np.ndarray:
        """0 .. n-1 in random order: the one object `obj`'s grasps are tried, or its trajectories
        taken, in with max_trajectories. The grasps file has a contact pair's grasps one after the
        other, so its first ones would all hold the object in a few places. Another order in every
        run - a trial run's stays the same for a scene, so that two drafts of a test set are
        tried on the same grasps."""
        seed = None
        if self.trial:
            scene = os.path.basename(self.scene_roots[self.scene_path_idx])
            seed = [zlib.crc32(scene.encode()), obj]
        return np.random.default_rng(seed).permutation(n)

    def _limit_plan(self, filename: str) -> None:
        """Of the trajectories loaded from `filename`, with max_trajectories: at most that many of
        each object, picked at random; with objects only theirs."""
        if self.max_trajectories and any(len(plans) > self.max_trajectories for plans in self.cmd_plan):
            picks = [
                self._random_order(obj, len(plans))[: self.max_trajectories] if len(plans) > self.max_trajectories
                else np.arange(len(plans))
                for obj, plans in enumerate(self.cmd_plan)
            ]
            self.cmd_plan = [[plans[i] for i in pick] for plans, pick in zip(self.cmd_plan, picks)]
            self.succ_idx = [idx[pick] for idx, pick in zip(self.succ_idx, picks)]
            if not self.trial:
                self._save_picked(filename, picks)
        if self.objects is not None:
            self.cmd_plan = [plans if o in self.objects else [] for o, plans in enumerate(self.cmd_plan)]
            self.succ_idx = [idx if o in self.objects else idx[:0] for o, idx in enumerate(self.succ_idx)]

    def _save_picked(self, filename: str, picks: List[np.ndarray]) -> None:
        """The trajectories picked from a full run's file, as this run's own: its dataset counts
        them by their place in the file beside it (grasp_results._pairs), and a run like this one
        - the next test set, or going on after a stop - takes the same ones."""
        path = self._output_path(self._result_name(TRAJECTORIES_FILENAME))
        with open(filename) as f:
            data = json.load(f)
        for key in ("cmd_plans", "idx_lists"):
            data[key] = [[values[i] for i in pick] for values, pick in zip(data[key], picks)]
        # Whole or not at all, as controller.save_trajectorys
        with open(path + ".tmp", "w") as f:
            json.dump(data, f, indent=4)
        os.replace(path + ".tmp", path)
        print(f"Picked {[len(pick) for pick in picks]} trajectories at random: {path}")

    def _compute_and_save_trajectories(self) -> None:
        """Compute trajectories via motion planning and save them to disk - each object's on its
        own as well as soon as it is planned (partial_output), so that a run like this one goes
        on with the objects left where one stopped while planning."""
        self.update_obstacle_world()
        print(f"Scene: {len(self.scene_paths)}/{self.scene_path_idx + 1}")

        grasps = self.envs[0].scene.get_grasps(
            end_effector_offset=self.base_work_position
        )
        path = self._output_path(self._result_name(TRAJECTORIES_FILENAME))
        rng = self._start_rng()
        done = None if self.trial else self._resume_planning(path, rng)
        self.cmd_plan, self.succ_idx = self.controller.plan(
            grasps,
            max_trajectories=self.max_trajectories,
            start_variance=self.start_variance,
            rng=rng,
            progress=self._emit_planning,
            objects=self.objects,
            done=done,
            planned=None if self.trial else (
                lambda obj, cmd, found, tried: self._save_planned(path, rng, obj, cmd, found, tried)
            ),
            order=self._random_order if self.max_trajectories else None,
        )

        if self.trial:
            print("Trial run: the trajectories are not saved")
        else:
            if self.setup is not None:
                earlier = setups.set_aside_earlier(os.path.dirname(path), self.setup, self.start_variance)
                if earlier:
                    print(f"Output for an earlier version of setup {self.setup.name} moved to {earlier}")
            self.controller.save_trajectorys(
                self.cmd_plan,
                self.succ_idx,
                path,
                start_variance=self.start_variance,
                grasps=self.grasp_file,
            )
            if self.setup is not None:
                self._save_setup_record()
            partial_output.remove(path)

    def _planning_key(self) -> dict:
        """What a scene's trajectories are planned with besides the scene: objects planned by a
        run with another one are not taken (partial_output)."""
        return {
            "robot": self.robot_spec.name,
            "setup": self.setup.to_dict() if self.setup is not None else None,
            grasp_files.FIELD: self.grasp_file,
            # The sampler's file as it was then
            "grasps_file": _file_stamp(self.grasp_path),
            "start_variance": self.start_variance,
            "max_trajectories": self.max_trajectories,
            # Not mixed with what a stopped run planned of the file's first grasps (until 2026-12-11)
            **({"picked": "random"} if self.max_trajectories else {}),
            "objects": sorted(self.objects) if self.objects is not None else None,
            "batch": self.controller_batch_size,
            **self._meshes_key(),
            # The ESDF's voxel size only where the ESDF plans - so a stopped run from before the
            # setting goes on as well
            "motion_gen": {
                name: value for name, value in (self.motion_gen_settings or {}).items()
                if name != "esdf_voxel_size" or self.motion_gen_settings.get("collision_checker_type") == esdf.CHECKER
            } if self.motion_gen_settings is not None else None,
            "plan": self.plan_settings,
        }

    def _resume_planning(self, path: str, rng: Optional[np.random.Generator]) -> dict:
        """The objects a run like this one planned before it stopped while planning the scene
        (partial_output) - for controller.plan's `done` - and the start variance's random numbers
        as they were after the last of them."""
        done = {}
        for obj in partial_output.resume(path, self._planning_key()):
            lines = partial_output.read(path, obj)
            record = next(lines)
            trajectories = [[self.controller.dict_to_articulation_action(a) for a in t] for t in lines]
            done[obj] = (trajectories, np.array(record["found"], dtype=int), record["tried"])
            state = record["rng"]
        if done:
            if rng is not None:
                rng.bit_generator.state = state
            print(f"Planning goes on: objects {sorted(done)} planned before ({partial_output.directory(path)})")
        return done

    def _save_planned(self, path: str, rng: Optional[np.random.Generator], obj: int,
                      cmd: list, found: np.ndarray, tried: int) -> None:
        """controller.plan planned object `obj`: saved on its own (partial_output) - first what
        _resume_planning needs beside the trajectories, then one line per trajectory."""
        record = {
            "tried": tried,
            "found": found.tolist(),
            "rng": rng.bit_generator.state if rng is not None else None,
        }
        partial_output.write(
            path, obj, itertools.chain([record], ([a.get_dict() for a in t] for t in cmd))
        )

    def _emit_scene(self) -> None:
        """For the page: the scene about to be planned or loaded, its objects and grasp poses."""
        scene = self.envs[0].scene
        self._status_poses = [
            int(n) if has else 0 for n, has in zip(scene.get_num_grasps(), scene.has_grasps())
        ]
        run_status.emit(
            "scene",
            index=self.scene_path_idx,
            total=len(self.scene_paths),
            path=self.scene_paths[self.scene_path_idx],
            grasps=self.grasp_file,
            objects=[{"name": name, "poses": n} for name, n in zip(scene.names, self._status_poses)],
        )

    def _emit_planning(self, obj: int, poses: int, tried: int, found: int, done: bool) -> None:
        """For the page: controller.plan's progress with an object (an object without grasp poses
        is planned with a placeholder pose - none for the page)."""
        poses = self._status_poses[obj]
        run_status.emit("planning", object=obj, poses=poses, tried=min(tried, poses), found=found, done=done)

    def _emit_tests(self) -> None:
        """For the page: how many of the current object's trajectories were tested, and how far
        they got (grasp_results.stage_of on the observer's slip)."""
        self._emit_tested(self.obj_id, self.robot_observer.get_slip(), self._tested)

    def _emit_tested(self, obj: int, slip: dict, tested) -> None:
        """For the page: object `obj`'s grasps `tested` and their slip."""
        stages = [grasp_results.stage_of(slip[g]) if g in slip else 0 for g in tested]
        run_status.emit(
            "tests",
            object=obj,
            trajectories=len(self.cmd_plan[obj]),
            tested=len(tested),
            stages={name: sum(1 for s in stages if s > i) for i, name in enumerate(self.test_set.names)},
        )

    def _emit_envs(self, state: list, force: bool = False) -> None:
        """For the page: each environment's state and grasp, when they changed - at most every
        ENV_STATUS_STEPS physics steps."""
        if not run_status.ENABLED:
            return
        envs = [
            {
                "env": env.get_env_state().value,
                "robot": env.get_robot_state().value,
                # While testing: the test's name in the set
                "test": self.tests[env.test_index]["name"]
                if env.get_robot_state() == Environment.RobotState.TESTING and env.test_index is not None
                else None,
                "grasp": int(state[i]) if i < len(state) else None,
            }
            for i, env in enumerate(self.envs)
        ]
        step = self.get_step_index
        if envs == self._status_envs or (not force and step - self._status_envs_step < ENV_STATUS_STEPS):
            return
        self._status_envs = envs
        self._status_envs_step = step
        run_status.emit("envs", object=self.obj_id, envs=envs)

    def _output_path(self, filename: str) -> str:
        """A per-scene output file: next to the scene.yaml under the robot's name - or, with a
        setup, in setups/<name>/ there."""
        scene_dir = self.scene_roots[self.scene_path_idx]
        if self.setup is None:
            return os.path.join(scene_dir, self.robot_spec.output_filename(filename))
        directory = setups.output_dir(scene_dir, self.setup)
        if not self.trial:
            os.makedirs(directory, exist_ok=True)
        return os.path.join(directory, filename)

    def _start_rng(self) -> Optional[np.random.Generator]:
        """The start variance's random numbers for the current scene: from the seed and the scene's
        directory name, so a scene gets the same starts in every run with the same seed."""
        if self.start_variance is None:
            return None
        scene = os.path.basename(self.scene_roots[self.scene_path_idx])
        return np.random.default_rng([self.start_variance["seed"], zlib.crc32(scene.encode())])

    def _result_name(self, filename: str) -> str:
        """Trajectories and dataset of a run with max_trajectories go apart from a full run's."""
        return limited_filename(filename, self.max_trajectories)

    def _save_setup_record(self) -> None:
        """With a setup: which one its output was made for, and where robot and table were -
        what the demo recorder checks before it uses the trajectories."""
        record = {
            "setup": self.setup.to_dict(),
            # In the scene.yaml's frame: the robot's base on the table top, turned by robot_yaw
            "robot_base": [round(float(v), 6) for v in self.setup_base],
            "table_top": {
                "min": [round(self.table_top.x_min, 6), round(self.table_top.y_min, 6)],
                "max": [round(self.table_top.x_max, 6), round(self.table_top.y_max, 6)],
                "z": round(self.table_top.z, 6),
            },
            "tcp_offset": list(self.robot_spec.tcp_offset),
            # graspsim.py: start_variance - each trajectory's first waypoint is its start
            "start_variance": self.start_variance,
            # The sampler's file the last run's grasp poses came from (grasp_files) - each output
            # file says its own
            grasp_files.FIELD: self.grasp_file,
            # graspsim.py --mesh_detail: the objects the last run loaded from their simplified copy
            "simplified_meshes": self.simplified_meshes,
        }
        with open(self._output_path(setups.OUTPUT_SETUP_FILENAME), "w") as f:
            json.dump(record, f, indent=2)

    def _results_key(self) -> dict:
        """What a scene's results are tested with besides the scene: objects tested by a run with
        another one are tested again (partial_output)."""
        return {
            "robot": self.robot_spec.name,
            "setup": self.setup.to_dict() if self.setup is not None else None,
            grasp_files.FIELD: self.grasp_file,
            "start_variance": self.start_variance,
            "max_trajectories": self.max_trajectories,
            "objects": sorted(self.objects) if self.objects is not None else None,
            "tests": self.test_set.to_dict(),
            # Objects tested before the slip was measured so are tested again
            "slip_from": grasp_results.SLIP_FROM,
            "trajectories": self._plan_digest(),
            **self._meshes_key(),
        }

    def _meshes_key(self) -> dict:
        """For the partial output's keys: which objects were loaded from their simplified copy -
        a stopped run's objects are not taken by a run with other meshes. Nothing with full meshes,
        so stopped runs from before the option still count."""
        return {"simplified_meshes": self.simplified_meshes} if self.simplified_meshes else {}

    def _plan_digest(self) -> str:
        """Which trajectories are tested: the grasps they are of and where each ends - a scene
        planned anew gets other ones."""
        crc = zlib.crc32(json.dumps([idx.tolist() for idx in self.succ_idx]).encode())
        for plans in self.cmd_plan:
            for trajectory in plans:
                end = np.nan_to_num(np.asarray(trajectory[-1].joint_positions, dtype=float))
                crc = zlib.crc32(end.tobytes(), crc)
        return f"{crc:08x}"

    def _dataset_path(self) -> str:
        return self._output_path(self._result_name(test_sets.dataset_file(self.test_set.name)))

    def _resume_tests(self) -> None:
        """The objects a run like this one tested before it stopped in the scene (partial_output):
        their results taken as they are, the objects not tested again."""
        path = self._dataset_path()
        for obj in partial_output.resume(path, self._results_key()):
            if obj >= len(self.cmd_plan):
                continue
            (record,) = partial_output.read(path, obj)
            self.grasp[obj] = {int(g): pose for g, pose in record["grasp"].items()}
            self.slip[obj] = {int(g): slip for g, slip in record["slip"].items()}
            self._resumed.add(obj)
            self._emit_tested(obj, self.slip[obj], range(len(self.cmd_plan[obj])))
        if self._resumed:
            print(f"Tests go on: objects {sorted(self._resumed)} tested before ({partial_output.directory(path)})")

    def _finish_object(self, obj: int, save: bool = True) -> None:
        """Object `obj` tested: its results kept for the dataset - and, for a run that stops before
        the scene is done, saved on their own (partial_output). An object a run before tested
        keeps its results."""
        if obj not in self._resumed:
            self.slip[obj] = self.robot_observer.get_slip()
            self.grasp[obj] = self.grasp_single
            if save and not self.trial:
                partial_output.write(self._dataset_path(), obj, [{"grasp": self.grasp[obj], "slip": self.slip[obj]}])
        self.grasp_single = {}

    def _initialize_scheduler_from_plan(self) -> None:
        """Configure the environment scheduler based on the current trajectory plan - the objects
        tested before (_resume_tests) as if they had none."""
        n_grasps = [0 if o in self._resumed else len(g) for o, g in enumerate(self.cmd_plan)]
        self.n_obj = len(n_grasps)

        self.environment_scheduler.set_num_grasps(n_grasps)
        self.prev_state = self.environment_scheduler.reset()

        print(f"Number of Grasps: {n_grasps}")
        print(self.succ_idx[0])

        # Mark unused environments as IDLE
        for i in range(n_grasps[0], self.n_env):
            self.envs[i].set_env_state(Environment.State.IDLE)

    # ------------------------------------------------------------------
    # Object transitions
    # ------------------------------------------------------------------

    def _on_object_transition(self) -> None:
        """Handle bookkeeping when moving from one object to the next."""
        self._finish_object(self.prev_obj_id)
        self.robot_observer.reset()
        self._tested = set()

    def _prepare_next_object(self, state: list) -> None:
        """Reset and reposition environments for the next object.

        Args:
            state: Current grasp-index assignments from the scheduler.
        """
        print(f"Next Robot position: {self.robot_positions[self.obj_id]}")
        print(f"obj {self.prev_obj_id} finished")

        print(state)

        # Reset environments used in the previous object
        for i in range(min(len(self.prev_state), self.n_env)):
            self.reset_environment(i)

        # Configure robot positions for the new object
        for i in range(min(len(state), self.n_env)):
            env = self.envs[i]
            new_position = self.robot_positions[self.obj_id] + self.work_positions[i]

            env.robot.set_default_state(new_position)
            env.articulation.set_default_state(new_position)
            env.robot.post_reset()
            env.articulation.post_reset()
            env.set_robot_state(Environment.RobotState.IDLE)

        # Mark unused environments as IDLE
        for i in range(len(state), self.n_env):
            self.envs[i].set_env_state(Environment.State.IDLE)

        self._emit_tests()

    # ------------------------------------------------------------------
    # Active simulation loop (not finished)
    # ------------------------------------------------------------------

    def _run_active_simulation(self, state: list, next_obj: bool) -> None:
        """Run one frame of the active simulation: apply actions and clean up.

        Args:
            state: Current grasp-index assignments from the scheduler.
            next_obj: Whether we just transitioned to a new object.
        """
        if next_obj:
            self._prepare_next_object(state)

        self._apply_actions(state)
        self._cleanup_environments(state)
        self._emit_envs(state)

        # Track state for next iteration
        self.prev_obj_id = self.obj_id
        self.prev_state = state

    # ------------------------------------------------------------------
    # Phase-based action execution
    # ------------------------------------------------------------------

    def _apply_actions(self, state: list) -> None:
        """Apply the appropriate action phase to each active environment.

        Phases:
            0 - Move to target grasp position
            1 - Close gripper
            2 - The test set's tests, one after the other (lift first)
        """
        for i in range(min(len(state), self.n_env)):
            env = self.envs[i]

            if self._should_skip_env(env):
                continue

            self._execute_phase_0_move_to_target(i, state)
            self._execute_phase_1_close_gripper(i)
            self._execute_tests(i)

    def _should_skip_env(self, env: Environment) -> bool:
        """Check whether an environment should be skipped this frame."""
        return (
            env.get_env_state() == Environment.State.TERMINATED
            or env.get_robot_state() == Environment.RobotState.COLLISION
        )

    def _execute_phase_0_move_to_target(self, i: int, state: list) -> None:
        """Phase 0: Move robot to the pre-grasp position and shift scene into place.

        Args:
            i: Environment index.
            state: Current grasp-index assignments.
        """
        if self._settle_time[i] >= MAX_SETTLE_TIME:
            return

        env = self.envs[i]
        plan = self.cmd_plan[self.obj_id]

        env.set_robot_state(Environment.RobotState.MOVING_TO_TARGET)
        env.set_env_state(Environment.State.RUNNING)
        env.set_grasp_pose_idx(state[i])

        if self.cmd_idx_list[i] == 0 and self.start_variance is not None:
            self._move_to_start(env, plan[state[i]][0])

        if self.cmd_idx_list[i] < len(plan[state[i]]):
            # Apply trajectory action
            env.articulation.apply_action(self._played_action(plan[state[i]], self.cmd_idx_list[i]))
        else:
            # Settling phase
            self._settle_time[i] += T_INCREMENT_SETTLE
            if self._settle_time[i] >= MAX_SETTLE_TIME:
                self._on_settle_complete(i)

        self.cmd_idx_list[i] += 1

    @staticmethod
    def _played_action(trajectory: List[ArticulationAction], index: int) -> ArticulationAction:
        """Waypoint `index` of a trajectory as it is played, one waypoint per physics step: with
        the velocity its positions move at then (their central difference; NaN for the joints the
        trajectory leaves out). cuRobo's waypoints are interpolation_dt (0.01 s) apart and its
        velocities are for that: played at PHYSICS_DT the positions move at 0.6 times them, and
        the drives' damping, which pulls towards the velocity target, put the arm up to 8° ahead
        of its positions - at the end it swung back past the grasp pose by up to 16 mm. Measured
        on the UR5e and the Franka alike; an armature did not change it."""
        action = trajectory[index]
        first, last = max(index - 1, 0), min(index + 1, len(trajectory) - 1)
        velocities = None
        if last > first:
            after = np.asarray(trajectory[last].joint_positions, dtype=float)
            before = np.asarray(trajectory[first].joint_positions, dtype=float)
            velocities = (after - before) / ((last - first) * PHYSICS_DT)
        return ArticulationAction(joint_positions=action.joint_positions, joint_velocities=velocities,
                                  joint_indices=action.joint_indices)

    @staticmethod
    def _move_to_start(env: Environment, first: ArticulationAction) -> None:
        """With a start variance: the arm put at its trajectory's start (its first waypoint), at
        rest - the joints the trajectory leaves out (NaN, the fingers) as they are."""
        positions = env.articulation.get_joint_positions()
        start = np.asarray(first.joint_positions, dtype=float)
        planned = ~np.isnan(start)
        positions[planned] = start[planned]
        env.articulation.set_joint_positions(positions)
        env.articulation.set_joint_velocities(np.zeros_like(positions))

    def _on_settle_complete(self, i: int) -> None:
        """Handle the moment when settling is complete: shift scene and record grasp pose.

        Args:
            i: Environment index.
        """
        env = self.envs[i]

        if env.is_scene_permeable():
            return

        env.shift_scene(offset=SCENE_SHIFT_FORWARD)
        env.scene._scene_permeability = True

        # Compute and log grasp pose (the TCP's) via forward kinematics
        base_rotation = self.robot_spec.base_rotation
        t_fk, r_fk = self.controller.tcp(env.articulation.get_joint_positions())

        position_world = np.dot(base_rotation, t_fk) + self.robot_positions[self.obj_id]
        rotation_world = np.dot(base_rotation, r_fk)

        self._log_grasp_pose(i, position_world, rotation_world)
        self._record_grasp_pose(i, env, position_world, rotation_world)
        self._spawn_debug_sphere(i, position_world, rotation_world)

    def _log_grasp_pose(
        self, i: int, position: np.ndarray, rotation: np.ndarray
    ) -> None:
        """Log the computed grasp pose for debugging."""
        print(f"{i}.")
        print(position)
        print(matrix_to_euler_angles(rotation, degrees=True, extrinsic=False))

        grasps = self.envs[0].scene.get_grasps()[self.obj_id]
        print(grasps.position[self.succ_idx[self.obj_id][i]].cpu())
        print(
            matrix_to_euler_angles(
                grasps.rotation[self.succ_idx[self.obj_id][i]].cpu(),
                degrees=True,
                extrinsic=False,
            )
        )

    def _record_grasp_pose(
        self, i: int, env: Environment, position: np.ndarray, rotation: np.ndarray
    ) -> None:
        """Store the grasp pose as a 4x4 homogeneous transform."""
        transform = np.eye(4)
        transform[:3, :3] = rotation
        transform[:3, 3] = position

        grasp_pose_idx = env.get_grasp_pose_idx()
        self.grasp_single[grasp_pose_idx] = transform.tolist()
        self.grasp_single = dict(sorted(self.grasp_single.items()))

    def _spawn_debug_sphere(
        self, i: int, position: np.ndarray, rotation: np.ndarray
    ) -> None:
        """Spawn a visual sphere at the computed grasp location for debugging."""
        self.sp = sphere.VisualSphere(
            prim_path=f"/curobo/robot_sphere_{i}",
            position=position,
            orientation=rot_matrix_to_quat(rotation),
            radius=DEBUG_SPHERE_RADIUS,
            color=DEBUG_SPHERE_COLOR,
            scale=DEBUG_SPHERE_SCALE,
        )

    def _execute_phase_1_close_gripper(self, i: int) -> None:
        """Phase 1: Close the gripper and start the squeeze timer.

        Args:
            i: Environment index.
        """
        if not (
            self._settle_time[i] >= MAX_SETTLE_TIME
            and self._t_close[i] < MAX_CLOSE_TIME
        ):
            return

        env = self.envs[i]
        env.set_robot_state(Environment.RobotState.CLOSE)

        env.articulation.apply_action(self._gripper_close_action(env))

        self._t_close[i] += T_INCREMENT_CLOSE

    def _gripper_close_action(self, env: Environment) -> ArticulationAction:
        """Action that drives the fingers to their closed positions.

        Franka: uses its ParallelGripper (``robot.gripper.forward``).
        Other robots (no gripper object): closed positions from the robot spec.
        """
        num_dof = env.articulation.num_dof
        finger_indices = finger_dof_indices(env.articulation, self.robot_spec)

        velocities = np.zeros(num_dof)
        velocities[finger_indices] = self.robot_spec.finger_close_velocity

        if self.robot_spec.is_franka:
            action = env.robot.gripper.forward(action="close")
            action.joint_velocities = velocities
            return action

        positions = [None] * num_dof
        for idx, closed in zip(finger_indices, self.robot_spec.finger_closed_positions):
            positions[idx] = closed
        return ArticulationAction(joint_positions=positions, joint_velocities=velocities)

    def _execute_tests(self, i: int) -> None:
        """Phase 2: after closing, the test set's tests one after the other (grasp_tests.py) -
        a test starting in the step the one before ended. A test failing - no motion found, or
        the grasp lost (observer.py) - ends the grasp's tests; its stage is the tests it passed.

        Args:
            i: Environment index.
        """
        if self._t_close[i] < MAX_CLOSE_TIME:
            return
        env = self.envs[i]
        while self._test_index[i] < len(self.tests):
            k = self._test_index[i]
            run = self._test_run[i]
            if run is None:
                run = self._start_test(i, env, k)
                if run is None:
                    self._fail_test(i, env, k, "no motion found (Lula/IK)")
                    return
                if k == 1:
                    # The tests after the lift without the table and the other objects
                    self._clear_workspace(i, env)
                self._test_run[i] = run
            env.set_robot_state(Environment.RobotState.TESTING)
            env.test_index = k

            result = run.step()
            if result == grasp_tests.RUNNING:
                return
            if result == grasp_tests.FAILED:
                self._fail_test(i, env, k, run.reason)
                return
            # Done: on to the next test in the same step
            self._test_end_positions[i] = run.end_positions
            self._test_run[i] = None
            self._test_index[i] = k + 1
        env.set_robot_state(Environment.RobotState.FINISHED)

    def _start_test(self, i: int, env: Environment, k: int) -> Optional[grasp_tests.TestRun]:
        """Test `k`'s run, from the joint targets the test before ended with (the lift: where the
        arm is after closing)."""
        start_positions = self._test_end_positions[i]
        if start_positions is None:
            start_positions = env.articulation.get_joint_positions()
        return grasp_tests.start(
            self.tests[k], self.robot_spec.name, env, self.controller, start_positions,
            lambda action: self._apply_with_finger_squeeze(env, action),
        )

    def _fail_test(self, i: int, env: Environment, k: int, reason: str) -> None:
        """The grasp failed test `k`: only the tests before it count, and its tests end."""
        self.robot_observer.discard_test(i, k)
        self._test_run[i] = None
        self._test_index[i] = len(self.tests)
        env.set_robot_state(Environment.RobotState.FINISHED)
        print(f"Env {i}: test {self.tests[k]['name']} failed: {reason}")

    def _clear_workspace(self, i: int, env: Environment) -> None:
        """After the lift: the collision table and the objects other than the grasped one out of
        the way of the tests to come."""
        if i == 0:
            self._shift_collision_table_back()

        obj_indices_to_shift = [idx for idx in range(self.n_obj) if idx != self.obj_id]
        env.shift_scene(offset=SCENE_SHIFT_BACK, obj_idx=obj_indices_to_shift)

    def _shift_collision_table_back(self) -> None:
        """Move the collision table out of the workspace."""
        pos = self.collision_table.get_world_pose()[0]
        new_pos = pos + SCENE_SHIFT_BACK
        self.collision_table.set_world_pose(new_pos)
        self.collision_table.set_default_state(new_pos)

    def _apply_with_finger_squeeze(
        self, env: Environment, action: ArticulationAction
    ) -> None:
        """Apply an articulation action while maintaining finger squeeze velocities.

        Args:
            env: Target environment.
            action: The articulation action to apply.
        """
        env.articulation.apply_action(action)

        # Separate action so that trajectories covering only the arm joints
        # (e.g. Lula actions with joint_indices) don't get their wrist overwritten.
        finger_indices = finger_dof_indices(env.articulation, self.robot_spec)
        env.articulation.apply_action(
            ArticulationAction(
                joint_velocities=np.full(
                    len(finger_indices), self.robot_spec.finger_squeeze_velocity
                ),
                joint_indices=np.array(finger_indices),
            )
        )

    # ------------------------------------------------------------------
    # Environment cleanup
    # ------------------------------------------------------------------

    def _cleanup_environments(self, state: list) -> None:
        """Reset or terminate environments that have finished their current grasp.

        Args:
            state: Current grasp-index assignments from the scheduler.
        """
        finished_states = {
            Environment.RobotState.FINISHED,
            Environment.RobotState.COLLISION,
        }

        for i in range(min(len(state), self.n_env)):
            env = self.envs[i]
            robot_state = env.get_robot_state()
            env_state = env.get_env_state()

            if robot_state not in finished_states:
                continue
            if env_state == Environment.State.TERMINATED:
                continue

            pose_idx = env.get_grasp_pose_idx()
            last_grasp_reached = self.environment_scheduler.last_grasp_reached()
            self._tested.add(pose_idx)
            self._emit_tests()

            if last_grasp_reached and pose_idx in state:
                self._terminate_and_log(i, env)
            else:
                self._reset_and_log(i, env)

    def _terminate_and_log(self, i: int, env: Environment) -> None:
        """Terminate an environment and log the action."""
        self.terminate_environment(i)
        env.set_env_state(Environment.State.TERMINATED)
        print(f"Terminate Env: {i}")

    def _reset_and_log(self, i: int, env: Environment) -> None:
        """Reset an environment and log the action."""
        self.reset_environment(i)
        env.set_env_state(Environment.State.FINISHED)
        env.set_robot_state(Environment.RobotState.FINISHED)

        print(f"Reset Env: {i}")
        print(f"  last_grasp_reached: {self.environment_scheduler.last_grasp_reached()}")
        print(f"  last_grasp_index:   {self.environment_scheduler.get_last_grasp_index()}")

    # ------------------------------------------------------------------
    # Scene completion
    # ------------------------------------------------------------------

    def _on_scene_finished(self) -> None:
        """Handle completion of the current scene: save data and advance."""
        print(f"Scene {self.scene_path_idx} Finished!")
        self._emit_envs(self.prev_state or [], force=True)

        # Saved on its own the moment before the dataset would be in vain
        self._finish_object(self.obj_id, save=False)
        self.robot_observer.reset()

        self.save_dataset()
        self.scene_path_idx += 1

        if self.scene_path_idx < len(self.scene_paths):
            self._advance_to_next_scene()
        else:
            self._mark_all_finished()

    def _on_scene_planned(self) -> None:
        """--plan_only: the scene's trajectories are saved - on to the next scene, nothing executed."""
        print(f"Scene {self.scene_path_idx} planned.")
        self.scene_path_idx += 1

        if self.scene_path_idx < len(self.scene_paths):
            self._advance_to_next_scene()
        else:
            self._mark_all_finished()

    def _advance_to_next_scene(self) -> None:
        """Tear down the current scene and set up the next one."""
        self.clean_world()
        self.setup_world()
        self.config_robot()

        # Recalculate robot positions for the new scene
        self.robot_positions = self.calculate_robot_positions(
            self.envs[0].scene, self.robot_spec.init_position, self.table_height
        )
        self.set_roboter_position(self.robot_positions[0])
        self._log_robot_positions()

        # One per object, as the controller reads them (like robot_positions) - not one per
        # environment: with fewer environments than objects, planning ran out of them.
        self.robot_orientations = [self.envs[0].robot.get_local_pose()[1]] * len(self.robot_positions)

        # Recreate controller and observer for the new scene
        self.controller = RobotController(
            name="collision_free_trajectory_generator",
            articulation=self.envs[0].articulation,
            robot_positions=self.robot_positions,
            robot_orientations=self.robot_orientations,
            offset_position=np.array(self.base_work_position),
            batch=self.controller_batch_size,
            warmup=self.warmup,
            robot_spec=self.robot_spec,
            motion_gen=self.motion_gen_settings,
            plan=self.plan_settings,
        )

        self.robot_observer = RobotObserver(
            envs=self.envs,
            work_positions=self.work_positions,
            robot_positions=self.robot_positions,
            controller=self.controller,
            leftfinger=self.joint_forces[self.robot_spec.finger_links[0]],
            rightfinger=self.joint_forces[self.robot_spec.finger_links[1]],
            hand_link=self.robot_spec.hand_link,
            num_tests=len(self.tests),
        )

        self.obj_id = 0
        self.environment_scheduler = EnvironmentScheduler(
            envs=self.envs, start_id=self.obj_id
        )

        self._next_scene = True
        self.load_trajectories = not self.replan

        print(f"Scene: {len(self.scene_paths)}/{self.scene_path_idx + 1}")

    def _mark_all_finished(self) -> None:
        """Mark the entire simulation as finished."""
        print("All Scenes Finished!")
        self._next_scene = False
        self._finished = True
        
    def next_scene(self) -> bool:
        """
        """
        return self._next_scene
    
    def finished(self) -> bool:
        """
        """
        return self._finished

    def save_dataset(self) -> None:
        """The scene's results: per object and tested trajectory the grasp pose and the slip in
        each test (grasp_results.py), with the test set they were made with - in the set's own
        file, and for any but the standard set the set beside it (test_sets.done). Then the
        objects' results saved on their own (partial_output) go. A trial run writes nothing."""
        if self.trial:
            print("Trial run: the results are not saved")
            return
        # The grasps file first: grasp_files.made_from_file reads only the start
        slip = {grasp_files.FIELD: self.grasp_file,
                "grasp": self.grasp,
                "slip": self.slip,
                # The tests' slip since the lift began (older datasets: since closing began)
                "slip_from": grasp_results.SLIP_FROM,
                "tests": self.test_set.to_dict()}

        path = self._dataset_path()
        # Whole or not at all: a run stopped while writing leaves the file as it was
        with open(path + '.tmp', 'w') as f:
            json.dump(slip, f)
        os.replace(path + '.tmp', path)
        if not self.test_set.is_standard:
            test_sets.write(self.test_set, test_sets.made_with_file(path))
        partial_output.remove(path)
