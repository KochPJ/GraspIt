"""Robot specifications and stage setup for the supported robots (Franka, UR5e).

A :class:`RobotSpec` bundles everything that differs between robots: USD assets,
link/joint names, gripper behaviour, kinematics configs and initial pose. The
viewer, controller and observer only talk to the robot through this spec.

Every field can be overridden from the robot TOML config by using the field name
as key (e.g. ``init_position = [0.0, -0.44, 0.0]``).
"""

from __future__ import annotations

import os
from dataclasses import dataclass, fields, replace
from typing import Any, Dict, List, Optional, Tuple, Union

import numpy as np

import omni.kit.commands
from pxr import PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics

from omni.isaac.core.prims import XFormPrim
from omni.isaac.core.articulations import Articulation
from omni.isaac.core.robots import Robot
from omni.isaac.core.utils.nucleus import get_assets_root_path
from omni.isaac.core.utils.prims import get_prim_at_path
from omni.isaac.core.utils.rotations import euler_angles_to_quat, quat_to_rot_matrix
from omni.isaac.core.utils.stage import add_reference_to_stage, get_current_stage

from constants import HULL_VERTEX_LIMIT, MAX_CONVEX_HULLS, VOXEL_RESOLUTION, JOINT_ARMATURE
import fingers

# graspsim's directory: asset paths in a robot TOML that are not absolute are relative to it.
GRASPSIM_DIR = os.path.dirname(os.path.abspath(__file__))
# The Robotiq Hand-E, the Isaac Sim 6.0 asset (Isaac/Robots/Robotiq/Hand-E/, without its .thumbs/)
# in graspsim's own assets/: it comes with the code, no Nucleus server needed.
HAND_E_USD = os.path.join(GRASPSIM_DIR, "assets", "robotiq_hand_e", "Robotiq_Hand_E_base.usd")


# =============================================================================
# Specification
# =============================================================================


@dataclass(frozen=True)
class RobotSpec:
    name: str
    # Prim name of the robot below each environment, e.g. "/franka"
    subpath: str

    # --- Kinematics ---
    num_arm_joints: int
    # Frame used by cuRobo (ee_link) and Lula (FK / task-space trajectories)
    ee_frame: str
    robot_cfg_path: str
    robot_description_path: str
    urdf_path: str

    # --- Initial pose (relative to the mean grasp position of an object) ---
    init_position: Tuple[float, float, float]
    # Euler angles in degrees (XYZ)
    init_orientation: Tuple[float, float, float]
    # If True, the robot base stays at table height + init_position[2] instead of
    # following the height of the mean grasp position (robot mounted on the table).
    base_on_table: bool = False
    # Optional joint positions for all DOFs applied on reset (None: USD default)
    default_joint_positions: Optional[Tuple[float, ...]] = None

    # --- Tool centre point ---
    # cuRobo's ee_link, if not ee_frame: a link that is the same in every URDF of the robot.
    curobo_ee_frame: Optional[str] = None
    # The TCP in the ee frame (and in curobo_ee_frame, which must coincide with it): the point a
    # grasp pose is for - the Franka hand's right_gripper, between the fingertips. cuRobo plans
    # the ee frame to the grasp pose moved back by it; the recorded grasp pose and the slip are
    # the TCP's.
    tcp_offset: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    # The TCP turned about the ee frame's z by this much [deg]: a gripper mounted turned about its
    # approach axis (setups.Setup.finger_axis), so that the TCP's y stays the closing direction.
    # cuRobo plans the ee frame to the grasp pose turned back by it (controller.py), its spheres
    # on curobo_ee_frame turned with the gripper.
    tcp_yaw: float = 0.0
    # A link the TCP is fixed to, below the environment prim: the slip is the object's pose
    # against it (observer.py), as the stage has both.
    hand_link: str = ""
    # The fingers that much longer [mm] (fingers.py, setups.Setup.finger_extension): stretched in
    # the stage (stretch_finger_prims), their cuRobo spheres too (controller.py), the TCP with them
    # (with_fingers).
    finger_extension: int = 0
    # The cameras on the hand (camera_mount.CameraMount, setups.Setup.cameras): cuRobo plans around
    # them and what holds them (controller.py). Empty: nothing there.
    cameras: Tuple[Any, ...] = ()
    # The last this much of each trajectory straight in along the grasp's approach axis [m]
    # (setups.Setup.approach, controller.py); 0: cuRobo straight to the grasp pose.
    approach: float = 0.0
    # How: "two_plans" (pre-grasp, then in) or "one_plan" (setups.Setup.approach_mode)
    approach_mode: str = "two_plans"
    # two_plans: the way in retimed to this mean TCP speed [m/s]; 0: cuRobo's timing
    approach_speed: float = 0.0

    # --- Gripper ---
    finger_joint_names: Tuple[str, str] = ()
    finger_closed_positions: Tuple[float, float] = (0.0, 0.0)
    finger_close_velocity: float = 0.1
    # Velocity applied to the fingers while lifting/shaking to keep the grasp
    finger_squeeze_velocity: float = -0.1

    # Paths below are relative to the environment prim, e.g. "franka/panda_hand"
    # or "gripper/left_gripper" (gripper next to the robot prim, as in pl/pl.py).

    # --- Contact sensing ---
    contact_links: Tuple[str, ...] = ()
    finger_links: Tuple[str, str] = ()

    # --- Collision geometry ---
    finger_collision_prims: Tuple[str, ...] = ()
    hand_collision_prim: Optional[str] = None
    collision_disabled_prims: Tuple[str, ...] = ()

    # --- Joint limits: (joint prim, lower, upper) ---
    # The arm's, widened beyond the robot's own as in the Lula URDF (urdf_path): Lula then finds
    # the lift and the shaking more often. graspsim's alone - the demo recorder keeps the robot's
    # own limits.
    joint_limit_overrides: Tuple[Tuple[str, Optional[float], Optional[float]], ...] = ()
    # The gripper's: what it takes for its fingers to close at all - the demo recorder's too.
    finger_limit_overrides: Tuple[Tuple[str, Optional[float], Optional[float]], ...] = ()
    stabilized_joint: Optional[str] = None

    # --- Assembly (only for robots built from arm + separate gripper) ---
    robot_usd: Optional[str] = None
    gripper_usd: Optional[str] = None
    # Prim name of the gripper below each environment (sibling of the robot prim)
    gripper_subpath: Optional[str] = None
    base_mount_frame: str = "/tool0"
    gripper_mount_frame: str = "/base_link"
    gripper_offset: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    gripper_orientation: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    # Drive parameters applied to the finger joints of an assembled gripper: stiffness, damping,
    # max_force and type ("force", the default, or "acceleration")
    finger_drive: Optional[Dict[str, Union[float, str]]] = None
    # Additional USDs attached to the robot, see ``_add_attachment``
    attachments: Tuple[dict, ...] = ()

    @property
    def is_franka(self) -> bool:
        return self.name == "franka"

    @property
    def prim_subpaths(self) -> List[str]:
        """All prims below an environment that belong to the robot (arm and gripper)."""
        if self.gripper_subpath is None:
            return [self.subpath]
        return [self.subpath, self.gripper_subpath]

    def output_filename(self, filename: str) -> str:
        """Robot-specific name for per-scene output files (Franka keeps the old names).

        e.g. "dataset.json" -> "dataset_ur5e.json"
        """
        if self.is_franka:
            return filename
        stem, ext = os.path.splitext(filename)
        return f"{stem}_{self.name}{ext}"

    def with_setup(self, setup) -> "RobotSpec":
        """The robot as a setup (setups.Setup) has it: standing upright, turned by its yaw, its
        gripper turned about the approach axis as the setup mounts it (finger_axis). Its position
        and start joints are the viewer's to set (calculate_robot_positions, _reset_robots)."""
        return replace(
            self.with_gripper_yaw(setup.gripper_yaw).with_fingers(setup.finger_extension),
            cameras=setup.cameras,
            approach=setup.approach,
            approach_mode=setup.approach_mode,
            approach_speed=setup.approach_speed,
            init_orientation=(0.0, 0.0, setup.robot_yaw),
            default_joint_positions=None,
        )

    def with_fingers(self, extension: int) -> "RobotSpec":
        """The Hand-E with its fingers `extension` mm longer (fingers.py): the TCP, between the
        finger pads, stretched along with them - it stays where it was on the pads."""
        if not extension:
            return self
        if self.name not in fingers.ROBOTS:
            raise ValueError(f"{self.name}: nur der Hand-E des {', '.join(fingers.ROBOTS)} hat streckbare Finger")
        x, y, z = self.tcp_offset
        return replace(self, finger_extension=extension, tcp_offset=(x, y, fingers.stretch(z, extension)))

    def with_gripper_yaw(self, yaw: float) -> "RobotSpec":
        """The gripper mounted turned by `yaw` [deg] about the flange's z (tool0's, its approach
        axis), the TCP turned with it. gripper_orientation is extrinsic XYZ (euler_angles_to_quat):
        its z angle turns about the flange's z after the others."""
        if not yaw:
            return self
        if self.gripper_subpath is None:
            raise ValueError(f"{self.name}: die Hand sitzt fest, der Greifer lässt sich nicht drehen")
        x, y, z = self.gripper_orientation
        return replace(self, gripper_orientation=(x, y, z + yaw), tcp_yaw=self.tcp_yaw + yaw)

    @property
    def tcp_turn(self) -> np.ndarray:
        """The TCP's rotation in the ee frame: tcp_yaw about z."""
        a = np.radians(self.tcp_yaw)
        return np.array([[np.cos(a), -np.sin(a), 0.0], [np.sin(a), np.cos(a), 0.0], [0.0, 0.0, 1.0]])

    @property
    def base_rotation(self) -> np.ndarray:
        """Rotation matrix of the robot base in the world frame."""
        return quat_to_rot_matrix(
            euler_angles_to_quat(np.array(self.init_orientation), degrees=True)
        )


FRANKA_SPEC = RobotSpec(
    name="franka",
    subpath="/franka",
    num_arm_joints=7,
    ee_frame="right_gripper",
    robot_cfg_path="robot_configs/curobo/franka.yml",
    robot_description_path="robot_configs/lula/robot_descriptor.yaml",
    urdf_path="robot_configs/lula/lula_franka_gen.urdf",
    init_position=(-0.656749090, 1.10561121e-03, 0.54570382),
    init_orientation=(0.0, 90.0, 0.0),
    finger_joint_names=("panda_finger_joint1", "panda_finger_joint2"),
    finger_closed_positions=(0.0, 0.0),
    finger_close_velocity=0.1,
    finger_squeeze_velocity=-0.1,
    contact_links=(
        "franka/panda_leftfinger",
        "franka/panda_rightfinger",
        "franka/panda_hand",
        "franka/panda_link8",
        "franka/panda_link7",
        "franka/panda_link6",
        "franka/panda_link5",
    ),
    finger_links=("franka/panda_leftfinger", "franka/panda_rightfinger"),
    hand_link="franka/panda_hand",
    finger_collision_prims=(
        "franka/panda_leftfinger/geometry/panda_leftfinger",
        "franka/panda_rightfinger/geometry/panda_rightfinger",
    ),
    hand_collision_prim="franka/panda_hand/geometry/panda_hand",
    collision_disabled_prims=tuple(
        f"franka/{link}/geometry/{link}"
        for link in (
            "panda_link0",
            "panda_link1",
            "panda_link2",
            "panda_link3",
            "panda_link4",
            "panda_link5",
            "panda_link7",
        )
    ),
    joint_limit_overrides=(
        ("franka/panda_link0/panda_joint1", -360.0, 360.0),
        ("franka/panda_link1/panda_joint2", -360.0, 360.0),
        ("franka/panda_link2/panda_joint3", -360.0, 360.0),
        ("franka/panda_link3/panda_joint4", -360.0, 360.0),
        ("franka/panda_link4/panda_joint5", -360.0, 360.0),
        ("franka/panda_link5/panda_joint6", None, 270.0),
        ("franka/panda_link6/panda_joint7", -360.0, 360.0),
    ),
    stabilized_joint="franka/panda_link0/panda_joint1",
)


# UR5e + Robotiq Hand-E, assembled as in pl/pl.py - the same robot as the demo recorder's
# (demo_recorder/robots.py): its fingers close along tool0's y, as the Franka's along its hand's y
# in the grasp poses, and the TCP is 0.145 m beyond tool0.
UR5E_SPEC = RobotSpec(
    name="ur5e",
    subpath="/ur5e",
    num_arm_joints=6,
    ee_frame="tool0",
    # graspsim's own: cuRobo's ur5e.yml with the Hand-E's collision spheres (resolved against
    # cuRobo's robot config directory if not a local file)
    robot_cfg_path="robot_configs/curobo/ur5e.yml",
    # Resolved against the omni.isaac.motion_generation extension if not a local file
    robot_description_path="motion_policy_configs/universal_robots/ur5e/rmpflow/ur5e_robot_description.yaml",
    # graspsim's own: the extension's with the elbow at +-2 pi as the other joints (+-pi there)
    urdf_path="robot_configs/lula/ur5e.urdf",
    init_position=(0.0, -0.44343, 0.0),
    init_orientation=(0.0, 0.0, 0.0),
    base_on_table=True,
    default_joint_positions=(-1.6, -1.5, -2.3, -0.7, 1.5, -1.6, 0.0, 0.0),
    # In cuRobo's ur5e.urdf wrist_3_link and tool0 coincide - unless tool0 was moved, as the
    # local cuRobo's is (0.145 m): planned is wrist_3_link, the TCP is tcp_offset.
    curobo_ee_frame="wrist_3_link",
    tcp_offset=(0.0, 0.0, 0.145),
    # tool0 and the Hand-E are fixed to it
    hand_link="ur5e/wrist_3_link",
    # The Hand-E's sliders (measured in Isaac Sim, gap between the fingertips): 0 = 50 mm, open
    # as far as the real Hand-E opens and as the start joints and the collision spheres have it;
    # +0.025 = 100 mm; -0.025 = closed - below 0 only with the lower limit below. Closing is
    # towards -0.025 (pl/pl.py had it the other way round, so "close" opened the fingers).
    finger_joint_names=("Slider_1", "Slider_2"),
    finger_closed_positions=(-0.025, -0.025),
    finger_close_velocity=-0.1,
    finger_squeeze_velocity=-0.1,
    contact_links=("gripper/left_gripper", "gripper/right_gripper"),
    finger_links=("gripper/left_gripper", "gripper/right_gripper"),
    finger_collision_prims=(
        "gripper/left_gripper/D_A03_ASM_DOIGTS_PARALLELES_1ROBOTIQ_HAND_E_DEFEATURE_02",
        "gripper/right_gripper/D_A03_ASM_DOIGTS_PARALLELES_1ROBOTIQ_HAND_E_DEFEATURE_02",
    ),
    collision_disabled_prims=(
        "gripper/base_link",
        "gripper/left_gripper",
        "gripper/right_gripper",
    ),
    # As the Franka's, as far as they go (the Lula URDF's): only the elbow is not there already,
    # at +-180° in the USD.
    joint_limit_overrides=(
        ("ur5e/upper_arm_link/elbow_joint", -360.0, 360.0),
    ),
    # The USD's own range is 0 .. 0.025 (50 .. 100 mm): the fingers could not close at all.
    finger_limit_overrides=(
        ("gripper/Slider_1", -0.025, None),
        ("gripper/Slider_2", -0.025, None),
    ),
    robot_usd="/Isaac/Robots/UniversalRobots/ur5e/ur5e.usd",
    gripper_usd=HAND_E_USD,
    gripper_subpath="/gripper",
    base_mount_frame="/tool0",
    gripper_mount_frame="/base_link",
    gripper_offset=(0.0, 0.0, 0.09165),
    # The fingers then move along tool0's y (measured in Isaac Sim), as the collision spheres of
    # the Hand-E's fingers have them (robot_configs/curobo/ur5e.yml); (90, 0, 90) would turn them
    # across the grasp poses.
    gripper_orientation=(90.0, 0.0, 0.0),
    # As the Franka's fingers are driven (its USD: acceleration, 6000, 1000): both fingers close
    # alike and slowly enough that the first to touch does not knock the 20 g objects away - with
    # pl/pl.py's force drive (10000, 1000, 100 N) they did, or pushed through them: the objects
    # take at most 1 N*s of contact impulse per step (geometry.py: maxContactImpulse, PHYSICS_DT
    # 1/60 s), so max_force stays below 60 N. Measured in Isaac Sim with the Franka's grasps of
    # scene_0: held 10 of 15 (0 to 1 with pl/pl.py's drive).
    finger_drive={"type": "acceleration", "stiffness": 6000.0, "damping": 1000.0, "max_force": 40.0},
)


ROBOT_SPECS: Dict[str, RobotSpec] = {
    FRANKA_SPEC.name: FRANKA_SPEC,
    UR5E_SPEC.name: UR5E_SPEC,
}


def load_robot_spec(config: dict, robot_name: Optional[str] = None) -> RobotSpec:
    """Select a robot spec and apply overrides from the TOML config.

    Args:
        config: Parsed robot TOML config (may be empty).
        robot_name: Robot name from the command line; takes precedence over
            ``config["robot"]``. Defaults to "franka".
    """
    config_robot = str(config.get("robot", FRANKA_SPEC.name)).lower()
    name = (robot_name or config_robot).lower()
    if name not in ROBOT_SPECS:
        raise ValueError(
            f"Unknown robot '{name}'. Available: {', '.join(ROBOT_SPECS)}"
        )
    if name != config_robot:
        # The config belongs to another robot, its paths/values would not fit.
        print(
            f"[WARN] Robot config is for '{config_robot}', using defaults for '{name}'."
        )
        return ROBOT_SPECS[name]

    field_names = {f.name for f in fields(RobotSpec)} - {"name"}
    overrides = {}
    for key, value in config.items():
        if key not in field_names:
            continue
        if isinstance(value, list) and key != "attachments":
            value = tuple(tuple(v) if isinstance(v, list) else v for v in value)
        overrides[key] = value

    return replace(ROBOT_SPECS[name], **overrides)


# =============================================================================
# Stage setup
# =============================================================================


def create_base_robot(spec: RobotSpec, env_path: str, name: str) -> Robot:
    """Create the robot prim of the source environment (before cloning)."""
    prim_path = f"{env_path}{spec.subpath}"
    orientation = euler_angles_to_quat(np.array(spec.init_orientation), degrees=True)

    if spec.is_franka:
        # Imported lazily so that non-Franka setups don't depend on the extension
        from omni.isaac.franka import Franka

        return Franka(prim_path=prim_path, name=name, orientation=orientation)

    _build_assembled_robot(spec, env_path)
    return Robot(prim_path=prim_path, name=name, orientation=orientation)


def create_cloned_robot(spec: RobotSpec, prim_path: str, name: str) -> Robot:
    """Wrap an already cloned robot prim."""
    if spec.is_franka:
        from omni.isaac.franka import Franka

        return Franka(prim_path=prim_path, name=name)

    return Robot(prim_path=prim_path, name=name)


def set_robot_local_position(
    spec: RobotSpec,
    robot: Robot,
    env_path: str,
    position: np.ndarray,
    articulation: Optional[Articulation] = None,
) -> None:
    """Move the robot (and a separately referenced gripper) inside its environment.

    The default state of robot/articulation is updated as well. Isaac Sim stores it
    when the objects are created (robot still at the env origin), so ``post_reset()``
    would otherwise move the robot back there.

    Before the simulation runs, the gripper is an independent prim next to the
    robot, so it has to be shifted by the same offset to keep the fixed joint at
    tool0 consistent.
    """
    old_position = robot.get_local_pose()[0]
    robot.set_local_pose(position)

    world_position, world_orientation = robot.get_world_pose()
    for prim in (robot, articulation):
        if prim is not None:
            prim.set_default_state(position=world_position, orientation=world_orientation)

    if spec.gripper_subpath is None:
        return
    gripper = XFormPrim(f"{env_path}{spec.gripper_subpath}")
    gripper_position, gripper_orientation = gripper.get_local_pose()
    gripper.set_local_pose(
        translation=gripper_position + (np.asarray(position) - old_position),
        orientation=gripper_orientation,
    )


def _resolve_asset(path: str) -> str:
    """Prefix Nucleus-relative asset paths (starting with /Isaac) with the assets root; other
    relative paths (a robot TOML's assets/...) are graspsim's own files."""
    if path.startswith("/Isaac/"):
        return get_assets_root_path() + path
    if "://" not in path and not os.path.isabs(path):
        return os.path.join(GRASPSIM_DIR, path)
    return path


def _build_assembled_robot(spec: RobotSpec, env_path: str) -> None:
    """Reference arm and gripper, attach extras, and assemble them into one articulation.

    Same setup as pl/pl.py: the gripper is a sibling of the robot prim and gets
    connected to tool0 by the RobotAssembler (single articulation).
    """
    from omni.isaac.robot_assembler import RobotAssembler

    if spec.robot_usd is None or spec.gripper_usd is None or spec.gripper_subpath is None:
        raise ValueError(
            f"Robot '{spec.name}' needs 'robot_usd', 'gripper_usd' and 'gripper_subpath'."
        )

    robot_path = f"{env_path}{spec.subpath}"
    gripper_path = f"{env_path}{spec.gripper_subpath}"

    add_reference_to_stage(_resolve_asset(spec.robot_usd), robot_path)
    add_reference_to_stage(_resolve_asset(spec.gripper_usd), gripper_path)
    if spec.finger_extension:
        stretch_finger_prims(gripper_path, spec.finger_extension)

    for attachment in spec.attachments:
        _add_attachment(robot_path, attachment)

    RobotAssembler().assemble_articulations(
        base_robot_path=robot_path,
        attach_robot_path=gripper_path,
        base_robot_mount_frame=spec.base_mount_frame,
        attach_robot_mount_frame=spec.gripper_mount_frame,
        fixed_joint_offset=np.array(spec.gripper_offset, dtype=float),
        fixed_joint_orient=euler_angles_to_quat(
            np.array(spec.gripper_orientation), degrees=True
        ),
        mask_all_collisions=False,
        single_robot=True,
    )

    stage = get_current_stage()
    # The assembler "refreshes" the assets by adding a reference to the prim path
    # itself. These self-references break the composition, so remove them again
    # (same workaround as in pl/pl.py).
    for path in (robot_path, gripper_path):
        omni.kit.commands.execute(
            "RemoveReference",
            stage=stage,
            prim_path=Sdf.Path(path),
            reference=Sdf.Reference(assetPath=path),
        )

    if spec.finger_drive is not None:
        _configure_finger_drives(spec, gripper_path)


# The Hand-E's own frame (its base_link's, as the asset has it): the fingers stick out of the
# housing along +y, from FINGER_BASE_Y on - fingers.FINGER_BASE in tool0's frame, less the
# gripper_offset along tool0's z that puts its base_link there (UR5E_SPEC, gripper_orientation
# turning its y onto tool0's z). Its finger bodies, below the gripper prim.
HAND_E_FINGER_BASE_Y = fingers.FINGER_BASE - UR5E_SPEC.gripper_offset[2]
HAND_E_FINGER_BODIES = ("left_gripper", "right_gripper")
# The ops stretch_finger_prims puts in front of a prim's own
_STRETCH_SUFFIX = "fingerStretch"


def stretch_finger_prims(gripper_path: str, extension: int) -> None:
    """The Hand-E referenced at `gripper_path` with its fingers `extension` mm longer (fingers.py):
    each prim below a finger body - the finger's meshes, instanced from the asset's parts - scaled
    along the body's y about HAND_E_FINGER_BASE_Y, before its own transform. Its colliders scale
    with it (convex decomposition, configure_robot_prims). The part of a finger inside the housing
    moves deeper into it - unseen, and a finger does not collide with the base_link it slides on.
    Before the environment is cloned: the clones copy it."""
    stage = get_current_stage()
    scale = fingers.scale(extension)
    for body in HAND_E_FINGER_BODIES:
        body_prim = stage.GetPrimAtPath(f"{gripper_path}/{body}")
        if not body_prim.IsValid():
            raise ValueError(f"Hand-E ohne {gripper_path}/{body}: die Finger lassen sich nicht strecken")
        for prim in body_prim.GetChildren():
            xformable = UsdGeom.Xformable(prim)
            if not xformable:
                continue
            own = xformable.GetOrderedXformOps()
            to_base = xformable.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble, _STRETCH_SUFFIX)
            to_base.Set((0.0, HAND_E_FINGER_BASE_Y, 0.0))
            stretch = xformable.AddScaleOp(UsdGeom.XformOp.PrecisionDouble, _STRETCH_SUFFIX)
            stretch.Set((1.0, scale, 1.0))
            from_base = xformable.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble, _STRETCH_SUFFIX, isInverseOp=True)
            # The first op is applied last: the prim's own transform, then to the base, stretched,
            # back - in the finger body's frame.
            xformable.SetXformOpOrder([to_base, stretch, from_base, *own], xformable.GetResetXformStack())


def _add_attachment(robot_path: str, attachment: dict) -> None:
    """Reference an additional USD (e.g. camera mount, coupling) below the robot.

    Keys: ``usd``, ``path`` (relative to the robot prim, e.g. "tool0/Coupling"), optional ``scale``,
    ``translation``, ``rotation`` (Euler XYZ in degrees) and ``visual_only``.
    """
    prim_path = f"{robot_path}/{attachment['path']}"
    add_reference_to_stage(usd_path=attachment["usd"], prim_path=prim_path)

    prim = XFormPrim(prim_path, scale=np.array(attachment.get("scale", [1.0, 1.0, 1.0])))
    prim.set_local_pose(
        translation=np.array(attachment.get("translation", [0.0, 0.0, 0.0])),
        orientation=euler_angles_to_quat(
            np.array(attachment.get("rotation", [0.0, 0.0, 0.0])), degrees=True
        ),
    )

    if attachment.get("visual_only", False):
        make_static_visual(prim_path)


def make_static_visual(prim_path: str) -> None:
    """Strip rigid body, collision and articulation APIs from a prim and its children."""
    root = get_prim_at_path(prim_path)
    if not root.IsValid():
        print(f"[WARN] Prim not found: {prim_path}")
        return

    for prim in Usd.PrimRange(root):
        for api in (
            UsdPhysics.RigidBodyAPI,
            UsdPhysics.CollisionAPI,
            UsdPhysics.ArticulationRootAPI,
            PhysxSchema.PhysxRigidBodyAPI,
        ):
            if prim.HasAPI(api):
                prim.RemoveAPI(api)


def _configure_finger_drives(spec: RobotSpec, gripper_path: str) -> None:
    """Add linear drives to the finger joints of an assembled gripper."""
    stage = get_current_stage()
    for joint_name in spec.finger_joint_names:
        joint_prim = stage.GetPrimAtPath(Sdf.Path(f"{gripper_path}/{joint_name}"))
        drive = UsdPhysics.DriveAPI.Apply(joint_prim, "linear")
        drive.CreateTypeAttr().Set(spec.finger_drive.get("type", "force"))
        drive.CreateStiffnessAttr().Set(spec.finger_drive["stiffness"])
        drive.CreateDampingAttr().Set(spec.finger_drive["damping"])
        drive.CreateMaxForceAttr().Set(spec.finger_drive["max_force"])
        PhysxSchema.PhysxJointAPI.Apply(joint_prim)


# =============================================================================
# Collision / joint configuration (applied to every environment)
# =============================================================================


def configure_robot_prims(spec: RobotSpec, env_path: str) -> None:
    """Configure collision geometry and joint limits of the robot in one environment."""
    for rel_path in spec.finger_collision_prims:
        prim = _get_prim(env_path, rel_path)
        if prim is not None:
            _set_convex_decomposition(prim, shrink_wrap=True)

    if spec.hand_collision_prim is not None:
        prim = _get_prim(env_path, spec.hand_collision_prim)
        if prim is not None:
            _set_convex_decomposition(
                prim, shrink_wrap=True, voxel_resolution=VOXEL_RESOLUTION
            )
            # Disable collision on the hand itself (handled by decomposition)
            prim.GetAttribute("physics:collisionEnabled").Set(False)

    for rel_path in spec.collision_disabled_prims:
        prim = _get_prim(env_path, rel_path)
        if prim is None:
            continue
        attr = prim.GetAttribute("physics:collisionEnabled")
        if attr.IsValid():
            attr.Set(False)

    for rel_path, lower, upper in spec.joint_limit_overrides + spec.finger_limit_overrides:
        joint_prim = _get_prim(env_path, rel_path)
        if joint_prim is None:
            continue
        if lower is not None:
            joint_prim.GetAttribute("physics:lowerLimit").Set(lower)
        if upper is not None:
            joint_prim.GetAttribute("physics:upperLimit").Set(upper)

    if spec.stabilized_joint is not None:
        # Apply armature to the first joint for stabilization
        joint_prim = _get_prim(env_path, spec.stabilized_joint)
        if joint_prim is not None:
            PhysxSchema.PhysxJointAPI.Apply(joint_prim)
            joint_prim.GetAttribute("physxJoint:armature").Set(JOINT_ARMATURE)


def _get_prim(env_path: str, rel_path: str) -> Optional[Usd.Prim]:
    prim = get_prim_at_path(f"{env_path}/{rel_path}")
    if not prim.IsValid():
        print(f"[WARN] Prim not found: {env_path}/{rel_path}")
        return None
    return prim


def _set_convex_decomposition(
    prim: Usd.Prim, shrink_wrap: bool, voxel_resolution: Optional[int] = None
) -> None:
    """Use convex decomposition as collision approximation with standard parameters."""
    api = PhysxSchema.PhysxConvexDecompositionCollisionAPI.Apply(prim)
    UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr().Set(
        "convexDecomposition"
    )
    api.CreateHullVertexLimitAttr().Set(HULL_VERTEX_LIMIT)
    api.CreateMaxConvexHullsAttr().Set(MAX_CONVEX_HULLS)
    if voxel_resolution is not None:
        api.CreateVoxelResolutionAttr().Set(voxel_resolution)
    api.CreateShrinkWrapAttr().Set(shrink_wrap)


def resolve_extension_path(path: str, extension: str) -> str:
    """Return *path* if it exists locally, else resolve it relative to an Isaac Sim extension."""
    if path is None or os.path.isfile(path):
        return path
    from omni.isaac.core.utils.extensions import get_extension_path_from_name

    return os.path.join(get_extension_path_from_name(extension), path)


def finger_dof_indices(articulation, spec: RobotSpec) -> List[int]:
    return [articulation.get_dof_index(name) for name in spec.finger_joint_names]
