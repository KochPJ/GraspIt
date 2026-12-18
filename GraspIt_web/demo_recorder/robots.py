"""The robots a demonstration can be recorded with, built in Isaac Sim: Franka Panda, and UR5e with
a Robotiq Hand-E. What they are - start pose, base inset, collision prims - is robot_specs.py.

Both are built below a parent Xform that carries the base pose - mounted on the table, fixed for
every episode (their articulations have a fixed base). At their home joints both work along their
base's +x axis, so the parent's yaw turns their working direction (placement.py).

The UR5e is graspsim's (graspsim/robot.py: UR5E_SPEC), without extra parts: arm, Hand-E, how it is
mounted, its finger drive and finger limits are taken from there, assembled the way graspsim does
it - both grip with the same gripper. The arms keep their own joint limits, those of their USDs:
graspsim's wider ones (joint_limit_overrides) are not taken. Both robots collide as in graspsim (configure_collisions):
what touches the objects is the fingers. Their cuRobo collision spheres are graspsim's configs as
well (api/demo_options.py: sphere_configs).
"""

from __future__ import annotations

from typing import Optional

import numpy as np

import omni.kit.commands
from pxr import PhysxSchema, Sdf, UsdPhysics

from omni.isaac.core.prims import XFormPrim
from omni.isaac.core.robots import Robot
from omni.isaac.core.utils.nucleus import get_assets_root_path
from omni.isaac.core.utils.prims import define_prim, get_prim_at_path
from omni.isaac.core.utils.rotations import euler_angles_to_quat
from omni.isaac.core.utils.stage import add_reference_to_stage, get_current_stage

from robot_specs import RobotSpec

# graspsim's robot.py - graspsim's directory is on sys.path (demo_setup.py).
from robot import UR5E_SPEC as GRASPSIM_UR5E, stretch_finger_prims

# Below this the robot's prims: <ROBOT_ROOT>/<name> (and <ROBOT_ROOT>/gripper).
ROBOT_ROOT = "/World/Robot"

# UR5e + Hand-E: graspsim's
UR5E_USD = GRASPSIM_UR5E.robot_usd
HAND_E_USD = GRASPSIM_UR5E.gripper_usd
HAND_E_OFFSET = GRASPSIM_UR5E.gripper_offset
# The fingers move along tool0's y (measured in Isaac Sim): as the grasp poses (the Franka hand's
# fingers along its y) and the Hand-E's collision spheres in graspsim's ur5e.yml have them. A setup
# with finger_axis x turns it 90° about tool0's z (RobotSpec.with_gripper_yaw), as graspsim does.
HAND_E_ORIENTATION = GRASPSIM_UR5E.gripper_orientation
# Slider 0 is open (50 mm between the fingertips), closed is -0.025 (UR5E_SPEC.finger_closed_positions)
HAND_E_FINGER_JOINTS = GRASPSIM_UR5E.finger_joint_names
# Like the Franka's: acceleration drive, at most 40 N (graspsim/robot.py says why)
HAND_E_FINGER_DRIVE = GRASPSIM_UR5E.finger_drive
# The USD's own range is 0 .. 0.025 (50 .. 100 mm): down to -0.025, so that the fingers close.
# The fingers' alone - graspsim's joint_limit_overrides widen the arm's limits, which stay here.
HAND_E_FINGER_LIMITS = GRASPSIM_UR5E.finger_limit_overrides

# Convex decomposition of the colliding meshes, as graspsim/constants.py
HULL_VERTEX_LIMIT = 64
MAX_CONVEX_HULLS = 2048
HAND_VOXEL_RESOLUTION = 620_000


def flange_path(spec: RobotSpec) -> str:
    """The prim of the robot's flange link, which moves with the arm."""
    return f"{ROBOT_ROOT}/{spec.name}/{spec.flange}"


def create_robot(
    spec: RobotSpec, base_position: np.ndarray, yaw: float, home: Optional[tuple] = None,
    gripper_yaw: float = 0.0, finger_extension: int = 0,
) -> Robot:
    """The robot at `base_position` (x, y, z), its working direction at angle `yaw` - before the
    world is reset. Its default state is `home` (its articulation's order), else spec.home. The
    UR5e's Hand-E turned by `gripper_yaw` [deg] about the flange's z (setups.Setup.gripper_yaw),
    its fingers `finger_extension` mm longer (setups.Setup.finger_extension), as graspsim has them."""
    define_prim(ROBOT_ROOT, "Xform")
    XFormPrim(
        ROBOT_ROOT,
        translation=np.asarray(base_position, dtype=float),
        orientation=euler_angles_to_quat(np.array([0.0, 0.0, yaw])),
    )
    prim_path = f"{ROBOT_ROOT}/{spec.name}"

    if spec.name == "franka":
        from omni.isaac.franka import Franka

        robot = Franka(prim_path=prim_path, name=spec.name)
    else:
        _assemble_ur5e_hand_e(prim_path, f"{ROBOT_ROOT}/gripper", gripper_yaw, finger_extension)
        robot = Robot(prim_path=prim_path, name=spec.name)

    robot.set_joints_default_state(positions=np.array(home if home is not None else spec.home))
    configure_collisions(spec)
    return robot


def configure_collisions(spec: RobotSpec) -> None:
    """The robot's collision geometry as graspsim sets it (graspsim/robot.py:
    configure_robot_prims, without its armature; the Hand-E's finger limits come with its
    assembly) - before the world is reset."""
    for rel_path in spec.finger_collision_prims:
        prim = _robot_prim(rel_path)
        if prim is not None:
            _set_convex_decomposition(prim, shrink_wrap=True)

    if spec.hand_collision_prim is not None:
        prim = _robot_prim(spec.hand_collision_prim)
        if prim is not None:
            _set_convex_decomposition(
                prim, shrink_wrap=True, voxel_resolution=HAND_VOXEL_RESOLUTION
            )
            prim.GetAttribute("physics:collisionEnabled").Set(False)

    for rel_path in spec.collision_disabled_prims:
        prim = _robot_prim(rel_path)
        # The Hand-E's links are Xforms with a CollisionAPI of their own: the meshes below them
        # keep colliding, in graspsim too.
        attr = prim.GetAttribute("physics:collisionEnabled") if prim is not None else None
        if attr is not None and attr.IsValid():
            attr.Set(False)


def _robot_prim(rel_path: str):
    prim = get_prim_at_path(f"{ROBOT_ROOT}/{rel_path}")
    if not prim.IsValid():
        print(f"[WARN] Prim not found: {ROBOT_ROOT}/{rel_path}", flush=True)
        return None
    return prim


def _set_convex_decomposition(
    prim, shrink_wrap: bool, voxel_resolution: Optional[int] = None
) -> None:
    api = PhysxSchema.PhysxConvexDecompositionCollisionAPI.Apply(prim)
    UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr().Set("convexDecomposition")
    api.CreateHullVertexLimitAttr().Set(HULL_VERTEX_LIMIT)
    api.CreateMaxConvexHullsAttr().Set(MAX_CONVEX_HULLS)
    if voxel_resolution is not None:
        api.CreateVoxelResolutionAttr().Set(voxel_resolution)
    api.CreateShrinkWrapAttr().Set(shrink_wrap)


def _assemble_ur5e_hand_e(robot_path: str, gripper_path: str, gripper_yaw: float = 0.0,
                          finger_extension: int = 0) -> None:
    """UR5e and Hand-E referenced next to each other and joined at tool0 into one articulation,
    the Hand-E turned by `gripper_yaw` [deg] about tool0's z, its fingers `finger_extension` mm
    longer (graspsim/robot.py: stretch_finger_prims)."""
    from omni.isaac.robot_assembler import RobotAssembler

    add_reference_to_stage(get_assets_root_path() + UR5E_USD, robot_path)
    add_reference_to_stage(HAND_E_USD, gripper_path)
    if finger_extension:
        stretch_finger_prims(gripper_path, finger_extension)

    RobotAssembler().assemble_articulations(
        base_robot_path=robot_path,
        attach_robot_path=gripper_path,
        base_robot_mount_frame=GRASPSIM_UR5E.base_mount_frame,
        attach_robot_mount_frame=GRASPSIM_UR5E.gripper_mount_frame,
        fixed_joint_offset=np.array(HAND_E_OFFSET),
        fixed_joint_orient=euler_angles_to_quat(
            np.array(GRASPSIM_UR5E.with_gripper_yaw(gripper_yaw).gripper_orientation), degrees=True
        ),
        mask_all_collisions=False,
        single_robot=True,
    )

    stage = get_current_stage()
    # The assembler leaves a reference of each prim to itself, which breaks the composition
    # (graspsim/robot.py, pl/pl.py).
    for path in (robot_path, gripper_path):
        omni.kit.commands.execute(
            "RemoveReference",
            stage=stage,
            prim_path=Sdf.Path(path),
            reference=Sdf.Reference(assetPath=path),
        )

    for joint_name in HAND_E_FINGER_JOINTS:
        joint = stage.GetPrimAtPath(Sdf.Path(f"{gripper_path}/{joint_name}"))
        drive = UsdPhysics.DriveAPI.Apply(joint, "linear")
        drive.CreateTypeAttr().Set(HAND_E_FINGER_DRIVE.get("type", "force"))
        drive.CreateStiffnessAttr().Set(HAND_E_FINGER_DRIVE["stiffness"])
        drive.CreateDampingAttr().Set(HAND_E_FINGER_DRIVE["damping"])
        drive.CreateMaxForceAttr().Set(HAND_E_FINGER_DRIVE["max_force"])
        PhysxSchema.PhysxJointAPI.Apply(joint)

    # Relative to the robot's parent, as graspsim's are to an environment ("gripper/Slider_1")
    for rel_path, lower, upper in HAND_E_FINGER_LIMITS:
        joint = _robot_prim(rel_path)
        if joint is None:
            continue
        if lower is not None:
            joint.GetAttribute("physics:lowerLimit").Set(lower)
        if upper is not None:
            joint.GetAttribute("physics:upperLimit").Set(upper)
