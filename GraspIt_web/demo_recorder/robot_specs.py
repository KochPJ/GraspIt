"""The robots a demonstration can be recorded with, as data: Franka Panda, and UR5e with a Robotiq
Hand-E - their start pose, where they stand on the table and how they collide. robots.py builds
them in Isaac Sim.

Standard library only: the API reads these for the page (its placement view) without Isaac Sim.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Optional, Tuple


@dataclass(frozen=True)
class RosFrames:
    """The robot as the episodes have it (demo_dataset.py): the frames and joints of its ROS driver."""
    # The robot's base link - what the simulation's poses are relative to - and the frame the
    # episodes' poses are in
    root: str
    base: str
    # /tf: the links the joints move, each in the one before it, the first one where they begin
    links: Tuple[str, ...]
    # /tf_static, (parent, child): known to the robot's Lula kinematics ...
    fixed: Tuple[Tuple[str, str], ...]
    # /joint_states: the arm's joints in the driver's order
    joints: Tuple[str, ...]
    # ... and the ones that are not: parent, child, position, orientation (w, x, y, z)
    extra: Tuple[Tuple[str, str, Tuple[float, float, float], Tuple[float, float, float, float]], ...] = ()


@dataclass(frozen=True)
class RobotSpec:
    name: str
    label: str
    # Joint positions (arm and fingers) the robot starts in and holds: hand above the
    # table, along the base's +x axis.
    home: Tuple[float, ...]
    # The joints of `home`, in the articulation's order - the arm's as in its URDF and cuRobo's
    # cspace; the page poses the URDF with them.
    joint_names: Tuple[str, ...]
    # Base centre from both edges of a table corner [m], by default (placement.default_offset):
    # the base stands fully on the table.
    base_inset: float
    # The flange's link (z out of the flange): what a wrist camera's hand-eye calibration is
    # relative to.
    flange: str
    # Gap between the fingertips with both finger joints at 0 [m]: the gripper's opening is this
    # plus the finger joints (a recording's gripper_width).
    gripper_width_zero: float = 0.0
    # Collision geometry, graspsim's (graspsim/robot.py: FRANKA_SPEC, UR5E_SPEC), relative to
    # robots.ROBOT_ROOT: the fingers' meshes collide as a convex decomposition; the hand's gets one
    # too but does not collide; these do not collide at all.
    finger_collision_prims: Tuple[str, ...] = ()
    hand_collision_prim: Optional[str] = None
    collision_disabled_prims: Tuple[str, ...] = ()
    # The joints whose turn shows a trajectory going round instead of straight to its grasp
    # (demo_plan.choose_grasps, --max_joint_turn): the base and the elbow (the arm into another
    # configuration) and the flange (the hand the other way round). Not the ones that only tilt
    # the hand: a grasp from the side needs them.
    turn_joints: Tuple[str, ...] = ()
    # Lula's kinematics of the robot (recording.Kinematics: the TCP and the lift): Isaac Sim's own
    # files, relative to the omni.isaac.motion_generation extension - with the robot's own joint
    # limits, as the USD has them. Not graspsim's, which widens them so that Lula finds more lifts
    # (graspsim/robot.py: joint_limit_overrides): a demonstration stays within the real robot's.
    lula_description: str = ""
    lula_urdf: str = ""
    ros: Optional[RosFrames] = None

    def summary(self) -> dict:
        """What the page needs to draw the robot where demo_setup.py puts it."""
        return {
            "label": self.label,
            "base_inset": self.base_inset,
            "home": dict(zip(self.joint_names, self.home)),
            # Where the page puts the hand camera (real_camera.py: hand_eye)
            "flange": self.flange,
        }


ROBOTS: Dict[str, RobotSpec] = {
    "franka": RobotSpec(
        name="franka",
        label="Franka Panda",
        home=(0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785, 0.04, 0.04),
        joint_names=(
            *(f"panda_joint{i}" for i in range(1, 8)),
            "panda_finger_joint1",
            "panda_finger_joint2",
        ),
        base_inset=0.15,
        flange="panda_link8",
        # Each finger 0 .. 0.04 from the middle
        gripper_width_zero=0.0,
        finger_collision_prims=(
            "franka/panda_leftfinger/geometry/panda_leftfinger",
            "franka/panda_rightfinger/geometry/panda_rightfinger",
        ),
        hand_collision_prim="franka/panda_hand/geometry/panda_hand",
        # Its elbow (joint 4) only bends one way: the base and the flange.
        turn_joints=("panda_joint1", "panda_joint7"),
        lula_description="motion_policy_configs/franka/rmpflow/robot_descriptor.yaml",
        lula_urdf="motion_policy_configs/franka/lula_franka_gen.urdf",
        ros=RosFrames(
            root="panda_link0",
            base="panda_link0",
            links=tuple(f"panda_link{i}" for i in range(8)),
            fixed=(("panda_link7", "panda_link8"),),
            joints=tuple(f"panda_joint{i}" for i in range(1, 8)),
            extra=(("world", "panda_link0", (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),),
        ),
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
    ),
    "ur5e": RobotSpec(
        name="ur5e",
        label="UR5e + Robotiq Hand-E",
        # Hand-E pointing straight down, tool0 0.42 m in front of and 0.42 m above the base (UR
        # DH kinematics) - graspsim's pose holds it only 0.27 m up, the fingers just above the
        # table. Without the shoulder's extra -69.6° tool0 would lie at 69.6° from +x. The
        # fingers open: Slider 0 is 50 mm between the fingertips, closed is -0.025.
        home=(-1.6 - math.radians(69.6), -1.35, -1.95, -1.412, math.pi / 2, -1.6, 0.0, 0.0),
        joint_names=(
            "shoulder_pan_joint",
            "shoulder_lift_joint",
            "elbow_joint",
            "wrist_1_joint",
            "wrist_2_joint",
            "wrist_3_joint",
            # The Hand-E's fingers (robots.HAND_E_FINGER_JOINTS)
            "Slider_1",
            "Slider_2",
        ),
        base_inset=0.12,
        # The Hand-E sits robots.HAND_E_OFFSET further along its z.
        flange="tool0",
        # Sliders at 0: 50 mm (measured in Isaac Sim), each -0.025 .. +0.025 from there
        gripper_width_zero=0.05,
        finger_collision_prims=(
            "gripper/left_gripper/D_A03_ASM_DOIGTS_PARALLELES_1ROBOTIQ_HAND_E_DEFEATURE_02",
            "gripper/right_gripper/D_A03_ASM_DOIGTS_PARALLELES_1ROBOTIQ_HAND_E_DEFEATURE_02",
        ),
        collision_disabled_prims=(
            "gripper/base_link",
            "gripper/left_gripper",
            "gripper/right_gripper",
        ),
        turn_joints=("shoulder_pan_joint", "elbow_joint", "wrist_3_joint"),
        lula_description="motion_policy_configs/universal_robots/ur5e/rmpflow/ur5e_robot_description.yaml",
        lula_urdf="motion_policy_configs/universal_robots/ur5e/ur5e.urdf",
        # As the real cell's bags have them (2026-12-15)
        ros=RosFrames(
            root="base_link",
            # The UR controller's: base_link turned by 180 degrees about z
            base="base",
            links=("base_link_inertia", "shoulder_link", "upper_arm_link", "forearm_link", "wrist_1_link",
                   "wrist_2_link", "wrist_3_link"),
            fixed=(("base_link", "base"), ("base_link", "base_link_inertia"), ("wrist_3_link", "flange"),
                   ("flange", "tool0")),
            joints=("shoulder_pan_joint", "wrist_2_joint", "wrist_3_joint", "wrist_1_joint", "elbow_joint",
                    "shoulder_lift_joint"),
            extra=(
                ("world", "base_link", (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
                ("tool0", "gripper_link", (0.0, 0.0, 0.075), (1.0, 0.0, 0.0, 0.0)),
                ("wrist_3_link", "ft_frame", (0.0, 0.0, 0.0), (0.0, 1.0, 0.0, 0.0)),
            ),
        ),
    ),
}
