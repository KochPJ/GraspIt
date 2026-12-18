from __future__ import annotations

import logging
from typing import Dict, List, Optional, Tuple

import numpy as np
from scipy.spatial.transform import Rotation as R

from omni.isaac.core.articulations import ArticulationView
from omni.isaac.core.prims import RigidPrimView, XFormPrim
from omni.isaac.core.simulation_context import SimulationContext
from omni.isaac.core.utils.prims import get_prim_at_path
from omni.isaac.core.utils.rotations import matrix_to_euler_angles, rot_matrix_to_quat
from omni.isaac.debug_draw import _debug_draw
from pxr import Gf, Sdf, Usd, UsdGeom

from controller import RobotController
from environment import Environment

logger = logging.getLogger(__name__)


def _stage_pose(prim: Usd.Prim, cache: UsdGeom.XformCache) -> Tuple[np.ndarray, np.ndarray]:
    """A prim's world pose as the stage has it: (position, rotation matrix), through the step's
    `cache` - ComputeLocalToWorldTransform is the same with a cache of its own for each call."""
    matrix = np.array(cache.GetLocalToWorldTransform(prim)).T
    rotation = matrix[:3, :3]
    # Without the prim's scale
    return matrix[:3, 3], rotation / np.linalg.norm(rotation, axis=0)


class RobotObserver:
    """Observes robot-object interactions across multiple environments and tracks
    slip (relative pose drift) between the TCP and the grasped object.

    The slip is how far the object slid and turned in the gripper - while closing since it began
    to close, in the tests since the lift began, so that what closing did (the fingers pushing or
    turning it into place) is not counted again in every test -, along and about the TCP's axes:
    of its point that was at the TCP then - not its origin, which a turn
    of the object alone moves by its distance from the grasp (70-115 mm for some of scenes_3's
    objects) - and its orientation. Its pose against the hand link's (RobotSpec.hand_link), both
    from the stage, of the same physics step: the poses there are a step behind the joints the
    controller's TCP is computed from, so against that TCP every motion would seem a slip of its
    speed times a step (19 mm lifting at 1.1 m/s, 1.5 deg in the pendulum's 90 deg/s).

    Each step it reads what it needs of all environments at once - their joints through one view
    of all arms, the fingers' contacts once - and moves the TCP markers only in steps that are
    rendered (render_step): with 50 environments it took a fourth of the step, the markers alone
    two thirds of that (graspsim/README.md, Rendering).
    """

    def __init__(
        self,
        envs: List[Environment],
        work_positions: List[np.ndarray],
        robot_positions: List[np.ndarray],
        controller: RobotController,
        leftfinger: RigidPrimView,
        rightfinger: RigidPrimView,
        hand_link: str,
        num_tests: int = 3,
    ) -> None:
        """
        Args:
            envs:            Environments to observe.
            work_positions:  World-space workstation offsets per environment.
            robot_positions: Robot base offsets per object.
            controller:      Controller used for forward kinematics.
            leftfinger:      Rigid-body view of the left gripper finger.
            rightfinger:     Rigid-body view of the right gripper finger.
            hand_link:       The link the TCP is fixed to, below each environment prim
                             (RobotSpec.hand_link).
            num_tests:       The test set's tests after closing (test_sets.py).
        """
        #: Slip slots per grasp: closing, then each test (Environment.test_index + 1).
        self.NUM_TESTS = 1 + num_tests
        self.envs = envs
        self.work_positions = work_positions
        self.robot_positions = robot_positions
        self.controller = controller
        self.contact_left = leftfinger
        self.contact_right = rightfinger

        self.initial_pose = envs[0].scene.get_init_pose()
        logger.debug("Initial object poses:")
        print("Initial object poses:")
        for pos, ori in self.initial_pose:
            logger.debug("  pos=%s ori=%s", pos, ori)
            print("  pos=%s ori=%s", pos, ori)

        self.draw = _debug_draw.acquire_debug_draw_interface()

        # Rotation of the robot base in the world frame.
        self._base_rotation = controller.base_rotation

        num_envs = len(envs)
        self.tcps: List[XFormPrim] = []
        # Per environment from the start of closing: the TCP's axes and position in the hand
        # link's frame and the object's position and orientation in that frame (_slip_reference)
        self.slip_refs: List[Optional[Tuple[np.ndarray, ...]]] = [None] * num_envs
        # The same from the start of the lift, what the tests' slip is measured against
        self.lift_refs: List[Optional[Tuple[np.ndarray, ...]]] = [None] * num_envs

        if not hand_link:
            raise ValueError("The robot spec names no hand_link for the slip.")
        self.hands: List[Usd.Prim] = [get_prim_at_path(f"{env.prim_path}/{hand_link}") for env in envs]
        if not all(hand.IsValid() for hand in self.hands):
            raise ValueError(f"No hand link {hand_link} below {envs[0].prim_path}.")

        # Root prim that groups all TCP frames.
        self._tcp_root = XFormPrim("/World/tcp")
        for i in range(num_envs):
            self.tcps.append(XFormPrim(f"/World/tcp/tcp_{i}", scale=[0.04, 0.04, 0.04]))

        # NaN: nothing measured yet
        self.max_slip_pos = np.full((num_envs, self.NUM_TESTS, 3), np.nan)
        self.max_slip_ori = np.full((num_envs, self.NUM_TESTS, 3), np.nan)

        # All environments' arms in one physics view (_arm_joint_positions), made at the first update
        self._arms: Optional[ArticulationView] = None
        self._arm_rows: Optional[np.ndarray] = None
        # The step's contact forces of the fingers, fetched once (_grasp_lost)
        self._contacts: Optional[Tuple[np.ndarray, np.ndarray]] = None
        # The step's transforms of the stage (_stage_pose)
        self._xform_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        # The TCP markers' xformOps, and the world-to-local of their parent (None: the identity)
        self._marker_ops = [
            (tcp.prim.GetAttribute("xformOp:translate"), tcp.prim.GetAttribute("xformOp:orient"))
            for tcp in self.tcps
        ]
        parent = np.array(
            UsdGeom.Xformable(self._tcp_root.prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        ).T
        self._marker_parent = None if np.allclose(parent, np.eye(4)) else np.linalg.inv(parent)
        #: Whether the coming step renders a frame - set by graspsim.py's loop: the TCP markers are
        #: moved only then, nobody sees them in between.
        self.render_step = True

        self.slip: Dict[int, list] = {}

    # ------------------------------------------------------------------
    # Slip computation
    # ------------------------------------------------------------------

    def _object_in_hand(self, env_id: int, obj_id: int) -> Tuple[np.ndarray, np.ndarray]:
        """The object's position and orientation in the hand link's frame, as the stage has them."""
        hand_pos, hand_rot = _stage_pose(self.hands[env_id], self._xform_cache)
        obj_pos, obj_rot = _stage_pose(self.envs[env_id].scene.objects[obj_id].prim, self._xform_cache)
        return hand_rot.T @ (obj_pos - hand_pos), hand_rot.T @ obj_rot

    def _slip_reference(
        self, env_id: int, obj_id: int, tcp_pos: np.ndarray, tcp_rot: np.ndarray
    ) -> Tuple[np.ndarray, ...]:
        """What the slip is measured against, as the gripper begins to close: the TCP's axes and
        position in the hand link's frame - the arm at rest, so the controller's TCP and the stage
        agree - and the object's pose in that frame."""
        hand_pos, hand_rot = _stage_pose(self.hands[env_id], self._xform_cache)
        return (hand_rot.T @ tcp_rot, hand_rot.T @ (tcp_pos - hand_pos), *self._object_in_hand(env_id, obj_id))

    def _lift_reference(self, env_id: int, obj_id: int) -> Tuple[np.ndarray, ...]:
        """What the tests' slip is measured against, as the lift begins: the TCP in the hand link's
        frame as when closing began (it is fixed to the link - and the arm moving now, the
        controller's TCP would be a step ahead of the stage) and the object's pose in it now."""
        return (*self.slip_refs[env_id][:2], *self._object_in_hand(env_id, obj_id))

    def calculate_slip(
        self,
        env_id: int,
        obj_id: int,
        reference: Tuple[np.ndarray, ...],
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Compute translational and rotational slip between TCP and object.

        Args:
            env_id:    Environment index.
            obj_id:    Index of the currently observed object.
            reference: What it is measured against (_slip_reference: since closing began,
                       _lift_reference: since the lift began).

        Returns:
            Tuple (position_slip, orientation_slip): how far the object's point at the TCP moved
            in the gripper since `reference` [m], along the TCP's axes (x, y the closing
            direction, z the approach), and how far the object turned about them, as Euler angles
            in degrees.
        """
        tcp_axes, tcp_pos, start_pos, start_rot = reference
        obj_pos, obj_rot = self._object_in_hand(env_id, obj_id)
        # The object's turn since then, in the hand link's frame
        turned = obj_rot @ start_rot.T
        point = obj_pos + turned @ (tcp_pos - start_pos)
        position_slip = tcp_axes.T @ (point - tcp_pos)
        turn = tcp_axes.T @ turned @ tcp_axes
        orientation_slip = matrix_to_euler_angles(turn, degrees=True, extrinsic=False)

        return position_slip, orientation_slip

    # ------------------------------------------------------------------
    # Main update
    # ------------------------------------------------------------------

    def update(self, step_index: int, obj_id: int) -> None:
        """Update all environments for a single simulation step.

        Args:
            step_index: Current simulation step (kept for API compatibility).
            obj_id:     Index of the object currently being observed.
        """
        active = [(i, env) for i, env in enumerate(self.envs) if env.get_env_state() != Environment.State.IDLE]
        if not active:
            return
        # The step's data, each fetched at most once for all environments
        self._contacts = None
        self._xform_cache.Clear()
        joints = self._arm_joint_positions()
        markers = []

        for i, env in active:
            robot_state = env.get_robot_state()
            env_state = env.get_env_state()
            reference = robot_state == Environment.RobotState.CLOSE and self.slip_refs[i] is None

            # The TCP, from the joints: for its marker and for what the slip is measured against
            if self.render_step or reference:
                t, r = self.controller.tcp(joints[i])
                tcp_pos = self._base_rotation @ t + self.robot_positions[obj_id] + self.work_positions[i]
                tcp_rot = self._base_rotation @ r
                if self.render_step:
                    markers.append((i, tcp_pos, tcp_rot))

            # Grasp-loss detection during the tests.
            if robot_state == Environment.RobotState.TESTING and self._grasp_lost(i):
                self._handle_grasp_loss(i, env.test_index)
                continue

            # What the slip is measured against, once the gripper closes.
            if reference:
                self.slip_refs[i] = self._slip_reference(i, obj_id, tcp_pos, tcp_rot)

            # What the tests' slip is measured against, once the lift begins: what closing did
            # stays in closing's slot
            if robot_state == Environment.RobotState.TESTING and self.lift_refs[i] is None:
                self.lift_refs[i] = self._lift_reference(i, obj_id)

            if robot_state in (
                Environment.RobotState.CLOSE,
                Environment.RobotState.TESTING,
            ):
                closing = robot_state == Environment.RobotState.CLOSE
                position_slip, orientation_slip = self.calculate_slip(
                    env_id=i, obj_id=obj_id, reference=self.slip_refs[i] if closing else self.lift_refs[i]
                )
                slot = 0 if closing else 1 + env.test_index
                self._update_max_slip(i, slot, position_slip, orientation_slip)
                self._add_slip(i, env.get_grasp_pose_idx())

            elif env_state == Environment.State.FINISHED:
                self._reset_env_slip(i)
                logger.debug("Environment %d finished.", i)
                print("Environment %d finished.", i)

        if markers:
            self._move_markers(markers)

    # ------------------------------------------------------------------
    # Private helpers
    # ------------------------------------------------------------------

    def _arm_joint_positions(self) -> np.ndarray:
        """All environments' joint positions, a row each, read at once: through one physics view of
        all arms, made at the first update (and again once its handle is no longer valid)."""
        if self._arms is None or not self._arms.is_physics_handle_valid():
            first = self.envs[0]
            # As viewer.py's contact views: /World/Workstation_0 -> /World/Workstation_*
            paths = first.articulation.prim_path.replace(first.prim_path, first.prim_path[:-1] + "*", 1)
            arms = ArticulationView(prim_paths_expr=paths, name="observer_arms", reset_xform_properties=False)
            arms.initialize(SimulationContext.instance().physics_sim_view)
            rows = {path: k for k, path in enumerate(arms.prim_paths)}
            self._arm_rows = np.array([rows[env.articulation.prim_path] for env in self.envs])
            self._arms = arms
        return self._arms.get_joint_positions()[self._arm_rows]

    def _move_markers(self, markers: List[Tuple[int, np.ndarray, np.ndarray]]) -> None:
        """Move the TCP markers of (environment, position, rotation) in the world - in one change
        of the stage, not one each."""
        with Sdf.ChangeBlock():
            for i, position, rotation in markers:
                if self._marker_parent is not None:
                    pose = np.eye(4)
                    pose[:3, :3], pose[:3, 3] = rotation, position
                    pose = self._marker_parent @ pose
                    rotation, position = pose[:3, :3], pose[:3, 3]
                translate, orient = self._marker_ops[i]
                translate.Set(Gf.Vec3d(*position))
                quat = rot_matrix_to_quat(rotation)
                orient.Set(Gf.Quatf(*quat) if orient.GetTypeName() == "quatf" else Gf.Quatd(*quat))

    def _grasp_lost(self, env_id: int) -> bool:
        """Return True if neither finger reports any contact force."""
        if self._contacts is None:
            self._contacts = (
                np.asarray(self.contact_left.get_net_contact_forces(clone=False)),
                np.asarray(self.contact_right.get_net_contact_forces(clone=False)),
            )
        contacts_left, contacts_right = self._contacts[0][env_id], self._contacts[1][env_id]
        return bool(np.all(contacts_left == 0) and np.all(contacts_right == 0))

    def _handle_grasp_loss(self, env_id: int, test_index: int) -> None:
        """Clean up slip data after a lost grasp and mark the robot as COLLISION."""
        env = self.envs[env_id]
        self.discard_test(env_id, test_index)
        logger.info("Grasp lost in environment %d.", env_id)
        print("Grasp lost in environment %d.", env_id)
        env.set_robot_state(Environment.RobotState.COLLISION)

    def _update_max_slip(
        self,
        env_id: int,
        slot: int,
        position_slip: np.ndarray,
        orientation_slip: np.ndarray,
    ) -> None:
        """Track the componentwise maxima of slip in `slot`: 0 closing, 1 + the test's index - the
        furthest either way, with its sign."""
        for furthest, slip in ((self.max_slip_pos, position_slip), (self.max_slip_ori, orientation_slip)):
            current = furthest[env_id, slot]
            take = np.isnan(current) | (np.abs(slip) > np.abs(current))
            current[take] = np.asarray(slip)[take]

    def _reset_env_slip(self, env_id: int) -> None:
        """Reset the slip tracking state of a single environment."""
        self.slip_refs[env_id] = None
        self.lift_refs[env_id] = None
        self.max_slip_pos[env_id] = np.nan
        self.max_slip_ori[env_id] = np.nan

    def _add_slip(self, env_id: int, grasp_pose_idx: int) -> None:
        """Store the current max-slip values for *grasp_pose_idx* (None for nothing measured)."""
        values = np.stack((self.max_slip_pos[env_id], self.max_slip_ori[env_id]))
        slip = values.astype(object)
        slip[np.isnan(values)] = None
        self.slip[grasp_pose_idx] = slip.tolist()

    # ------------------------------------------------------------------
    # Public data access
    # ------------------------------------------------------------------

    def discard_test(self, env_id: int, test_index: int) -> None:
        """The environment's grasp failed the test set's test `test_index` (0: the lift): discards
        the slip data of it (and later tests) so that only the tests it passed remain recorded -
        none at all where it was lost while lifting."""
        grasp_pose_idx = self.envs[env_id].get_grasp_pose_idx()

        if grasp_pose_idx in self.slip:
            if test_index == 0:
                self.remove_slip(grasp_pose_idx)
            else:
                self.max_slip_pos[env_id][1 + test_index:] = np.nan
                self.max_slip_ori[env_id][1 + test_index:] = np.nan
                self._add_slip(env_id, grasp_pose_idx)

        self._reset_env_slip(env_id)

    def remove_slip(self, grasp_pose_idx: int) -> None:
        """Remove the stored slip record for a specific grasp pose."""
        self.slip.pop(grasp_pose_idx, None)

    def reset(self) -> None:
        """Reset the observer's slip tracking state across all environments."""
        self.slip = {}
        for i in range(len(self.envs)):
            self._reset_env_slip(i)

    def get_slip(self) -> Dict[int, list]:
        """Return the collected slip data indexed by grasp pose, in its order."""
        return dict(sorted(self.slip.items()))
    