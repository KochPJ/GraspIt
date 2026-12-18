"""Recording demonstrations in Isaac Sim: graspsim's grasps of a scene driven with the demo's robot -
approach, close, lift as one skill - and written down step by step (demo_dataset.py).

An episode:
  1. the objects back where the scene puts them, the arm at its trajectory's first waypoint (its
     start, graspsim's start variance), the fingers open; nothing moves the scene out of the way
  2. the trajectory, one waypoint per physics step (1/60 s), as graspsim drives it
  3. still, until the arm is there (at most SETTLE_MAX_STEPS)
  4. the fingers closing for CLOSE_STEPS, as long as graspsim closes them
  5. the TCP lifted straight up by --lift_height (Lula, as graspsim's move up), the fingers
     squeezing as in graspsim
  6. still for HOLD_STEPS
It succeeded if the object rose by at least MIN_LIFT_FRACTION of the lift height; only those are
kept. Each physics step is recorded: what the robot has before its target is applied, and that
target. --record_hz times a second also what each camera sees of that state (rendered at the end of
the step before, twice: _render).
"""

from __future__ import annotations

import os
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional

import numpy as np

import lula
from omni.isaac.core.utils.rotations import euler_angles_to_quat, quat_to_rot_matrix, rot_matrix_to_quat
from omni.isaac.core.utils.types import ArticulationAction
from omni.isaac.motion_generation import (
    ArticulationTrajectory,
    LulaKinematicsSolver,
    LulaTaskSpaceTrajectoryGenerator,
)

import demo_dataset
import demo_plan
import real_camera
# graspsim's robot.py (graspsim's directory is on sys.path, demo_setup.py): how graspsim plans,
# closes and lifts with each robot.
import robot as graspsim_robot

GRASPSIM_SPECS = {"franka": graspsim_robot.FRANKA_SPEC, "ur5e": graspsim_robot.UR5E_SPEC}

PHYSICS_DT = 1.0 / demo_plan.PHYSICS_HZ
# Steps after a reset before the episode begins (not recorded), each one rendered: the camera's
# frame shows images changed before (--textures, the scene's) only from the third rendered step on
# (measured; with a render on the last step alone the first frame still had the old ones)
RESET_STEPS = 6
# After the approach: until every arm joint is this close to its last waypoint [rad]
SETTLE_TOLERANCE = 0.01
SETTLE_MIN_STEPS = 3
SETTLE_MAX_STEPS = 50
# graspsim: MAX_CLOSE_TIME / T_INCREMENT_CLOSE
CLOSE_STEPS = 50
HOLD_STEPS = 30
# The object must rise by this share of the lift height
MIN_LIFT_FRACTION = 0.5
# How often the page's camera preview is written while recording [s]
PREVIEW_INTERVAL_S = 0.5


class BaseFrame:
    """The robot's base frame: on the table at `position`, turned by `yaw` about z."""

    def __init__(self, position, yaw: float):
        self.position = np.asarray(position, dtype=float)
        self.rotation = quat_to_rot_matrix(euler_angles_to_quat(np.array([0.0, 0.0, yaw])))

    def pose(self, position, orientation_wxyz) -> np.ndarray:
        """A world pose in the base frame: x, y, z, qw, qx, qy, qz."""
        local = self.rotation.T @ (np.asarray(position, dtype=float) - self.position)
        rotation = self.rotation.T @ quat_to_rot_matrix(np.asarray(orientation_wxyz, dtype=float))
        return np.concatenate([local, rot_matrix_to_quat(rotation)])


def _extension_path(path: str) -> str:
    """A Lula file of the motion generation extension (robot_specs: lula_description, lula_urdf)."""
    return graspsim_robot.resolve_extension_path(path, "omni.isaac.motion_generation")


class Kinematics:
    """The robot's Lula kinematics as graspsim's controller.py uses them: the TCP, and the lift -
    but with Isaac Sim's own Lula files (`lula`: robot_specs.RobotSpec), within the robot's own
    joint limits; graspsim's (`spec`) widens them."""

    def __init__(self, spec, lula):
        description = _extension_path(lula.lula_description)
        urdf = _extension_path(lula.lula_urdf)
        self.solver = LulaKinematicsSolver(robot_description_path=description, urdf_path=urdf)
        self.generator = LulaTaskSpaceTrajectoryGenerator(robot_description_path=description, urdf_path=urdf)
        config = self.generator.get_path_conversion_config()
        config.max_iterations = 1000
        config.max_position_deviation = 0.01
        self.ee_frame = spec.ee_frame
        self.tcp_offset = np.asarray(spec.tcp_offset, dtype=float)
        self.tcp_turn = spec.tcp_turn
        self.num_arm = spec.num_arm_joints
        self.ros = lula.ros

    def frame(self, name: str, arm_positions) -> np.ndarray:
        """A link's pose (4x4) in the base frame."""
        out = np.eye(4)
        out[:3, 3], out[:3, :3] = self.solver.compute_forward_kinematics(
            name, np.asarray(arm_positions, dtype=float)[: self.num_arm]
        )
        return out

    def links(self, arm_positions) -> List[demo_dataset.Transform]:
        """The arm's links, each in the one before it, as the robot's ROS driver has them."""
        poses = [self.frame(name, arm_positions) for name in self.ros.links]
        return [(parent, child, np.linalg.inv(a) @ b)
                for parent, child, a, b in zip(self.ros.links, self.ros.links[1:], poses, poses[1:])]

    def static(self, arm_positions) -> List[demo_dataset.Transform]:
        """The robot's frames that do not move against each other."""
        return [
            *((parent, child, np.linalg.inv(self.frame(parent, arm_positions)) @ self.frame(child, arm_positions))
              for parent, child in self.ros.fixed),
            *((parent, child, demo_dataset.matrix(position, orientation))
              for parent, child, position, orientation in self.ros.extra),
        ]

    def tool(self, arm_positions) -> np.ndarray:
        """The TCP as the real robot has it: the ee frame moved to the TCP, not turned with the
        gripper - 4x4, in the base frame."""
        out = self.frame(self.ee_frame, arm_positions)
        out[:3, 3] += out[:3, :3] @ self.tcp_offset
        return out

    def lift(self, articulation, arm_positions, height: float) -> List[ArticulationAction]:
        """The arm's actions, one per physics step, moving the TCP straight up by `height` (the
        base stands upright: its z is the world's). Empty if Lula finds no path."""
        arm_positions = np.asarray(arm_positions, dtype=float)[: self.num_arm]
        position, rotation = self.solver.compute_forward_kinematics(self.ee_frame, arm_positions)
        w, x, y, z = rot_matrix_to_quat(rotation)
        path = lula.create_composite_path_spec(arm_positions)
        task = lula.create_task_space_path_spec(lula.Pose3(lula.Rotation3(w, x, y, z), position))
        task.add_translation(position + np.array([0.0, 0.0, height]))
        path.add_task_space_path_spec(task, lula.CompositePathSpec.TransitionMode.FREE)
        try:
            trajectory = self.generator.compute_task_space_trajectory_from_path_spec(path, self.ee_frame)
        except Exception as e:  # Lula raises for a path it cannot follow
            print(f"Lift: {e}", flush=True)
            return []
        if trajectory is None:
            return []
        lifted = ArticulationTrajectory(articulation, trajectory, PHYSICS_DT)
        # get_action_sequence stops up to a step before the end, still moving (up to 90°/s): the
        # end itself, at rest, last
        return lifted.get_action_sequence() + [lifted.get_action_at_time(trajectory.end_time)]


class Stopped(Exception):
    """Isaac Sim is closing (the page's stop: SIGINT) - the episode ends unfinished."""


@dataclass
class Episode:
    obj: str
    trajectory: int
    success: bool
    reason: str
    lift: float
    steps: int
    file: Optional[str] = None
    meta: dict = field(default_factory=dict)


class Recorder:
    """Episodes in a built scene (demo_setup.build): `cameras` the scene cameras it records with
    (scene_camera.SceneCamera, the first one the episode's main camera), `bodies` the objects by
    name, `spec` the demo's robot (robot_specs.py), `home` its start joints, `base` its base frame."""

    def __init__(self, world, robot, cameras, bodies, spec, home, base: BaseFrame, args,
                 preview_dir: Optional[str] = None, is_running: Callable[[], bool] = lambda: True):
        self.world = world
        # simulation_app.is_running: false once Kit closes - physics is then gone without an
        # exception, and the next step raises Stopped.
        self.is_running = is_running
        self.robot = robot
        self.cameras = list(cameras)
        self.bodies = bodies
        self.spec = spec
        # As graspsim has it for the setup: its gripper (and TCP) turned as the setup mounts it, its
        # fingers (and the TCP between them) as long as the setup has them
        self.graspsim = GRASPSIM_SPECS[spec.name]
        if args.setup is not None:
            self.graspsim = self.graspsim.with_gripper_yaw(args.setup.gripper_yaw).with_fingers(
                args.setup.finger_extension)
        self.kinematics = Kinematics(self.graspsim, spec)
        self.base = base
        self.args = args
        self.preview_dir = preview_dir
        self.stride = demo_plan.stride(args.record_hz)

        self.num_arm = self.graspsim.num_arm_joints
        self.joint_names = list(robot.dof_names)
        if self.joint_names[: self.num_arm] != list(spec.joint_names[: self.num_arm]):
            raise RuntimeError(f"Gelenke {self.joint_names} passen nicht zu graspsims {spec.joint_names}")
        self.arm = np.arange(self.num_arm)
        self.fingers = np.array([robot.get_dof_index(n) for n in self.graspsim.finger_joint_names])
        self.home = np.asarray(home, dtype=float)
        self.open = self.home[self.fingers]
        self.closed = np.asarray(self.graspsim.finger_closed_positions, dtype=float)
        # Where the scene puts the objects: each episode starts from there
        self.initial = {name: body.get_world_pose() for name, body in bodies.items()}
        self._step_index = 0
        self._next_preview = 0.0

        # The episodes' ROS side: poses in the driver's base (to_ros), the frames that stay and
        # where the cameras' images go
        ros = spec.ros
        self.to_ros = np.linalg.inv(self.kinematics.frame(ros.base, self.home))
        self.joint_order = [self.joint_names.index(name) for name in ros.joints]
        self.open_width = spec.gripper_width_zero + float(np.sum(self.open))
        topics = real_camera.ros_topics(self.cameras)
        self.camera_topics = [
            demo_dataset.CameraTopic(camera.name, topics[camera.name],
                                     f"{os.path.basename(topics[camera.name])}_color_optical_frame",
                                     tuple(camera.camera.get_resolution()), camera.intrinsics())
            for camera in self.cameras
        ]
        self.static = [*self.kinematics.static(self.home),
                       *(self._mounted(camera, topic.frame_id)
                         for camera, topic in zip(self.cameras, self.camera_topics))]

    def _mounted(self, camera, frame_id: str) -> demo_dataset.Transform:
        """Where a camera is: on the hand by its hand-eye calibration, else where it stands."""
        if camera.mount:
            hand_eye = camera.real.hand_eye
            return self.spec.flange, frame_id, demo_dataset.matrix(hand_eye.position, hand_eye.orientation_wxyz())
        pose = self.base.pose(*camera.world_pose())
        return self.spec.ros.base, frame_id, self.to_ros @ demo_dataset.matrix(pose[:3], pose[3:])

    # ------------------------------------------------------------------
    # One step
    # ------------------------------------------------------------------

    def _finger_action(self, closed: bool, squeeze: bool) -> ArticulationAction:
        if not closed:
            return ArticulationAction(
                joint_positions=self.open, joint_velocities=np.zeros(len(self.fingers)),
                joint_indices=self.fingers,
            )
        speed = self.graspsim.finger_squeeze_velocity if squeeze else self.graspsim.finger_close_velocity
        return ArticulationAction(
            joint_positions=self.closed, joint_velocities=np.full(len(self.fingers), speed),
            joint_indices=self.fingers,
        )

    def _step(self, arm_target, arm_velocity=None, closed=False, squeeze=False, writer=None, target=None):
        """One physics step towards `arm_target`; without `arm_velocity` the arm is to stand still
        there (velocity target 0)."""
        if not self.is_running() or self.world.is_stopped():
            raise Stopped()
        arm_target = np.asarray(arm_target, dtype=float)
        # A drive keeps its velocity target until it gets another: the lift's last one, left
        # standing, held the arm damping/stiffness × it (0.1 s with the UR5e's) beyond its target -
        # up to 9° and 6 cm higher than lifted
        arm_velocity = np.zeros(self.num_arm) if arm_velocity is None else np.asarray(arm_velocity, dtype=float)
        if writer is not None:
            if self._step_index % self.stride == 0:
                self._see(writer, target)
            self._log(writer, target, arm_target, closed)
        self.robot.apply_action(ArticulationAction(
            joint_positions=arm_target, joint_velocities=arm_velocity, joint_indices=self.arm,
        ))
        self.robot.apply_action(self._finger_action(closed, squeeze))
        render = (self._step_index + 1) % self.stride == 0
        self.world.step(render=render)
        if render:
            self._render()
        self._step_index += 1

    def _render(self) -> None:
        """The cameras' frames of the state now. A render delivers the frame of the render before
        (measured: a moved object shows one render later), so a second one without a physics
        step - world.render() leaves time and physics as they are."""
        self.world.render()

    def _log(self, writer, target, arm_target: np.ndarray, closed: bool) -> None:
        """The state before this step's target is applied, and the target."""
        joints = self.robot.get_joint_positions()
        velocities = self.robot.get_joint_velocities()
        if joints is None or velocities is None:
            # The physics view is gone: Kit is closing.
            raise Stopped()
        object_pose = self.base.pose(*target.get_world_pose())
        writer.state(self._step_index * PHYSICS_DT, demo_dataset.State(
            joint_positions=joints[self.joint_order],
            joint_velocities=velocities[self.joint_order],
            links=self.kinematics.links(joints),
            tcp=self.to_ros @ self.kinematics.tool(joints),
            finger_positions=joints[self.fingers],
            finger_velocities=velocities[self.fingers],
            gripper_width=self.spec.gripper_width_zero + float(np.sum(joints[self.fingers])),
            object_pose=self.to_ros @ demo_dataset.matrix(object_pose[:3], object_pose[3:]),
            joint_target=arm_target[self.joint_order],
            tcp_target=self.to_ros @ self.kinematics.tool(arm_target),
            closed=closed,
        ))

    def _see(self, writer, target) -> None:
        """What each camera sees of the state before this step."""
        images = []
        for camera in self.cameras:
            frame = camera.grab(target.prim_path)
            if frame is None:
                raise RuntimeError(f"Die Kamera {camera.name} liefert kein Bild.")
            images.append(demo_dataset.CameraFrame(camera.name, *frame))
        writer.images(self._step_index * PHYSICS_DT, images)
        if self.preview_dir and time.monotonic() >= self._next_preview:
            self._next_preview = time.monotonic() + PREVIEW_INTERVAL_S
            for camera in self.cameras:
                camera.export_preview(self.preview_dir)

    # ------------------------------------------------------------------
    # An episode
    # ------------------------------------------------------------------

    def _reset(self, start_arm: np.ndarray) -> None:
        if not self.is_running():
            raise Stopped()
        for name, body in self.bodies.items():
            position, orientation = self.initial[name]
            body.set_world_pose(position, orientation)
            body.set_linear_velocity(np.zeros(3))
            body.set_angular_velocity(np.zeros(3))
        joints = self.home.copy()
        joints[self.arm] = start_arm
        self.robot.set_joint_positions(joints)
        self.robot.set_joint_velocities(np.zeros_like(joints))
        self.robot.apply_action(ArticulationAction(joint_positions=joints))
        for _ in range(RESET_STEPS):
            self.world.step(render=True)
        self._render()
        self._step_index = 0

    def run(self, obj_name: str, trajectory: int, waypoints: List[dict], directory: str,
            meta: dict) -> Episode:
        """One episode of the grasp whose trajectory are `waypoints` (graspsim's actions as dicts),
        written into `directory` if it succeeds."""
        target = self.bodies[obj_name]
        positions = np.array([w["joint_positions"] for w in waypoints], dtype=float)
        if positions.shape[1] != len(self.joint_names):
            raise RuntimeError(
                f"Trajektorie mit {positions.shape[1]} Gelenken, der Roboter hat {len(self.joint_names)}")
        arm_path = positions[:, : self.num_arm]
        # The velocity the positions move at, one waypoint per physics step - not cuRobo's, which
        # are for its 0.01 s between waypoints (graspsim's SimViewer._played_action): with those
        # the arm ran ahead of its positions and swung back past the grasp pose at the end.
        arm_velocities = (np.gradient(arm_path, PHYSICS_DT, axis=0) if len(arm_path) > 1
                          else np.zeros_like(arm_path))

        self._reset(arm_path[0])
        writer = demo_dataset.EpisodeWriter(
            directory, self.camera_topics, self.spec.ros.base, self.spec.ros.joints,
            self.graspsim.finger_joint_names, self.static, self.open_width)
        try:
            for arm_target, arm_velocity in zip(arm_path, arm_velocities):
                self._step(arm_target, arm_velocity, writer=writer, target=target)
            last = arm_path[-1]
            for i in range(SETTLE_MAX_STEPS):
                reached = np.max(np.abs(self.robot.get_joint_positions()[self.arm] - last)) < SETTLE_TOLERANCE
                if reached and i >= SETTLE_MIN_STEPS:
                    break
                self._step(last, writer=writer, target=target)
            # How far the approach pushed the object, before the fingers touch it on purpose
            pushed = float(np.linalg.norm(target.get_world_pose()[0] - self.initial[obj_name][0]))
            for _ in range(CLOSE_STEPS):
                self._step(last, closed=True, writer=writer, target=target)
            closed_width = self.spec.gripper_width_zero + float(np.sum(self.robot.get_joint_positions()[self.fingers]))

            start_z = float(self.initial[obj_name][0][2])
            lift = self.kinematics.lift(self.robot, self.robot.get_joint_positions(), self.args.lift_height)
            if not lift:
                writer.discard()
                return Episode(obj_name, trajectory, False, "keine Hebebahn (Lula)", 0.0, writer.steps)
            for action in lift:
                last = action.joint_positions
                self._step(last, action.joint_velocities, closed=True, squeeze=True, writer=writer, target=target)
            for _ in range(HOLD_STEPS):
                self._step(last, closed=True, squeeze=True, writer=writer, target=target)

            rise = float(target.get_world_pose()[0][2]) - start_z
            others = max(
                (float(np.linalg.norm(body.get_world_pose()[0] - self.initial[name][0]))
                 for name, body in self.bodies.items() if name != obj_name),
                default=0.0,
            )
            success = rise >= MIN_LIFT_FRACTION * self.args.lift_height
            reason = "" if success else (
                f"Objekt nur {rise * 100:.1f} cm gehoben (Greifer nach dem Schließen "
                f"{closed_width * 1000:.0f} mm offen, Objekt beim Anfahren {pushed * 100:.1f} cm verschoben)"
            )
            meta = {
                **meta,
                "success": success,
                "lift": round(rise, 4),
                "pushed_on_approach": round(pushed, 4),
                "gripper_width_closed": round(closed_width, 4),
                "others_moved": round(others, 4),
                "steps": writer.steps,
                "physics_steps": self._step_index,
                "duration": round(self._step_index * PHYSICS_DT, 3),
            }
            if not success:
                writer.discard()
                return Episode(obj_name, trajectory, False, reason, rise, writer.steps, meta=meta)
            grasp = demo_dataset.grasp_info(
                meta, self.to_ros @ self.kinematics.frame(self.spec.flange, arm_path[-1]),
                self.graspsim.tcp_offset, self.graspsim.tcp_yaw)
            writer.save(grasp, meta)
            return Episode(obj_name, trajectory, True, "", rise, writer.steps, writer.name, meta)
        except BaseException:
            writer.discard()
            raise

    def describe(self) -> Dict[str, object]:
        """What every episode of this robot shares (for its meta)."""
        return {
            "joint_names": self.joint_names,
            "arm_joint_names": self.joint_names[: self.num_arm],
            "finger_joint_names": list(self.graspsim.finger_joint_names),
            "tcp_offset": list(self.graspsim.tcp_offset),
            # The TCP turned about the ee frame's z [deg] (setups.Setup.finger_axis x: 90)
            "tcp_yaw": self.graspsim.tcp_yaw,
            # The Hand-E's fingers that much longer [mm] (setups.Setup.finger_extension), the TCP
            # between them with them
            "finger_extension": self.graspsim.finger_extension,
            "tcp_frame": self.graspsim.ee_frame,
            # The gap between the fingertips: this plus the finger joints [m]
            "gripper_width_zero": self.spec.gripper_width_zero,
            # The bag's frames: the one the simulation's poses are relative to, the messages' one
            "ros": {"root": self.spec.ros.root, "base": self.spec.ros.base},
            "physics_dt": PHYSICS_DT,
            "record_hz": self.args.record_hz,
            "lift_height": self.args.lift_height,
            "base": {"position": self.base.position.round(6).tolist(),
                     "orientation": rot_matrix_to_quat(self.base.rotation).round(6).tolist()},
            # The first one is the main camera
            "cameras": [{**camera.info(), "topic": topic.topic, "frame_id": topic.frame_id}
                        for camera, topic in zip(self.cameras, self.camera_topics)],
            "steps": {"settle_max": SETTLE_MAX_STEPS, "close": CLOSE_STEPS, "hold": HOLD_STEPS},
        }
