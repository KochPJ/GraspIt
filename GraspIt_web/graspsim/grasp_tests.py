"""The tests a grasp is put through after closing, as a test set has them (test_sets.py): for each
environment and test a TestRun, which the viewer steps once per physics step until it is DONE or
FAILED (viewer.py: _execute_tests).

- lift, linear: Lula's time-optimal trajectory through waypoints PATH_STEP apart, slowed down by
  the test's speed (controller.path_trajectory) - for the standard set the very waypoints graspsim
  always had.
- rotate, shake: the TCP's pose for every physics step - a sine faded in and out over half a
  period - and Lula's IK for each (controller.pose_trajectory).
- hold: the arm's joints held where the test starts.
- pendulum: one joint at a constant speed between two turning points, velocity controlled
  (controller.pendulum_forward), PENDULUM_LIMIT_MARGIN inside the joint's own range.

A test starts where the one before ended: at the joint targets it ended with (lift, linear, hold,
rotate, shake) - so that lift then linear go on as one motion, as they always did - or, after the
pendulum, where the arm is.
"""

from __future__ import annotations

import math
from typing import Callable, List, Optional

import numpy as np

from omni.isaac.core.utils.types import ArticulationAction

from constants import MAX_PENDULUM_TIME, PATH_STEP, PENDULUM_LIMIT_MARGIN, PHYSICS_DT

RUNNING, DONE, FAILED = "running", "done", "failed"

_AXES = {"x": 0, "y": 1, "z": 2}


def fit_range(span: tuple, bounds: tuple) -> tuple:
    """`span` (low, high) moved into `bounds` (low, high) as a whole - as long as it is, unless
    it is longer than the bounds: then the bounds."""
    low, high = span
    lower, upper = bounds
    if high - low >= upper - lower:
        return (lower, upper)
    shift = max(0.0, lower - low) - max(0.0, high - upper)
    return (low + shift, high + shift)


def direction(key: str, frame: str, base_rotation: np.ndarray, tcp_in_base: np.ndarray) -> np.ndarray:
    """A test's direction ("+x" ... "-z") as a unit vector in the robot's base frame. In the
    world frame the table's axes; in the robot frame +x is horizontal from the base towards the
    TCP (`tcp_in_base`: where the test starts), +y left of that, +z up."""
    sign = -1.0 if key[0] == "-" else 1.0
    axis = _AXES[key[1]]
    if frame == "robot":
        towards = base_rotation @ np.asarray(tcp_in_base, dtype=float)
        x = np.array([towards[0], towards[1], 0.0])
        if np.linalg.norm(x) < 1e-6:
            x = base_rotation @ np.array([1.0, 0.0, 0.0])
            x[2] = 0.0
        x /= np.linalg.norm(x)
        z = np.array([0.0, 0.0, 1.0])
        world = (x, np.cross(z, x), z)[axis] * sign
    else:
        world = np.eye(3)[axis] * sign
    return base_rotation.T @ world


def sine(frequency: float, cycles: int) -> np.ndarray:
    """sin(2 pi f t) for every physics step of `cycles` periods, faded in and out with a raised
    cosine over half a period at either end - from rest to rest."""
    duration = cycles / frequency
    t = np.arange(int(round(duration / PHYSICS_DT)) + 1) * PHYSICS_DT
    fade = min(0.5 / frequency, duration / 2)
    weight = np.ones_like(t)
    rising = t < fade
    weight[rising] = 0.5 * (1 - np.cos(np.pi * t[rising] / fade))
    falling = t > duration - fade
    weight[falling] = 0.5 * (1 - np.cos(np.pi * (duration - t[falling]) / fade))
    return np.sin(2 * np.pi * frequency * t) * weight


def _rotation(axis: np.ndarray, angle: float) -> np.ndarray:
    """Rotation matrix about the unit vector `axis` by `angle` [rad] (Rodrigues)."""
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


class TestRun:
    """One test in one environment: step() once per physics step."""

    #: Where the arm's joint targets are when it ended (arm joints, or None: where the arm is)
    end_positions: Optional[np.ndarray] = None
    #: Why it failed, for the log
    reason: str = ""

    def step(self) -> str:
        raise NotImplementedError


class ActionRun(TestRun):
    """Joint targets, one per physics step (lift, linear, hold, rotate, shake)."""

    def __init__(self, actions: List[ArticulationAction], apply: Callable[[ArticulationAction], None]) -> None:
        self.actions = actions
        self.apply = apply
        self.index = 0
        self.end_positions = np.asarray(actions[-1].joint_positions, dtype=float)

    def step(self) -> str:
        if self.index >= len(self.actions):
            return DONE
        self.apply(self.actions[self.index])
        self.index += 1
        return RUNNING


class PendulumRun(TestRun):
    """One joint between two turning points at a constant speed, velocity controlled - its
    `periods` times there and back."""

    def __init__(self, test: dict, robot: str, env, controller, apply) -> None:
        self.env = env
        self.controller = controller
        self.apply = apply
        settings = test["robots"][robot]
        self.joint = settings["joint"]
        self.index = env.articulation.get_dof_index(self.joint)
        self.speed = math.radians(test["speed"])
        self.periods = test["periods"]
        amplitude = math.radians(test["amplitude"])
        center = settings["center"]
        position = float(env.articulation.get_joint_positions()[self.index])
        center = position if center is None else math.radians(center)
        dof = env.articulation.dof_properties
        self.limits = fit_range(
            (center - amplitude / 2, center + amplitude / 2),
            (float(dof["lower"][self.index]) + PENDULUM_LIMIT_MARGIN,
             float(dof["upper"][self.index]) - PENDULUM_LIMIT_MARGIN),
        )
        # To the first turning point and `periods` times there and back
        swing = self.limits[1] - self.limits[0]
        self.timeout = max(MAX_PENDULUM_TIME, 1.5 * (swing * (2 * self.periods + 1)) / self.speed)
        self.done_periods = 0
        self.steps = 0
        self.reached_max = False
        self.reached_min = False

    def step(self) -> str:
        if self.steps * PHYSICS_DT >= self.timeout:
            self.reason = (f"pendulum test not done after {self.timeout:.0f} s "
                           f"(limits {np.round(self.limits, 3).tolist()})")
            return FAILED
        self.steps += 1
        articulation = self.env.articulation
        action, period_complete, self.reached_max, self.reached_min = self.controller.pendulum_forward(
            self.env.robot.get_articulation_controller(),
            articulation.get_joint_positions(),
            articulation.get_joint_velocities(),
            self.reached_max,
            self.reached_min,
            self.limits,
            self.index,
            self.speed,
        )
        self.done_periods += period_complete
        self.apply(action)
        if self.done_periods < self.periods:
            return RUNNING
        # The joint held where it is: a test after this one starts from there.
        self.env.robot.get_articulation_controller().switch_dof_control_mode(dof_index=self.index, mode="position")
        position = float(articulation.get_joint_positions()[self.index])
        self.env.articulation.apply_action(ArticulationAction(
            joint_positions=np.array([position]), joint_velocities=np.zeros(1), joint_indices=np.array([self.index])))
        return DONE


def _steps(vector: np.ndarray, distance: float) -> List[np.ndarray]:
    """`distance` along the unit `vector` in waypoints PATH_STEP apart (as many as fit, at least one)."""
    if distance <= 0:
        return []
    count = max(1, int(round(distance / PATH_STEP)))
    return [vector * distance / count] * count


def start(test: dict, robot: str, env, controller, start_positions: np.ndarray, apply) -> Optional[TestRun]:
    """The run of `test` in `env`, the arm starting from `start_positions` (its joints); None if
    no motion could be found for it (Lula, IK)."""
    kind = test["type"]
    articulation = env.articulation
    start_positions = np.asarray(start_positions, dtype=float)[: controller._n_arm_joints]
    base_rotation = controller.base_rotation
    tcp, rotation = controller.tcp(start_positions)

    if kind == "pendulum":
        return PendulumRun(test, robot, env, controller, apply)

    if kind == "lift":
        up = base_rotation.T @ np.array([0.0, 0.0, 1.0])
        steps = _steps(up, test["height"])
        shift = direction(test["shift_direction"], test["frame"], base_rotation, tcp)
        steps += _steps(shift, test["shift_distance"])
        actions = controller.path_trajectory(articulation, start_positions, steps, test["speed"])

    elif kind == "linear":
        along = direction(test["direction"], test["frame"], base_rotation, tcp)
        amplitude = test["amplitude"]
        count = max(1, int(round(amplitude / PATH_STEP)))
        # To +amplitude, then cycles times to -amplitude and back (the standard: 0 -> +0.2 -> -0.2 -> +0.2)
        steps = [along * amplitude / count] * count
        for _ in range(test["cycles"]):
            steps += [-along * 2 * amplitude / count] * count
            steps += [along * 2 * amplitude / count] * count
        actions = controller.path_trajectory(articulation, start_positions, steps, test["speed"])

    elif kind == "hold":
        indices = np.array([articulation.get_dof_index(n) for n in controller._kinematics_solver.get_joint_names()])
        count = max(1, int(round(test["duration"] / PHYSICS_DT)))
        held = ArticulationAction(joint_positions=start_positions, joint_velocities=np.zeros_like(start_positions),
                                  joint_indices=indices)
        actions = [held] * count

    elif kind in ("shake", "rotate"):
        profile = sine(test["frequency"], test["cycles"])
        poses = []
        # Lula moves the ee frame: each TCP pose as the ee frame's (controller.ee_pose)
        if kind == "shake":
            along = direction(test["direction"], test["frame"], base_rotation, tcp)
            for s in profile:
                poses.append(controller.ee_pose(tcp + along * test["amplitude"] * s, rotation))
        else:
            axis = rotation[:, _AXES[test["axis"]]]
            for s in profile:
                poses.append(controller.ee_pose(tcp, _rotation(axis, math.radians(test["angle"]) * s) @ rotation))
        actions = controller.pose_trajectory(articulation, start_positions, poses)

    else:
        raise ValueError(f"Unbekannte Testart {kind}")

    if not actions:
        return None
    return ActionRun(actions, apply)
