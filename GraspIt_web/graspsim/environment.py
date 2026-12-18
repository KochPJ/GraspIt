from __future__ import annotations

import logging
from enum import Enum
from typing import List, Optional, Sequence, Tuple, Union

import numpy as np
import torch
from omni.isaac.core.articulations import Articulation
from omni.isaac.core.prims.xform_prim import XFormPrim
from omni.isaac.core.utils.prims import delete_prim
from omni.isaac.core.robots import Robot
from pxr import Usd

from scene import Scene

logger = logging.getLogger(__name__)


class Environment(XFormPrim):
    """Simulation environment that bundles a :class:`Scene`, a :class:`Robot`,
    and its :class:`Articulation` under a shared USD XForm prim.
    """

    class State(Enum):
        """Top-level lifecycle states of the environment."""

        IDLE = "idle"
        FINISHED = "finished"
        TERMINATED = "terminated"
        RUNNING = "running"

        @classmethod
        def get_index(cls, state: Environment.State) -> int:
            """Returns the zero-based index of *state* within the enum."""
            return list(cls).index(state)

    # TODO: Move RobotState into a dedicated Robot class.
    class RobotState(Enum):
        """Operational states of the robot within the environment."""

        MOVING_TO_TARGET = "moving_to_target"
        CLOSE = "close"
        # One of the test set's tests (test_sets.py), the environment's test_index
        TESTING = "testing"
        IDLE = "idle"
        FINISHED = "finished"
        COLLISION = "collision"

        @classmethod
        def get_index(cls, state: Environment.RobotState) -> int:
            """Returns the zero-based index of *state* within the enum."""
            return list(cls).index(state)

    # ------------------------------------------------------------------
    # Constructor
    # ------------------------------------------------------------------

    def __init__(
        self,
        prim_path: str,
        name: str,
        scene: Scene,
        robot: Robot,
        robot_articulation: Articulation,
        position: Optional[Union[np.ndarray, torch.Tensor]] = None,
        orientation: Optional[Union[np.ndarray, torch.Tensor]] = None,
    ) -> None:
        """
        Args:
            prim_path:          USD stage path under which the prim is created.
            name:               Unique name for this environment instance.
            scene:              The :class:`Scene` managed by this environment.
            robot:              The :class:`Robot` (Franka, UR5e, ...) of this environment.
            robot_articulation: :class:`Articulation` representing the robot's
                                kinematic tree.
            position:           Optional world position ``[x, y, z]``.
            orientation:        Optional world orientation as quaternion ``[w, x, y, z]``.
        """
        super().__init__(
            prim_path=prim_path,
            name=name,
            position=position,
            orientation=orientation,
        )

        self.scene: Scene = scene
        self.robot: Robot = robot
        self.articulation: Articulation = robot_articulation

        self._grasp_pose_idx: Optional[int] = None
        self._state: Environment.State = Environment.State.IDLE
        self._robot_state: Environment.RobotState = Environment.RobotState.IDLE
        # While TESTING: which of the test set's tests (0: the lift)
        self.test_index: Optional[int] = None

    # ------------------------------------------------------------------
    # Environment state
    # ------------------------------------------------------------------

    def get_env_state(self) -> Environment.State:
        """Returns the current environment state."""
        return self._state

    def set_env_state(self, state: Environment.State) -> None:
        """Sets the environment state.

        Args:
            state: New environment state.

        Raises:
            TypeError: If *state* is not an :class:`Environment.State` instance.
        """
        if not isinstance(state, Environment.State):
            raise TypeError(
                f"Invalid type '{type(state).__name__}'. "
                "'state' must be of type Environment.State."
            )
        self._state = state

    # ------------------------------------------------------------------
    # Robot state
    # ------------------------------------------------------------------

    def get_robot_state(self) -> Environment.RobotState:
        """Returns the current robot state."""
        return self._robot_state

    def set_robot_state(self, state: Environment.RobotState) -> None:
        """Sets the robot state.

        Args:
            state: New robot state.

        Raises:
            TypeError: If *state* is not an :class:`Environment.RobotState` instance.
        """
        if not isinstance(state, Environment.RobotState):
            raise TypeError(
                f"Invalid type '{type(state).__name__}'. "
                "'state' must be of type Environment.RobotState."
            )
        self._robot_state = state

    # ------------------------------------------------------------------
    # Grasp pose index
    # ------------------------------------------------------------------

    def get_grasp_pose_idx(self) -> Optional[int]:
        """Returns the active grasp pose index, or ``None`` if not set."""
        return self._grasp_pose_idx

    def set_grasp_pose_idx(self, idx: int) -> None:
        """Sets the active grasp pose index.

        Args:
            idx: Zero-based index into the grasp pose sequence.
        """
        self._grasp_pose_idx = idx

    # ------------------------------------------------------------------
    # Pose helpers – delegate to XFormPrim
    # ------------------------------------------------------------------

    def get_world_pose(self) -> Tuple[np.ndarray, np.ndarray]:
        """Returns the ``(position, orientation)`` tuple in world space."""
        return super().get_world_pose()

    def get_local_pose(self) -> Tuple[np.ndarray, np.ndarray]:
        """Returns the ``(translation, orientation)`` tuple in local space."""
        return super().get_local_pose()

    def set_world_pose(
        self,
        position: Optional[Sequence[float]] = None,
        orientation: Optional[Sequence[float]] = None,
    ) -> None:
        """Sets the prim pose in world space.

        Args:
            position:    World position ``[x, y, z]``.
            orientation: World orientation as quaternion ``[w, x, y, z]``.
        """
        super().set_world_pose(position=position, orientation=orientation)

    def set_local_pose(
        self,
        translation: Optional[Sequence[float]] = None,
        orientation: Optional[Sequence[float]] = None,
    ) -> None:
        """Sets the prim pose in local space.

        Args:
            translation: Local translation ``[x, y, z]``.
            orientation: Local orientation as quaternion ``[w, x, y, z]``.
        """
        super().set_local_pose(translation=translation, orientation=orientation)

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def initialize(self, physics_sim_view=None) -> None:
        """Initializes the environment together with its scene, robot, and articulation.

        Args:
            physics_sim_view: Optional physics simulation view forwarded to all
                              sub-components.
        """
        super().initialize(physics_sim_view)
        self.scene.initialize(physics_sim_view)
        self.robot.initialize(physics_sim_view)
        self.articulation.initialize(physics_sim_view)

    def delete(self) -> None:
        """Removes the scene, robot prim, and environment prim from the stage."""
        self.scene.delete()
        delete_prim(self.robot.prim_path)
        delete_prim(self.prim_path)

    # ------------------------------------------------------------------
    # Scene helpers
    # ------------------------------------------------------------------

    def activate_scene_permeability(self) -> None:
        """Enables collision permeability for the managed scene."""
        self.scene.activate_scene_permeability()

    def deactivate_scene_permeability(self) -> None:
        """Disables collision permeability for the managed scene."""
        self.scene.deactivate_scene_permeability()

    def is_scene_permeable(self) -> bool:
        """Returns ``True`` if the scene is currently permeable."""
        return self.scene.is_permeable()

    def shift_scene(
        self,
        offset: Optional[np.ndarray] = None,
        obj_idx: Optional[List[int]] = None,
    ) -> None:
        """Translates scene objects by *offset*.

        Args:
            offset:  Translation vector applied to the selected objects.
            obj_idx: Indices of the objects to shift; ``None`` shifts all objects.
        """
        self.scene.shift(offset=offset, obj_idx=obj_idx)

    def delete_scene(self) -> None:
        """Deletes the entire content of the managed scene."""
        self.scene.delete()

    # ------------------------------------------------------------------
    # Properties
    # ------------------------------------------------------------------

    @property
    def prim(self) -> Usd.Prim:
        """The underlying :class:`Usd.Prim` of this environment."""
        return super().prim


# ---------------------------------------------------------------------------
# TODO: Extract into a dedicated manager / controller class.
# ---------------------------------------------------------------------------


class EnvironmentScheduler:
    """Schedules grasp-pose evaluation across a pool of :class:`Environment`
    instances and automatically advances through objects and their poses.

    Args:
        envs:     Ordered pool of available environments for parallel evaluation.
        start_id: Object index at which scheduling begins (default: ``0``).
    """

    def __init__(self, envs: List[Environment], start_id: int = 0) -> None:
        self.envs: List[Environment] = envs
        self.initial_pose = envs[0].scene.get_init_pose()
        self.states: List[int] = list(range(len(envs)))
        # The next grasp pose to hand out: the environments start with 0 .. len(envs) - 1
        self.next_state: int = len(envs)

        self._n_grasp: Optional[List[int]] = None
        self.obj_id: int = start_id
        self._current_obj_finished: bool = True
        self._last_grasp_index: Optional[int] = None

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def step(self) -> Tuple[int, List[int], bool]:
        """Advances the scheduler by one evaluation step.

        Each active environment is inspected. If an environment has completed
        its current grasp pose, it receives the next unprocessed index. Once
        all poses for the current object are exhausted, the scheduler
        automatically moves to the next object.

        Returns:
            Tuple ``(obj_id, states, finished)``, where *finished* is ``True``
            when all objects and their grasp poses have been evaluated.
        """
        self._current_obj_finished = True
        active_count = min(self._n_grasp[self.obj_id], len(self.envs))

        for i in range(active_count):
            env_state = self.envs[i].get_env_state()
            last_grasp_reached = self.last_grasp_reached()

            if env_state == Environment.State.FINISHED and not last_grasp_reached:
                self.states[i] = self.next_state
                logger.debug(
                    "Environment %d: assigned grasp-pose state %d.", i, self.states[i]
                )
                self.next_state += 1
                if self.last_grasp_reached():
                    self._last_grasp_index = i
            elif (
                env_state in (Environment.State.RUNNING, Environment.State.IDLE)
                or not last_grasp_reached
            ):
                self._current_obj_finished = False

        if self._current_obj_finished:
            self._advance_obj_id()

        return self.obj_id, self.states, self._finished()

    def reset(self) -> List[int]:
        """Resets the scheduler state for the current object.

        Returns:
            Freshly initialised state list.
        """
        active_count = min(self._n_grasp[self.obj_id], len(self.envs))
        self.states = list(range(active_count))
        self.next_state = len(self.envs)
        self._current_obj_finished = False
        self._last_grasp_index = None
        return self.states

    def set_num_grasps(self, n_grasps: List[int]) -> None:
        """Sets the number of grasp poses per object.

        Args:
            n_grasps: List where ``n_grasps[i]`` is the number of grasp poses
                      for object *i*.
        """
        self._n_grasp = n_grasps

    def current_obj_finished(self) -> bool:
        """Returns ``True`` if all grasp poses of the current object have been evaluated."""
        return self._current_obj_finished

    def last_grasp_reached(self) -> bool:
        """Returns ``True`` if ``next_state`` has reached or exceeded the total
        number of grasp poses for the current object."""
        return self.next_state >= self._n_grasp[self.obj_id]

    def get_last_grasp_index(self) -> Optional[int]:
        """Returns the environment index that processed the last grasp pose,
        or ``None`` if not yet reached."""
        return self._last_grasp_index

    # ------------------------------------------------------------------
    # Private helpers
    # ------------------------------------------------------------------

    def _advance_obj_id(self) -> None:
        """Increments ``obj_id`` to the next object that has at least one grasp pose.

        If no further such object exists, ``obj_id`` is clamped to the last
        valid index (completion is signalled via :meth:`_finished`).
        """
        while True:
            self.obj_id += 1
            if self.obj_id >= len(self._n_grasp):
                self.obj_id = len(self._n_grasp) - 1
                break
            if self._n_grasp[self.obj_id] != 0:
                self.reset()
                break

    def _finished(self) -> bool:
        """Returns ``True`` if the last object has been fully processed."""
        return self._current_obj_finished and self.obj_id == len(self._n_grasp) - 1