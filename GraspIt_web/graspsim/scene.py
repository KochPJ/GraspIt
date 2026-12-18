from __future__ import annotations

import logging
import os
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple, Union

import h5py
import numpy as np
import torch
from curobo.types.base import TensorDeviceType
from curobo.types.math import Pose
from omni.isaac.core.prims.xform_prim import XFormPrim
from omni.isaac.core.utils.prims import create_prim, define_prim, delete_prim

import grasp_files
# Under another name: from_dict's parameter mesh_detail would hide it
import mesh_detail as mesh_details
from geometry import DynamicObject
from matrix import T_Matrix

logger = logging.getLogger(__name__)


@dataclass
class Scene(XFormPrim):
    """Simulation scene containing objects, a table, and pre-computed grasp poses
    loaded from an HDF5 file.
    """

    prim_path: str = None
    name: str = None

    # Scene contents
    objects: Optional[List[DynamicObject]] = None
    table: Optional[DynamicObject] = None
    names: Optional[List[str]] = None

    grasp_path: Optional[str] = None
    work_path: Optional[str] = None

    position: Optional[Union[np.ndarray, torch.Tensor]] = None
    orientation: Optional[Union[np.ndarray, torch.Tensor]] = None
    # The objects loaded from their simplified copy (mesh_detail.py), by name
    simplified: List[str] = field(default_factory=list)

    # Private fields – excluded from __init__
    _grasps: List[Pose] = field(default=None, init=False, repr=False)
    # False for objects without grasps (their pose is a zero placeholder)
    _has_grasps: List[bool] = field(default=None, init=False, repr=False)
    _tensor_args: TensorDeviceType = field(default=None, init=False, repr=False)
    _scene_permeability: bool = field(default=False, init=False, repr=False)

    def __post_init__(self) -> None:
        """Initialises the XFormPrim parent, loads grasp poses from the HDF5 file,
        and sets up internal state.
        """
        super().__init__(
            prim_path=self.prim_path,
            name=self.name,
            position=self.position,
            orientation=self.orientation,
        )

        self._grasps = []
        self._has_grasps = []
        # On the run's GPU: CUDA sees that one alone (gpu.app_config)
        self._tensor_args = TensorDeviceType(device=torch.device("cuda", torch.cuda.current_device()))

        if self.grasp_path is not None:
            self._load_grasps()

    # ------------------------------------------------------------------
    # Private helpers
    # ------------------------------------------------------------------

    def _load_grasps(self) -> None:
        """Loads grasp poses for all named objects from the HDF5 file at
        :attr:`grasp_path` and appends them to :attr:`_grasps`.
        """
        with h5py.File(self.grasp_path, "r") as f:
            for name in self.names:
                grasps = np.array(f[name][()])
                positions: List[np.ndarray] = []
                rotations: List[np.ndarray] = []

                for g0, g1 in grasps:
                    t0, t1 = T_Matrix(g0), T_Matrix(g1)
                    positions.append(t0.get_translation())
                    positions.append(t1.get_translation())
                    rotations.append(t0.get_matrix())
                    rotations.append(t1.get_matrix())

                self._has_grasps.append(bool(positions))
                if not positions:
                    positions.append(np.zeros(3))
                    rotations.append(np.zeros((3, 3)))

                pose = Pose(
                    position=self._tensor_args.to_device(positions),
                    rotation=self._tensor_args.to_device(rotations),
                    name=name,
                    normalize_rotation=False,
                )
                self._grasps.append(pose)

    # ------------------------------------------------------------------
    # Factory
    # ------------------------------------------------------------------

    @staticmethod
    def from_dict(
        data_dict: Dict[str, Any],
        root_path: str = "/World/Workstation",
        scene_file: Optional[str] = None,
        robot: Optional[str] = None,
        finger_extension: int = 0,
        mesh_detail: str = mesh_details.FULL,
    ) -> Scene:
        """Creates a :class:`Scene` from a configuration dictionary and registers
        the corresponding USD prims on the stage.

        Args:
            data_dict:  Configuration dictionary containing ``"grasp_path"``,
                        one ``"table"`` entry, and one or more
                        ``"objectXXX"`` entries.
            root_path:  Base USD path under which the workstation prim is created.
            scene_file: The scene.yaml it was read from: where ``"grasp_path"`` is no file
                        (written under another path - another scenes directory, another
                        machine), the grasps.hdf5 next to it, where the sampler writes it.
            robot:      The run's robot: with a scene.yaml, its gripper's grasps beside it where
                        the scene has them (grasp_files.path_for: the UR5e's Hand-E's
                        grasps_hand_e.hdf5), else the ones above.
            finger_extension: The setup's fingers that much longer [mm] (fingers.py): their own
                        grasps first, where the scene has them.
            mesh_detail: SIMPLIFIED: each object from its simplified copy where it has one
                        (mesh_detail.py), the others from their full mesh. The table as it is.

        Returns:
            Fully configured :class:`Scene` instance.

        Raises:
            ValueError: If ``"grasp_path"`` is missing from *data_dict*.
            ValueError: If no objects are found in *data_dict*.
        """
        work_path = root_path + "_0"
        scene_path = "/scene"

        define_prim(work_path)
        create_prim(prim_path=work_path + scene_path)

        names: List[str] = []
        simplified: List[str] = []
        grasp_path: Optional[str] = None

        for key, value in data_dict.items():
            if key == "grasp_path":
                grasp_path = value

            elif "table" in key:
                file_path = value["file_path"]
                if file_path.endswith(".obj"):
                    file_path = file_path[:-4] + ".usd"

                create_prim(
                    prim_path=work_path + scene_path + "/table",
                    usd_path=file_path,
                    scale=value["scale"],
                )

            elif "object" in key:
                file_path = value["file_path"]
                if file_path.endswith(".obj"):
                    file_path = file_path[:-4] + ".usd"

                obj_name = value["name"]
                copy = mesh_details.simplified(file_path) if mesh_detail == mesh_details.SIMPLIFIED else None
                if copy is not None:
                    file_path = copy
                    simplified.append(obj_name)
                create_prim(
                    prim_path=work_path + scene_path + "/" + obj_name,
                    usd_path=file_path,
                    orientation=value["orientation"],
                    position=value["position"],
                    scale=value["scale"],
                )
                names.append(obj_name)

        if scene_file is not None:
            grasp_path = grasp_files.path_for(scene_file, robot, grasp_path, finger_extension)

        if grasp_path is None:
            raise ValueError('"grasp_path" is not defined in the configuration dictionary.')

        if not names:
            raise ValueError("No objects found in the configuration dictionary.")

        return Scene(
            names=names,
            simplified=simplified,
            grasp_path=grasp_path,
            work_path=work_path,
            prim_path=work_path + scene_path,
            name="scene",
        )

    # ------------------------------------------------------------------
    # Grasp access
    # ------------------------------------------------------------------

    def get_grasps(
        self,
        end_effector_offset: Optional[Union[list, np.ndarray]] = None,
    ) -> List[Pose]:
        """Returns the list of grasp poses, optionally shifted by an end-effector offset.

        Args:
            end_effector_offset: Translation applied to every grasp position.
                                 If ``None``, the raw poses are returned unchanged.

        Returns:
            List of :class:`Pose` objects, one per scene object.
        """
        if end_effector_offset is None:
            return self._grasps

        offset_tensor = self._tensor_args.to_device(end_effector_offset)
        grasps: List[Pose] = []
        logger.debug("Number of grasps per object:")
        print("Number of grasps per object:")
        for i, grasp in enumerate(self._grasps):
            logger.debug("  %d. shape=%s", i, grasp.position.shape)
            print("  %d. shape=%s", i, grasp.position.shape)
            grasps.append(
                Pose(
                    position=grasp.position.clone() + offset_tensor,
                    quaternion=grasp.quaternion.clone(),
                    batch=grasp.position.shape[0],
                    normalize_rotation=grasp.normalize_rotation,
                )
            )
        return grasps

    @property
    def num_objects(self) -> int:
        """Number of objects currently in the scene."""
        return len(self.names)

    def get_num_grasps(self) -> List[int]:
        """Returns the number of grasp poses for each object.

        Returns:
            List where entry *i* contains the grasp count for object *i*.
        """
        return [g.batch for g in self._grasps]

    def has_grasps(self) -> List[bool]:
        """Returns for each object whether real grasp poses exist (not only the placeholder)."""
        return list(self._has_grasps)

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def initialize(self, physics_sim_view=None) -> None:
        """Initialises the scene prim, table, and all objects in the physics simulation.

        Args:
            physics_sim_view: Optional physics simulation view passed to all
                              sub-components.
        """
        super().initialize(physics_sim_view)
        self.table.initialize(physics_sim_view)
        for obj in self.objects:
            obj.initialize(physics_sim_view)

    # ------------------------------------------------------------------
    # Permeability
    # ------------------------------------------------------------------

    def activate_scene_permeability(self) -> None:
        """Enables collisions and rigid-body physics for all objects and the table.

        After enabling collision, each object's world pose is reset to its current
        value to prevent artefacts carried over from the permeable state.
        """
        for obj in self.objects:
            if not obj.get_collision_enabled():
                obj.set_collision_enabled(True)
                # Reset world pose to avoid permeable-state artefacts.
                pos, ori = obj.get_world_pose()
                obj.set_world_pose(position=pos, orientation=ori)
                # enable_rigid_body_physics must be called after set_world_pose.
                obj.enable_rigid_body_physics()

        pos, ori = self.table.get_world_pose()
        self.table.set_collision_enabled(True)
        self.table.set_world_pose(position=pos, orientation=ori)
        self.table.enable_rigid_body_physics()

        self._scene_permeability = True

    def deactivate_scene_permeability(
        self, obj_idx: Optional[List[int]] = None
    ) -> None:
        """Disables collisions and rigid-body physics for selected objects and the table.

        Args:
            obj_idx: Indices of the objects to deactivate. If ``None``, all objects
                     are deactivated.
        """
        if obj_idx is None:
            obj_idx = list(range(self.num_objects))

        for i in obj_idx:
            obj = self.objects[i]
            obj.set_collision_enabled(False)
            obj.disable_rigid_body_physics()

        self.table.set_collision_enabled(False)
        self.table.disable_rigid_body_physics()

        self._scene_permeability = False

    def is_permeable(self) -> bool:
        """Returns ``True`` if the scene is currently in permeable state."""
        return self._scene_permeability

    # ------------------------------------------------------------------
    # Scene manipulation
    # ------------------------------------------------------------------

    def get_init_pose(self) -> List[Tuple[np.ndarray, np.ndarray]]:
        """Returns the initial local pose of each scene object.

        Returns:
            List of ``(translation, orientation)`` tuples.
        """
        return [obj.get_local_pose() for obj in self.objects]

    def shift(
        self,
        offset: Optional[np.ndarray] = None,
        obj_idx: Optional[List[int]] = None,
    ) -> None:
        """Translates the scene or selected objects by *offset*.

        If *obj_idx* is ``None`` the entire scene prim is moved; otherwise only
        the table and the specified objects are shifted individually.

        Args:
            offset:  Translation vector ``[x, y, z]``. Defaults to the zero vector.
            obj_idx: Indices of the objects to shift. ``None`` shifts the whole scene.
        """
        if offset is None:
            offset = np.zeros(3)

        if obj_idx is None:
            new_pos = self.get_world_pose()[0] + offset
            self.set_world_pose(new_pos)
            self.set_default_state(new_pos)
        else:
            table_new_pos = self.table.get_world_pose()[0] + offset
            self.table.set_world_pose(table_new_pos)
            self.table.set_default_state(table_new_pos)

            for i in obj_idx:
                obj = self.objects[i]
                new_pos = obj.get_world_pose()[0] + offset
                obj.set_world_pose(new_pos)
                obj.set_default_state(new_pos)

    def reset(self) -> None:
        """Resets the scene prim, table, and all objects to their default states."""
        self.post_reset()
        self.table.post_reset()
        for obj in self.objects:
            obj.post_reset()

    def delete(self) -> None:
        """Removes the table, all objects, and the scene prim from the USD stage."""
        delete_prim(self.table.prim_path)
        for obj in self.objects:
            delete_prim(obj.prim_path)
        delete_prim(self.prim_path)
        self._grasps = []

    

"""
from omni.isaac.core.prims.xform_prim import XFormPrim
import numpy as np


ff = open("file.txt", "w")
for i in range(26):
	if i == 0:
		path = "/Root/Sphere"
	elif i < 10:
		path = "/Root/Sphere_0" + str(i)
	else:
		path = "/Root/Sphere_" + str(i)
	
	f = XFormPrim(prim_path=path)
	a = np.array(f.get_world_pose()[0])
	print("- \"center\""+": ", np.array2string(a, separator=', '))
	print("  \"radius\": ", 0.002)
	t = "- \"center\""+": " + str(np.array2string(a, separator=', '))
	t1 = "  \"radius\": " + str(0.002)
	ff.write(t + "\n")
	ff.write(t1 + "\n")
ff.close()
"""
