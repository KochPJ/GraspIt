"""The scene's objects for cuRobo as an ESDF grid instead of their meshes
(motion_gen_settings: collision_checker_type ESDF).

With MESH, cuRobo asks for every robot sphere in every optimisation step which triangle of each
object lies closest - most of the planning time. An ESDF (euclidean signed distance field) is a
grid of voxels around the objects holding each voxel's distance to the nearest surface, computed
once per scene from the meshes; cuRobo's VOXEL checker then looks the distance up. The cuboids
(the collision table) stay as they are.

cuRobo 0.7.6 as controller.py uses it:
- Its CUDA graphs are captured with the voxel cache allocated once (warmup), so the cache is
  allocated for MAX_VOXELS and every scene's grid goes into it - the kernel takes a grid's
  dimensions and voxel size at run time, a smaller grid uses the cache's first voxels. A scene
  whose objects need more voxels at the chosen size gets coarser voxels.
- Loading a VoxelGrid into the world (update_world) takes its pose and size, not its distances,
  and update_voxel_data needs the cache's exact size: load() writes the cache itself.
- Each axis holds a whole, even number of voxels, else the kernel's index and the grid's points
  disagree.
Distances are positive inside an object, negative outside, as cuRobo's mesh checker gives them.
"""

from __future__ import annotations

import time
from typing import List, Tuple

import numpy as np
import torch
from curobo.geom.sdf.world import CollisionQueryBuffer, WorldCollisionConfig
from curobo.geom.sdf.world_mesh import WorldMeshCollision
from curobo.geom.types import Mesh, VoxelGrid, WorldConfig
from curobo.types.base import TensorDeviceType
from curobo.types.math import Pose
from scipy.spatial.transform import Rotation

CHECKER = "ESDF"
NAME = "objects_esdf"
# Voxels the grid may hold: 2^25, float32 - 134 MB on the GPU.
MAX_VOXELS = 2 ** 25
# Voxels the kernel leaves out at each face of the grid (sphere_obb_kernel.cu: offset 2), plus one.
BORDER_VOXELS = 3
# Grid points per mesh query while computing the distances.
CHUNK = 2 ** 21


def cache(voxel_size: float) -> dict:
    """cuRobo's collision_cache["voxel"]: one grid of at most MAX_VOXELS voxels (a cube, which
    VoxelGrid counts as 1 + floor(side / voxel_size) voxels per axis)."""
    per_axis = int(MAX_VOXELS ** (1 / 3))
    side = (per_axis - 1) * voxel_size
    return {"layers": 1, "dims": [side] * 3, "voxel_size": voxel_size, "feature_dtype": torch.float32}


def _world_points(meshes: List[Mesh]) -> np.ndarray:
    """All vertices of the meshes in the world frame."""
    points = []
    for mesh in meshes:
        x, y, z, qw, qx, qy, qz = (float(v) for v in mesh.pose)
        rotation = Rotation.from_quat([qx, qy, qz, qw]).as_matrix()
        points.append(np.asarray(mesh.vertices, dtype=float) @ rotation.T + [x, y, z])
    return np.vstack(points)


def _voxels(dims: np.ndarray, voxel_size: float) -> int:
    """Voxels of a grid as cuRobo counts them (VoxelGrid.get_grid_shape)."""
    return int(np.prod(np.floor(dims / voxel_size + 1e-6) + 1))


def grid_box(
    meshes: List[Mesh], voxel_size: float, reach: float, capacity: int
) -> Tuple[np.ndarray, np.ndarray, float]:
    """Centre, dimensions [m] and voxel size of the grid around the meshes: their bounding box
    and `reach` (how far from a surface a robot sphere's centre can still collide), with whole,
    even voxels per axis - coarser than `voxel_size` where `capacity` voxels would not do."""
    points = _world_points(meshes)
    low, high = points.min(axis=0), points.max(axis=0)
    size = voxel_size
    while True:
        margin = reach + BORDER_VOXELS * size
        dims = 2 * size * np.ceil((high - low + 2 * margin) / (2 * size))
        if _voxels(dims, size) <= capacity:
            return (low + high) / 2, dims, size
        size *= 1.25


def distances(
    meshes: List[Mesh], center: np.ndarray, dims: np.ndarray, voxel_size: float,
    max_distance: float, tensor_args: TensorDeviceType,
) -> torch.Tensor:
    """Every voxel's signed distance to the meshes (cuRobo's mesh checker, positive inside),
    in the order of VoxelGrid's points; voxels farther than `max_distance` get -max_distance."""
    grid = VoxelGrid(NAME, pose=[*center.tolist(), 1, 0, 0, 0], dims=dims.tolist(), voxel_size=voxel_size)
    points = grid.create_xyzr_tensor(transform_to_origin=True, tensor_args=tensor_args)
    points[:, 3] = 0.0
    checker = WorldMeshCollision(WorldCollisionConfig(
        tensor_args=tensor_args, world_model=WorldConfig(mesh=meshes),
        cache={"obb": 1, "mesh": len(meshes)}, max_distance=max_distance,
    ))
    weight = tensor_args.to_device([1.0])
    activation = tensor_args.to_device([0.0])
    result = torch.empty(len(points), dtype=torch.float32, device=tensor_args.device)
    for first in range(0, len(points), CHUNK):
        chunk = points[first:first + CHUNK].view(1, 1, -1, 4)
        buffer = CollisionQueryBuffer.initialize_from_shape(chunk.shape, tensor_args, checker.collision_types)
        result[first:first + chunk.shape[2]] = checker.get_sphere_distance(
            chunk, buffer, weight, activation, compute_esdf=True
        ).view(-1)
    del checker
    return result


def load(checker, meshes: List[Mesh], voxel_size: float, reach: float, tensor_args: TensorDeviceType) -> None:
    """The meshes as the grid in the voxel checker's cache (WorldVoxelCollision, cache from
    cache()) - in place of the scene before; no meshes: the grid is switched off."""
    params, pose, enable, features = checker._voxel_tensor_list
    if not meshes:
        enable[0, 0] = 0
        return
    started = time.time()
    capacity = features.shape[2]
    center, dims, size = grid_box(meshes, voxel_size, reach, capacity)
    values = distances(meshes, center, dims, size, reach + BORDER_VOXELS * size, tensor_args)
    features[0, 0, : len(values), 0].copy_(values)
    features[0, 0, len(values):, 0] = -checker.max_esdf_distance
    params[0, 0, :3].copy_(torch.as_tensor(dims, dtype=params.dtype))
    params[0, 0, 3] = size
    pose[0, 0, :7] = Pose.from_list([*center.tolist(), 1, 0, 0, 0], tensor_args).inverse().get_pose_vector()
    enable[0, 0] = 1
    checker._env_n_voxels[0] = 1
    checker._env_voxel_names[0][0] = NAME
    checker.collision_types["voxel"] = True
    torch.cuda.synchronize(device=tensor_args.device)
    coarser = f" (statt {voxel_size * 1000:.1f} mm: sonst über {capacity} Voxel)" if size > voxel_size else ""
    print(
        f"ESDF: {len(meshes)} Objekte als Gitter {' x '.join(f'{d:.2f}' for d in dims)} m, "
        f"Voxel {size * 1000:.1f} mm{coarser}, {len(values) / 1e6:.1f} Mio. Voxel, "
        f"{time.time() - started:.1f} s"
    )
