"""Table and objects of a scene from the scene_sampler (scene.yaml), in one environment.

The prims are created first, without physics, all below one root prim: it moves the whole scene
to the robot at the origin (move_scene, placement.py). Physics comes after - with the values
graspsim and the scene_sampler use (geometry.py there), the objects keeping their own materials.
"""

from __future__ import annotations

import os
from dataclasses import dataclass, field
from typing import Dict

import numpy as np
import yaml
from pxr import Usd

import omni.isaac.core.utils.bounds as bounds_utils
from omni.isaac.core.materials.physics_material import PhysicsMaterial
from omni.isaac.core.objects.cuboid import FixedCuboid
from omni.isaac.core.prims import GeometryPrim, RigidPrim, XFormPrim
from omni.isaac.core.utils.prims import create_prim, define_prim, get_prim_at_path
from omni.isaac.core.utils.semantics import add_update_semantics

from placement import TableTop

SCENE_ROOT = "/World/Scene"
# A relative file_path in a scene.yaml (assets/<name>.usd) is relative to the share, where
# assets/ is (docker-compose.yml: ASSETS_DIR as /share/assets, in all three containers).
SHARE_DIR = os.environ.get("DEMO_SHARE_DIR", "/share")

# As graspsim/geometry.py (DynamicObject)
OBJECT_MASS = 0.02
STATIC_FRICTION = 0.2
DYNAMIC_FRICTION = 1.0
# Thickness of the collision slab on the table top (graspsim: collision_table)
SLAB_THICKNESS = 0.01


def resolve_scene_file(path: str) -> str:
    """A scene directory (with scene.yaml) or the scene.yaml itself."""
    return os.path.join(path, "scene.yaml") if os.path.isdir(path) else path


@dataclass
class SceneContent:
    table_path: str
    # Object name -> prim path
    objects: Dict[str, str] = field(default_factory=dict)


def load_scene(scene_file: str) -> SceneContent:
    """Table and objects as prims, posed as in the scene.yaml (the table: at its origin)."""
    with open(scene_file, "r") as f:
        data = yaml.safe_load(f)

    define_prim(SCENE_ROOT, "Xform")
    content = SceneContent(table_path=f"{SCENE_ROOT}/table")
    for key, value in data.items():
        if key == "grasp_path" or not isinstance(value, dict):
            continue
        usd_path = _usd_path(value["file_path"])
        if "://" not in usd_path and not os.path.isfile(usd_path):
            raise ValueError(
                f"{scene_file}: {value['file_path']} ({key}) gibt es nicht - gesucht: {usd_path}")
        if key == "table":
            create_prim(prim_path=content.table_path, usd_path=usd_path, scale=value["scale"])
        else:
            prim_path = f"{SCENE_ROOT}/{value['name']}"
            create_prim(
                prim_path=prim_path,
                usd_path=usd_path,
                position=value["position"],
                orientation=value["orientation"],
                scale=value["scale"],
            )
            content.objects[value["name"]] = prim_path
    if not content.objects:
        raise ValueError(f"Keine Objekte in {scene_file}")
    return content


def move_scene(offset: np.ndarray) -> None:
    """Move table and objects together by (dx, dy): the scene's root prim."""
    XFormPrim(SCENE_ROOT, translation=np.array([offset[0], offset[1], 0.0]))


def _usd_path(file_path: str) -> str:
    # The scene_sampler lists the .obj its assets were converted from.
    path = file_path[:-4] + ".usd" if file_path.endswith(".obj") else file_path
    if "://" in path or os.path.isabs(path):
        return path
    return os.path.join(SHARE_DIR, path)


def _aabb(prim_path: str) -> np.ndarray:
    return bounds_utils.compute_aabb(bounds_utils.create_bbox_cache(), prim_path=prim_path)


def table_top(content: SceneContent) -> TableTop:
    return TableTop.from_aabb(_aabb(content.table_path))


def add_physics(content: SceneContent, table: TableTop) -> Dict[str, RigidPrim]:
    """Static table with a thin collision slab on its top, rigid objects - returned by name, to be
    added to the world's scene (world.reset() then initializes them)."""
    material = PhysicsMaterial(
        prim_path="/World/Physics_Materials/scene",
        static_friction=STATIC_FRICTION,
        dynamic_friction=DYNAMIC_FRICTION,
        restitution=0.0,
    )

    table_geometry = GeometryPrim(content.table_path, name="table", collision=True)
    table_geometry.apply_physics_material(material)

    # The table's own mesh is no reliable support: a slab on its surface, invisible to the
    # camera (as graspsim's collision_table, there visible).
    x_size, y_size = table.size
    FixedCuboid(
        prim_path=f"{SCENE_ROOT}/table_slab",
        name="table_slab",
        position=np.array([*table.center, table.z - SLAB_THICKNESS / 2]),
        scale=np.array([x_size, y_size, SLAB_THICKNESS]),
        visible=False,
    )

    bodies = {}
    for name, prim_path in content.objects.items():
        bodies[name] = RigidPrim(prim_path=prim_path, name=name, mass=OBJECT_MASS)
        geometry = GeometryPrim(prim_path, name=f"{name}_geometry", collision=True)
        geometry.set_collision_approximation("convexDecomposition")
        geometry.apply_physics_material(material)
        _limit_dynamics(geometry.prim)
    return bodies


def label_objects(content: SceneContent) -> None:
    """Each object's prim labelled with its name (semantic class): the camera's instance
    segmentation tells the objects apart by the prim below which it finds a label."""
    for name, prim_path in content.objects.items():
        add_update_semantics(get_prim_at_path(prim_path), name)


def _limit_dynamics(prim: Usd.Prim) -> None:
    """Convex decomposition and rigid-body limits as in graspsim/geometry.py."""
    api = Usd.SchemaRegistry.GetAPITypeFromSchemaTypeName("PhysxConvexDecompositionCollisionAPI")
    prim.ApplyAPI(api)
    prim.GetAttribute("physxConvexDecompositionCollision:errorPercentage").Set(10)
    prim.GetAttribute("physxConvexDecompositionCollision:hullVertexLimit").Set(32)
    prim.GetAttribute("physxConvexDecompositionCollision:maxConvexHulls").Set(32)
    prim.GetAttribute("physxConvexDecompositionCollision:shrinkWrap").Set(True)

    api = Usd.SchemaRegistry.GetAPITypeFromSchemaTypeName("PhysxRigidBodyAPI")
    prim.ApplyAPI(api)
    prim.GetAttribute("physxRigidBody:maxLinearVelocity").Set(1.5)
    prim.GetAttribute("physxRigidBody:maxAngularVelocity").Set(300)
    prim.GetAttribute("physxRigidBody:maxContactImpulse").Set(1)
    prim.GetAttribute("physxRigidBody:maxDepenetrationVelocity").Set(1)
