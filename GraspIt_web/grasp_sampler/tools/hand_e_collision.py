"""The Robotiq Hand-E as the sampler checks grasps against it: gripper/hand_e_conv.stl.

Made from the page's model of the Isaac Sim asset (web/public/models/hand_e.json, from
web/scripts/export_hand_e.py) - the gripper GraspSim and the demo recorder mount on the UR5e:

    docker run --rm --user $(id -u):$(id -g) -v $PWD:/repo --entrypoint python \\
        graspit_grasp_sampler:latest /repo/grasp_sampler/tools/hand_e_collision.py \\
        /repo/web/public/models/hand_e.json /repo/grasp_sampler/gripper/hand_e_conv.stl

Convex pieces, like franka_gripper_conv.stl: each body cut into slabs across its length, each slab
replaced by the prism around it - its outline across the length, circumscribed from DIRECTIONS
directions - about 2 000 triangles instead of the asset's 55 000, and the gap between the fingers
stays open (one hull per finger would fill it, the housing's waist would fill with one for the
housing). The cuts are planes, so neighbouring slabs meet, and a prism only ever covers more than
its slab, never less: nothing is left out. The finger axis is one of the directions, so the
fingers' inner faces stay where they are.

Its frame is UR's tool0 (the flange's face), as Isaac Sim mounts the Hand-E (graspsim/robot.py:
gripper_offset, gripper_orientation): z out of the flange - the approach - and the fingers open,
50 mm apart (their sliders at 0), along y. The sampler puts the grasp point 0.145 m along z, at the
TCP of graspsim's UR5e (gripper.py: GRIPPERS["hand_e"]).
"""

import base64
import json
import sys

import numpy as np
import trimesh

# base_link in tool0's frame: 0.09165 m along z, turned 90° about x
MOUNT = trimesh.transformations.translation_matrix([0.0, 0.0, 0.09165]) @ \
    trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0])
# Slab thickness along each body's length (base_link's y) [m]: the housing changes its shape slowly,
# the fingers' inner faces (the grasp's sides) are kept closer
SLABS = {"base_link": 0.008, "left_gripper": 0.004, "right_gripper": 0.004}
# What is inside the housing (below its top, base_link y = 0.0131) is left out of the fingers
HOUSING_TOP = 0.0131
# Directions in the plane across the length (base_link x, z) a slab's outline is taken from -
# a multiple of 4, so x and z themselves are among them
DIRECTIONS = 24


def body_mesh(body: dict) -> trimesh.Trimesh:
    parts = []
    for mesh in body["meshes"]:
        vertices = np.frombuffer(base64.b64decode(mesh["vertices"]), "<f4").reshape(-1, 3).astype(np.float64)
        faces = np.frombuffer(base64.b64decode(mesh["faces"]), "<u4").reshape(-1, 3)
        parts.append(trimesh.Trimesh(vertices, faces, process=False))
    return trimesh.util.concatenate(parts)


def prism(points: np.ndarray, low: float, high: float) -> trimesh.Trimesh:
    """The prism from y = low to high around the points: their outline in x and z, circumscribed
    by the lines at their extent in each of DIRECTIONS directions."""
    angles = 2 * np.pi * np.arange(DIRECTIONS) / DIRECTIONS
    normals = np.stack([np.cos(angles), np.sin(angles)], axis=1)
    reach = (points[:, [0, 2]] @ normals.T).max(axis=0)
    corners = []
    for k in range(DIRECTIONS):
        pair = [k, (k + 1) % DIRECTIONS]
        corners.append(np.linalg.solve(normals[pair], reach[pair]))
    corners = np.array(corners)
    ring = lambda y: np.column_stack([corners[:, 0], np.full(len(corners), y), corners[:, 1]])
    return trimesh.convex.convex_hull(np.vstack([ring(low), ring(high)]))


def slab_hulls(mesh: trimesh.Trimesh, start: float, stop: float, step: float) -> list:
    """The prisms around the mesh between planes y = start, start + step, ... stop."""
    hulls = []
    edges = np.append(np.arange(start, stop, step), stop)
    for low, high in zip(edges[:-1], edges[1:]):
        # slice_faces_plane rather than slice_mesh_plane, which wants shapely even without a cap
        vertices, faces = trimesh.intersections.slice_faces_plane(mesh.vertices, mesh.faces, [0, 1, 0], [0, low, 0])[:2]
        if len(faces) == 0:
            continue
        vertices, faces = trimesh.intersections.slice_faces_plane(vertices, faces, [0, -1, 0], [0, high, 0])[:2]
        # Only the points of the faces kept - the slicing may leave the others in
        points = vertices[np.unique(faces)] if len(faces) else []
        if len(points) < 4:
            continue
        hulls.append(prism(points, low, high))
    return hulls


def main() -> None:
    source, target = sys.argv[1], sys.argv[2]
    with open(source) as f:
        data = json.load(f)
    pieces = []
    for body in data["bodies"]:
        mesh = body_mesh(body)
        low, high = mesh.bounds[:, 1]
        if body["name"] != "base_link":
            low = HOUSING_TOP
        hulls = slab_hulls(mesh, low, high, SLABS[body["name"]])
        print(f"{body['name']}: {len(hulls)} pieces, {sum(len(h.faces) for h in hulls)} triangles")
        pieces += hulls
    gripper = trimesh.util.concatenate(pieces)
    gripper.apply_transform(MOUNT)
    gripper.export(target)
    print(f"{target}: {len(gripper.faces)} triangles, bounds {np.round(gripper.bounds, 4).tolist()}")


if __name__ == "__main__":
    main()
