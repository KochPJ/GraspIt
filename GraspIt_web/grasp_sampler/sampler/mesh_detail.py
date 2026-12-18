"""Full or simplified object meshes: main.py's --mesh_detail, and the simplified copies themselves.

Scanned objects come as meshes with a million triangles or more (realassets_scaled: 90-160 MB
per OBJ). Sampling on them is slow, and GraspSim's convex decomposition and cuRobo's mesh checker
struggle with them. A simplified copy next to such a mesh keeps its shape with a fraction of the
triangles:

    <dir>/<stem>.usd, <stem>.obj                        the mesh the scene.yaml names
    <dir>/<stem>_simplified.usd, <stem>_simplified.obj  its copy, about TARGET_FACES triangles

The copy keeps the mesh's units and frame, so the scene.yaml's scale and pose fit it unchanged.
Its USD is the mesh's own USD (prims, materials, texture) with the geometry replaced and the
texture coordinates carried over to the new triangles. Its OBJ holds only the geometry, which is
all the sampler needs: the USD's visible meshes in the stage's frame, as api/usd_mesh.py would
convert them.

With --mesh_detail simplified, an object uses its copy wherever a copy exists that is not older
than the mesh it was made from (the USD, otherwise the OBJ). A mesh with more than TARGET_FACES
triangles and no copy gets one first. Every other object keeps its full mesh. GraspSim follows
the same rule for its USDs (graspsim/mesh_detail.py) but never makes copies.

Make copies ahead of a run (inside the grasp_sampler container):

    python /app/sampler/mesh_detail.py /share/realassets_scaled          # every mesh in there
    python /app/sampler/mesh_detail.py --target 30000 /share/x/y.usd     # just this one
"""

from __future__ import annotations

import argparse
import contextlib
import multiprocessing as mp
import os
import tempfile
import time
from typing import Iterable, Optional

import numpy as np

FULL = "full"
SIMPLIFIED = "simplified"
CHOICES = (FULL, SIMPLIFIED)

SUFFIX = "_simplified"
# Triangles a copy aims for. Meshes with no more than this get no copy: they are light enough.
TARGET_FACES = 50_000
# Each mesh prim's share of the target, but never fewer than this (small parts of an asset).
MIN_PART_FACES = 500
# Where the sampler looks for a mesh (object.py: Object._load_mesh tries them in this order).
MESH_EXTENSIONS = (".obj", ".stl", ".usd")
# USD custom layer data: what a copy was made from.
LAYER_KEY = "graspit_simplified"

# Nearest original triangles (by centroid) that the texture transfer checks per point.
NEAREST = 16
NEAREST_SAME_CHART = 48


# ---- which mesh an object takes --------------------------------------------------------------

def _root(file_path: str) -> str:
    return os.path.splitext(file_path)[0]


def _first_file(paths: Iterable[str]) -> Optional[str]:
    return next((p for p in paths if os.path.isfile(p)), None)


def source_of(file_path: str) -> Optional[str]:
    """The file a copy of this mesh is made from: its USD where it has one (with its materials),
    otherwise its OBJ or STL."""
    root = _root(file_path)
    return _first_file(root + ext for ext in (".usd", ".obj", ".stl"))


def simplified(file_path: str) -> Optional[str]:
    """The simplified copy of the mesh at `file_path` (extension optional, as in a scene.yaml), or
    None if it has none or the mesh changed after the copy was made."""
    root = _root(file_path)
    if root.endswith(SUFFIX):
        return None
    copy = _first_file(root + SUFFIX + ext for ext in (".usd", ".obj"))
    source = source_of(file_path)
    if copy is None or source is None or os.path.getmtime(source) > os.path.getmtime(copy):
        return None
    return copy


def apply(config: dict, detail: str, make: bool = False, target: int = TARGET_FACES) -> list[str]:
    """In place, for a scene.yaml's content: with `detail` SIMPLIFIED, every object's file_path
    is replaced by its simplified copy where it has one. With `make`, any object whose mesh has
    more than `target` triangles and no copy gets one first. The table stays as it is.

    Returns the names of the objects that now use their copy."""
    if detail not in CHOICES:
        raise ValueError(f"mesh_detail must be one of {', '.join(CHOICES)}, not {detail!r}")
    names = []
    if detail == FULL:
        return names
    for key, value in config.items():
        if not key.startswith("object") or not isinstance(value, dict) or not value.get("file_path"):
            continue
        copy = simplified(value["file_path"])
        if copy is None and make:
            try:
                copy = make_copy(value["file_path"], target)
            except Exception as e:  # the full mesh then, as without a copy
                print(f"Mesh detail: no simplified copy of {value['file_path']}: {e!r}", flush=True)
        if copy is not None:
            value["file_path"] = copy
            names.append(value.get("name", key))
    return names


# ---- making a copy ----------------------------------------------------------------------------

def make_copy(file_path: str, target: int = TARGET_FACES) -> Optional[str]:
    """Makes the simplified copy of the mesh at `file_path` (its USD and OBJ, or only an OBJ for a
    mesh without a USD), replacing any older copy. Returns the copy's path, or None if the mesh has
    no more than `target` triangles."""
    source = source_of(file_path)
    if source is None:
        raise FileNotFoundError(f"No mesh found for {file_path}")
    started = time.monotonic()
    if source.endswith(".usd"):
        faces = _simplify_usd(source, _root(source) + SUFFIX, target)
    else:
        faces = _simplify_mesh_file(source, _root(source) + SUFFIX, target)
    if faces is None:
        print(f"Mesh detail: {source} is light enough already, no simplified copy", flush=True)
        return None
    copy = simplified(file_path)
    print(f"Mesh detail: {source}: {faces[0]} -> {faces[1]} triangles, {copy} "
          f"({time.monotonic() - started:.0f} s)", flush=True)
    return copy


def _simplify_usd(source: str, copy_root: str, target: int) -> Optional[tuple[int, int]]:
    from pxr import Usd

    stage = Usd.Stage.Open(source)
    parts = [(prim.GetPath(), _triangle_count(prim)) for prim in _visible_meshes(stage)]
    total = sum(n for _, n in parts)
    if total <= target:
        return None

    work_usd = _temp_path(copy_root + ".usd")
    tmp_usd = _temp_path(copy_root + ".usd")
    try:
        # The root layer, written as it is and edited there: references, sublayers and texture
        # paths stay relative to the same directory, which is the copy's too.
        stage.GetRootLayer().Export(work_usd)
        copy = Usd.Stage.Open(work_usd)
        for path, count in parts:
            budget = max(MIN_PART_FACES, round(target * count / total))
            if count <= budget:
                continue
            prim = copy.GetPrimAtPath(path)
            reason = _cannot_simplify(prim)
            if reason:
                print(f"Mesh detail: {source}: {path} kept as it is ({reason})", flush=True)
                continue
            _simplify_prim(prim, budget)
        faces = sum(_triangle_count(prim) for prim in _visible_meshes(copy))
        layer = copy.GetRootLayer()
        data = dict(layer.customLayerData)
        data[LAYER_KEY] = {"source": os.path.basename(source), "source_faces": total,
                           "faces": faces, "target": target}
        layer.customLayerData = data
        # Exported afresh rather than saved: a crate file saved in place keeps the old geometry
        # in it as well.
        layer.Export(tmp_usd)
        # The OBJ first, the USD last: a copy counts once its USD is there (simplified()).
        _write_obj(_world_mesh(copy), copy_root + ".obj")
        del copy
        os.chmod(tmp_usd, 0o664)
        os.replace(tmp_usd, copy_root + ".usd")
    finally:
        for path in (work_usd, tmp_usd):
            with contextlib.suppress(FileNotFoundError):
                os.unlink(path)
    return total, faces


def _simplify_mesh_file(source: str, copy_root: str, target: int) -> Optional[tuple[int, int]]:
    import trimesh

    mesh = trimesh.load(source)
    if isinstance(mesh, trimesh.Scene):
        mesh = mesh.dump(concatenate=True)
    if len(mesh.faces) <= target:
        return None
    vertices, faces = _weld(np.asarray(mesh.vertices, dtype=np.float64), np.asarray(mesh.faces))
    vertices, faces = _decimate(vertices, faces, target)
    _write_obj(trimesh.Trimesh(vertices, faces, process=False), copy_root + ".obj")
    return len(mesh.faces), len(faces)


def _temp_path(final: str) -> str:
    """A hidden file next to `final` with the same extension (USD picks its format by it). Written
    there and renamed, so nobody (other pool workers, GraspSim) reads half a file."""
    directory, name = os.path.split(final)
    stem, ext = os.path.splitext(name)
    fd, tmp = tempfile.mkstemp(prefix=f".{stem}.", suffix=ext, dir=directory or ".")
    os.close(fd)
    os.unlink(tmp)
    return tmp


def _write_obj(mesh, path: str) -> None:
    tmp = _temp_path(path)
    try:
        mesh.export(tmp, file_type="obj", include_normals=False)
        os.chmod(tmp, 0o664)
        os.replace(tmp, path)
    finally:
        with contextlib.suppress(FileNotFoundError):
            os.unlink(tmp)


# ---- USD meshes -------------------------------------------------------------------------------

def _visible_meshes(stage) -> list:
    """The meshes Isaac Sim shows: no invisible ones, no guides or proxies (as api/usd_mesh.py)."""
    from pxr import Usd, UsdGeom

    found = []
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdGeom.Mesh):
            continue
        imageable = UsdGeom.Imageable(prim)
        if (imageable.ComputeVisibility() == UsdGeom.Tokens.invisible
                or imageable.ComputePurpose() in (UsdGeom.Tokens.guide, UsdGeom.Tokens.proxy)):
            continue
        if not UsdGeom.Mesh(prim).GetFaceVertexCountsAttr().Get():
            continue
        found.append(prim)
    return found


def _triangle_count(prim) -> int:
    from pxr import UsdGeom

    counts = np.asarray(UsdGeom.Mesh(prim).GetFaceVertexCountsAttr().Get() or [], dtype=np.int64)
    return int(np.maximum(counts - 2, 0).sum())


def _cannot_simplify(prim) -> Optional[str]:
    from pxr import UsdGeom

    if prim.IsInstanceProxy() or prim.IsInstance():
        return "instanced"
    if UsdGeom.Subset.GetAllGeomSubsets(UsdGeom.Imageable(prim)):
        return "has GeomSubsets"
    return None


def _fan(counts: np.ndarray) -> np.ndarray:
    """Each polygon fanned into triangles: (T, 3) positions in faceVertexIndices."""
    counts = np.asarray(counts, dtype=np.int64)
    starts = np.concatenate([[0], np.cumsum(counts)[:-1]])
    per = np.maximum(counts - 2, 0)
    first = np.repeat(starts, per)
    step = np.arange(per.sum()) - np.repeat(np.cumsum(per) - per, per)
    return np.column_stack([first, first + step + 1, first + step + 2])


def _texcoords(prim, indices: np.ndarray):
    """The mesh's texture coordinates per face corner (len(faceVertexIndices), 2), and their
    primvar; (None, None) where it has none that maps onto corners."""
    from pxr import Sdf, UsdGeom

    primvars = [pv for pv in UsdGeom.PrimvarsAPI(prim).GetPrimvars() if pv.HasValue()]
    candidates = [pv for pv in primvars if pv.GetTypeName().role == Sdf.ValueRoleNames.TextureCoordinate]
    candidates += [pv for pv in primvars if pv.GetPrimvarName() in ("st", "uv") and pv not in candidates]
    for pv in candidates:
        values = pv.ComputeFlattened()
        if values is None:
            continue
        values = np.asarray(values, dtype=np.float64)
        if values.ndim != 2 or values.shape[1] != 2:
            continue
        interpolation = pv.GetInterpolation()
        if interpolation == UsdGeom.Tokens.faceVarying and len(values) == len(indices):
            return values, pv
        if interpolation in (UsdGeom.Tokens.vertex, UsdGeom.Tokens.varying) and len(values) > indices.max():
            return values[indices], pv
    return None, None


def _simplify_prim(prim, budget: int) -> None:
    """The mesh prim with its geometry decimated to about `budget` triangles, its texture
    coordinates carried over, and everything else that went with the old topology blocked."""
    from pxr import Gf, UsdGeom, Vt

    mesh = UsdGeom.Mesh(prim)
    points = np.asarray(mesh.GetPointsAttr().Get(), dtype=np.float64)
    counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get(), dtype=np.int64)
    indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get(), dtype=np.int64)
    corners = _fan(counts)
    corner_uv, uv_primvar = _texcoords(prim, indices)

    welded, triangles = _weld(points, indices[corners], keep_degenerate=True)
    proper = _nondegenerate(triangles)
    vertices, faces = _decimate(welded, triangles[proper], budget)

    # What else has one value per point, face or corner no longer fits.
    for pv in UsdGeom.PrimvarsAPI(prim).GetPrimvars():
        if pv.GetInterpolation() != UsdGeom.Tokens.constant and (uv_primvar is None or pv.GetName() != uv_primvar.GetName()):
            pv.GetAttr().Block()
            if pv.IsIndexed():
                pv.BlockIndices()
    for name in ("normals", "velocities", "accelerations", "holeIndices", "cornerIndices",
                 "cornerSharpnesses", "creaseIndices", "creaseLengths", "creaseSharpnesses"):
        attr = prim.GetAttribute(name)
        if attr and attr.HasAuthoredValue():
            attr.Block()

    mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(vertices.astype(np.float32)))
    mesh.GetFaceVertexCountsAttr().Set(Vt.IntArray.FromNumpy(np.full(len(faces), 3, dtype=np.int32)))
    mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray.FromNumpy(faces.reshape(-1).astype(np.int32)))
    low, high = vertices.min(axis=0), vertices.max(axis=0)
    mesh.GetExtentAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*map(float, low)), Gf.Vec3f(*map(float, high))]))

    if uv_primvar is not None:
        uv = transfer_uv(welded, triangles, corner_uv[corners], vertices, faces)
        if uv_primvar.IsIndexed():
            uv_primvar.BlockIndices()
        uv_primvar.SetInterpolation(UsdGeom.Tokens.faceVarying)
        uv_primvar.Set(Vt.Vec2fArray.FromNumpy(uv.reshape(-1, 2).astype(np.float32)))


def _world_mesh(stage):
    """The stage's visible meshes in its frame (USD's row-vector matrices), as one trimesh."""
    import trimesh
    from pxr import Usd, UsdGeom

    xforms = UsdGeom.XformCache(Usd.TimeCode.Default())
    parts = []
    for prim in _visible_meshes(stage):
        mesh = UsdGeom.Mesh(prim)
        points = np.asarray(mesh.GetPointsAttr().Get(), dtype=np.float64)
        indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get(), dtype=np.int64)
        triangles = indices[_fan(mesh.GetFaceVertexCountsAttr().Get())]
        if mesh.GetOrientationAttr().Get() == UsdGeom.Tokens.leftHanded:
            triangles = triangles[:, ::-1]
        world = np.asarray(xforms.GetLocalToWorldTransform(prim))
        parts.append(trimesh.Trimesh(points @ world[:3, :3] + world[3, :3], triangles, process=False))
    if not parts:
        raise ValueError("No visible mesh")
    return trimesh.util.concatenate(parts)


# ---- geometry ---------------------------------------------------------------------------------

def _nondegenerate(triangles: np.ndarray) -> np.ndarray:
    return ((triangles[:, 0] != triangles[:, 1]) & (triangles[:, 1] != triangles[:, 2])
            & (triangles[:, 0] != triangles[:, 2]))


def _weld(points: np.ndarray, triangles: np.ndarray, keep_degenerate: bool = False):
    """Points at the same place merged into one: many exports split them at texture seams, which
    decimation would tear open."""
    welded, inverse = np.unique(points, axis=0, return_inverse=True)
    triangles = inverse.reshape(-1)[triangles]
    if not keep_degenerate:
        triangles = triangles[_nondegenerate(triangles)]
    return welded, triangles


def _decimate(vertices: np.ndarray, faces: np.ndarray, target: int):
    import fast_simplification

    vertices, faces = fast_simplification.simplify(vertices, faces.astype(np.int32), target_count=target)
    return np.asarray(vertices, dtype=np.float64), np.asarray(faces, dtype=np.int64)


def _charts(triangles: np.ndarray, uv: np.ndarray) -> np.ndarray:
    """The texture chart of each triangle: triangles that share an edge with the same texture
    coordinates on both sides are in one chart. Seams separate charts."""
    import trimesh

    corner_keys = np.column_stack([triangles.reshape(-1), np.round(uv.reshape(-1, 2) * 2**20).astype(np.int64)])
    _, uv_vertex = np.unique(corner_keys, axis=0, return_inverse=True)
    uv_triangles = uv_vertex.reshape(-1)
    uv_triangles = uv_triangles.reshape(len(triangles), 3)
    adjacency = trimesh.graph.face_adjacency(faces=uv_triangles)
    return trimesh.graph.connected_component_labels(adjacency, node_count=len(triangles))


def _closest(tree, corners: np.ndarray, points: np.ndarray, k: int):
    """For each point, the nearest original triangle among the k with the nearest centroids:
    (candidate triangles (n, k), distances (n, k), closest points (n, k, 3))."""
    import trimesh

    k = min(k, len(corners))
    _, candidates = tree.query(points, k=k)
    candidates = candidates.reshape(len(points), k)
    closest = trimesh.triangles.closest_point(corners[candidates.reshape(-1)], np.repeat(points, k, axis=0))
    closest = closest.reshape(len(points), k, 3)
    distances = np.linalg.norm(closest - points[:, None], axis=2)
    return candidates, distances, closest


def _uv_at(corners: np.ndarray, uv: np.ndarray, triangle: np.ndarray, points: np.ndarray) -> np.ndarray:
    """Texture coordinates at `points` in the plane of their triangles, from barycentric
    coordinates (beyond a triangle's edges, extrapolated)."""
    import trimesh

    bary = trimesh.triangles.points_to_barycentric(corners[triangle], points)
    return np.einsum("ni,nij->nj", bary, uv[triangle])


def transfer_uv(vertices: np.ndarray, triangles: np.ndarray, uv: np.ndarray,
                new_vertices: np.ndarray, new_faces: np.ndarray) -> np.ndarray:
    """Texture coordinates (F, 3, 2) for the corners of the decimated mesh, taken from the original
    mesh (`triangles` into `vertices`, `uv` (T, 3, 2) per corner).

    Each new vertex takes them from the closest point on the original surface. A new triangle that
    spans a texture seam would stretch the texture across the whole atlas, so all three corners of
    a triangle take them from the chart its centre lies in: a corner whose closest point lies in
    another chart takes the closest point within its triangle's chart, or, failing that, the
    coordinates its triangle's chart extrapolates there."""
    from scipy.spatial import cKDTree

    corners = vertices[triangles]
    # Triangles without area have no barycentric coordinates.
    area = np.linalg.norm(np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]), axis=1)
    proper = area > 1e-12 * max(float(area.max()), 1e-30)
    triangles, corners, uv = triangles[proper], corners[proper], uv[proper]
    tree = cKDTree(corners.mean(axis=1))
    chart = _charts(triangles, uv)
    rows = np.arange(len(new_vertices))

    candidates, distances, closest = _closest(tree, corners, new_vertices, NEAREST)
    best = distances.argmin(axis=1)
    vertex_triangle = candidates[rows, best]
    vertex_uv = _uv_at(corners, uv, vertex_triangle, closest[rows, best])

    centres = new_vertices[new_faces].mean(axis=1)
    candidates, distances, _ = _closest(tree, corners, centres, NEAREST)
    face_triangle = candidates[np.arange(len(centres)), distances.argmin(axis=1)]
    face_chart = chart[face_triangle]

    result = vertex_uv[new_faces]
    face, corner = np.nonzero(chart[vertex_triangle[new_faces]] != face_chart[:, None])
    if len(face):
        points = new_vertices[new_faces[face, corner]]
        candidates, distances, closest = _closest(tree, corners, points, NEAREST_SAME_CHART)
        distances[chart[candidates] != face_chart[face][:, None]] = np.inf
        best = distances.argmin(axis=1)
        rows = np.arange(len(points))
        found = np.isfinite(distances[rows, best])
        triangle = np.where(found, candidates[rows, best], face_triangle[face])
        at = np.where(found[:, None], closest[rows, best], points)
        result[face, corner] = _uv_at(corners, uv, triangle, at)
    return result


# ---- command line -----------------------------------------------------------------------------

def _mesh_files(paths: Iterable[str]) -> list[str]:
    """The meshes named or found under the directories named: one file per mesh (its USD where it
    has one), no copies."""
    found = {}
    for path in paths:
        if os.path.isdir(path):
            files = [os.path.join(d, f) for d, _, names in os.walk(path) for f in names]
        else:
            files = [path]
        for file in sorted(files):
            root, ext = os.path.splitext(file)
            if ext.lower() in MESH_EXTENSIONS and not root.endswith(SUFFIX) and not os.path.basename(root).startswith("."):
                found.setdefault(root, source_of(file))
    return sorted(source for source in found.values() if source is not None)


def _make_one(job: tuple[str, int, bool]) -> tuple[str, str]:
    path, target, force = job
    try:
        if not force and simplified(path) is not None:
            return path, "fresh copy there already"
        copy = make_copy(path, target)
        return path, f"made {copy}" if copy else "light enough, no copy"
    except Exception as e:  # one broken asset should not stop the rest
        return path, f"ERROR {e!r}"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("paths", nargs="+", help="Mesh files (.usd, .obj, .stl) or directories to search.")
    parser.add_argument("--target", type=int, default=TARGET_FACES,
                        help=f"Triangles a copy aims for; meshes with no more get none (default {TARGET_FACES}).")
    parser.add_argument("--force", action="store_true", help="Make copies again even where a fresh one exists.")
    parser.add_argument("--workers", type=int, default=4, help="Meshes simplified at the same time.")
    args = parser.parse_args()

    files = _mesh_files(args.paths)
    print(f"{len(files)} meshes", flush=True)
    jobs = [(path, args.target, args.force) for path in files]
    with mp.Pool(max(1, min(args.workers, len(jobs) or 1))) as pool:
        for path, outcome in pool.imap_unordered(_make_one, jobs):
            print(f"{path}: {outcome}", flush=True)


if __name__ == "__main__":
    main()
