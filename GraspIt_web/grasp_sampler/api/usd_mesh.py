"""USD meshes to OBJ with pxr, in place of grasp_sampler's usd2obj (aspose-3d).

object.py's Object._load_mesh converts a .usd with no .obj next to it with utlis.usd2obj, which is
aspose-3d. aspose-3d brings its own .NET Core 3.1, which looks for ICU 50-70 and OpenSSL 1.1 - this
image (Debian bookworm) has ICU 72 and OpenSSL 3, and .NET then ends the whole process (FailFast):
a pool worker dies without a Python error and main.py's pool waits for its scene forever; in this
API's own process it would take the server down. Even where it runs, it wants a license and gets
some meshes wrong (Willow's bounds came out different from the USD's). pxr (usd-core) is in the
image anyway.

The OBJ is what Isaac Sim shows of the USD: every visible mesh (no guide or proxy) in world
coordinates, in the stage's units as the scene.yaml's scale expects them, n-gons fanned into
triangles. Written to a temporary file and renamed: the pool's workers may convert the same table
at the same time, and none may read another's half-written file.
"""

import contextlib
import os
import tempfile
from pathlib import Path

import numpy as np
import trimesh
from pxr import Usd, UsdGeom

import sampler_env  # noqa: F401 - the sampler's code on sys.path, for patch()


def usd_mesh(path: str) -> trimesh.Trimesh:
    stage = Usd.Stage.Open(path)
    xforms = UsdGeom.XformCache(Usd.TimeCode.Default())
    parts = []
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdGeom.Mesh):
            continue
        imageable = UsdGeom.Imageable(prim)
        if (imageable.ComputeVisibility() == UsdGeom.Tokens.invisible
                or imageable.ComputePurpose() in (UsdGeom.Tokens.guide, UsdGeom.Tokens.proxy)):
            continue
        mesh = UsdGeom.Mesh(prim)
        points = mesh.GetPointsAttr().Get()
        counts = mesh.GetFaceVertexCountsAttr().Get()
        if not points or not counts:
            continue
        indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get())
        triangles = []
        offset = 0
        for n in counts:
            triangles.extend((indices[offset], indices[offset + i], indices[offset + i + 1]) for i in range(1, n - 1))
            offset += n
        if mesh.GetOrientationAttr().Get() == UsdGeom.Tokens.leftHanded:
            triangles = [(a, c, b) for a, b, c in triangles]
        # USD's matrices act on row vectors: p_world = p @ M, the translation in the last row.
        world = np.asarray(xforms.GetLocalToWorldTransform(prim))
        vertices = np.asarray(points, dtype=float) @ world[:3, :3] + world[3, :3]
        parts.append(trimesh.Trimesh(vertices, np.asarray(triangles), process=False))
    if not parts:
        raise ValueError(f'No mesh in {path}')
    return trimesh.util.concatenate(parts)


def usd_to_obj(input_usd: str, output_obj: str) -> None:
    """usd2obj's signature: the .obj next to the .usd, as Object._load_mesh then loads it."""
    mesh = usd_mesh(input_usd)
    out = Path(output_obj)
    fd, tmp = tempfile.mkstemp(prefix=f'.{out.stem}.', suffix='.obj', dir=out.parent)
    os.close(fd)
    try:
        mesh.export(tmp, file_type='obj')
        os.chmod(tmp, 0o664)
        os.replace(tmp, out)
    except BaseException:
        with contextlib.suppress(FileNotFoundError):
            os.unlink(tmp)
        raise


def patch() -> None:
    """Object._load_mesh converts with usd_to_obj from now on - it calls object.py's usd2obj, the
    name object.py imported from utlis."""
    import object as sampler_object
    import utlis
    sampler_object.usd2obj = utlis.usd2obj = usd_to_obj
