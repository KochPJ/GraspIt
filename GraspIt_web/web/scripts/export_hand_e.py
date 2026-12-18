"""The Robotiq Hand-E for the page's 3D views: its meshes and fingers from the Isaac Sim asset as
web/public/models/hand_e.json (read by web/src/lib/handE.js).

The asset is the one GraspSim and the demo recorder mount on the UR5e in Isaac Sim
(graspsim/robot.py: UR5E_SPEC.gripper_usd, Robotiq_Hand_E_base.usd with its parts/ and
materials/, in graspsim/assets/robotiq_hand_e/). It is read with Isaac Sim's own USD libraries,
without Kit - in the graspsim image:

    docker run --rm --user $(id -u):$(id -g) -v $PWD/graspsim/assets/robotiq_hand_e:/hand_e:ro -v $PWD/web:/web \\
        --entrypoint bash graspsim:latest -c '
        L=/isaac-sim/kit/exts/omni.usd.libs
        PYTHONPATH=$L LD_LIBRARY_PATH=$L/bin PXR_PLUGINPATH_NAME=$L/share/usd/plugins \\
        /isaac-sim/kit/python/bin/python3 /web/scripts/export_hand_e.py \\
            /hand_e/Robotiq_Hand_E_base.usd /web/public/models/hand_e.json'

What it writes: each rigid body (base_link, left_gripper, right_gripper) as one mesh per colour
(its materials' diffuse colours - a mesh's own, or its face subsets'), in the body's own frame -
vertices float32 and triangles uint32, base64 as the sampler's scene meshes - and for each finger
the prismatic joint that moves it: its axis in base_link's frame and its limits. At 0 on both joints the bodies are where the asset has
them (fingertips 50 mm apart).
"""

import base64
import json
import sys

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade

BODIES = ("base_link", "left_gripper", "right_gripper")
DEFAULT_COLOR = (0.7, 0.7, 0.7)


def _b64(array: np.ndarray) -> str:
    return base64.b64encode(np.ascontiguousarray(array).tobytes()).decode("ascii")


def _material_color(prim):
    material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
    if material:
        for shader in Usd.PrimRange(material.GetPrim()):
            if shader.IsA(UsdShade.Shader):
                value = UsdShade.Shader(shader).GetInput("diffuse_color_constant")
                if value and value.Get() is not None:
                    return tuple(round(float(c), 4) for c in value.Get())
    return None


def _face_colors(mesh: UsdGeom.Mesh, faces: int) -> list:
    """Each face's colour: its subset's material, else the mesh's, else its display colour."""
    display = mesh.GetDisplayColorAttr().Get()
    own = _material_color(mesh.GetPrim()) or (tuple(round(float(c), 4) for c in display[0]) if display else DEFAULT_COLOR)
    colors = [own] * faces
    for subset in UsdGeom.Subset.GetAllGeomSubsets(mesh):
        color = _material_color(subset.GetPrim())
        if color and subset.GetElementTypeAttr().Get() == UsdGeom.Tokens.face:
            for i in subset.GetIndicesAttr().Get() or []:
                colors[i] = color
    return colors


def _triangles(mesh: UsdGeom.Mesh):
    """(triangles, the face of each) - polygons as fans."""
    counts = mesh.GetFaceVertexCountsAttr().Get()
    indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get(), dtype=np.int64)
    triangles, owners = [], []
    start = 0
    for face, count in enumerate(counts):
        polygon = indices[start:start + count]
        for i in range(1, count - 1):
            triangles.append((polygon[0], polygon[i], polygon[i + 1]))
            owners.append(face)
        start += count
    triangles = np.asarray(triangles, dtype=np.int64).reshape(-1, 3)
    if mesh.GetOrientationAttr().Get() == UsdGeom.Tokens.leftHanded:
        triangles = triangles[:, ::-1]
    return triangles, np.asarray(owners), len(counts)


def body_meshes(body, cache: UsdGeom.XformCache) -> list:
    to_body = cache.GetLocalToWorldTransform(body).GetInverse()
    groups = {}
    for prim in Usd.PrimRange(body, Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdGeom.Mesh) or UsdGeom.Imageable(prim).ComputeVisibility() == UsdGeom.Tokens.invisible:
            continue
        mesh = UsdGeom.Mesh(prim)
        points = mesh.GetPointsAttr().Get()
        if not points:
            continue
        matrix = cache.GetLocalToWorldTransform(prim) * to_body
        vertices = np.array([matrix.Transform(Gf.Vec3d(*p)) for p in points], dtype=np.float64)
        triangles, owners, faces = _triangles(mesh)
        colors = _face_colors(mesh, faces)
        for color in sorted(set(colors)):
            picked = triangles[np.array([colors[f] == color for f in owners], dtype=bool)]
            if not len(picked):
                continue
            # Only the vertices these triangles use
            used, remapped = np.unique(picked, return_inverse=True)
            group = groups.setdefault(color, {"vertices": [], "faces": [], "count": 0})
            group["faces"].append(remapped.reshape(-1, 3) + group["count"])
            group["vertices"].append(vertices[used])
            group["count"] += len(used)
    out = []
    for color, group in sorted(groups.items()):
        out.append({
            "color": list(color),
            "vertices": _b64(np.concatenate(group["vertices"]).astype("<f4")),
            "faces": _b64(np.concatenate(group["faces"]).astype("<u4")),
            "triangles": int(sum(len(f) for f in group["faces"])),
        })
    return out


def _frame(position, rotation) -> Gf.Matrix4d:
    return Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Quatd(rotation))) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(position))


def finger_joints(root) -> dict:
    """{body: joint} of the prismatic joints from base_link: the axis in base_link's frame."""
    joints = {}
    for prim in Usd.PrimRange(root):
        if not prim.IsA(UsdPhysics.PrismaticJoint):
            continue
        joint = UsdPhysics.PrismaticJoint(prim)
        body0 = joint.GetBody0Rel().GetTargets()[0].name
        body1 = joint.GetBody1Rel().GetTargets()[0].name
        if body0 != "base_link":
            raise ValueError(f"{prim.GetPath()}: from {body0}, not base_link")
        frame0 = _frame(joint.GetLocalPos0Attr().Get(), joint.GetLocalRot0Attr().Get())
        frame1 = _frame(joint.GetLocalPos1Attr().Get(), joint.GetLocalRot1Attr().Get())
        # Where body1 is at 0: frame1 onto frame0 - the asset has its fingers in place
        rest = frame1.GetInverse() * frame0
        if not Gf.IsClose(rest, Gf.Matrix4d(1.0), 1e-6):
            raise ValueError(f"{prim.GetPath()}: {body1} is not at its joint's 0 in the asset")
        unit = {"X": Gf.Vec3d(1, 0, 0), "Y": Gf.Vec3d(0, 1, 0), "Z": Gf.Vec3d(0, 0, 1)}[joint.GetAxisAttr().Get()]
        axis = frame0.TransformDir(unit)
        joints[body1] = {
            "name": prim.GetName(),
            "axis": [round(float(v), 6) for v in axis],
            "lower": float(joint.GetLowerLimitAttr().Get()),
            "upper": float(joint.GetUpperLimitAttr().Get()),
        }
    return joints


def main() -> None:
    source, target = sys.argv[1], sys.argv[2]
    stage = Usd.Stage.Open(source)
    if UsdGeom.GetStageMetersPerUnit(stage) != 1.0 or UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z:
        raise ValueError("expected metres and z up")
    root = stage.GetDefaultPrim()
    cache = UsdGeom.XformCache()
    joints = finger_joints(root)
    bodies = []
    for name in BODIES:
        body = root.GetChild(name)
        if not body:
            raise ValueError(f"{name} missing below {root.GetPath()}")
        entry = {"name": name, "meshes": body_meshes(body, cache)}
        if name in joints:
            entry["joint"] = joints[name]
        bodies.append(entry)
    data = {
        "source": f"{source.rsplit('/', 1)[-1]} (Isaac Sim asset, web/scripts/export_hand_e.py)",
        "units": "m, z up; each body in its own frame, which is base_link's at joint 0",
        "bodies": bodies,
    }
    with open(target, "w") as f:
        json.dump(data, f, separators=(",", ":"))
    for body in bodies:
        print(body["name"], sum(m["triangles"] for m in body["meshes"]), "triangles,",
              len(body["meshes"]), "colours", body.get("joint", ""))


if __name__ == "__main__":
    main()
