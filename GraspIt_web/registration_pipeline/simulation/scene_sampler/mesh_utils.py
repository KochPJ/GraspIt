from pxr import UsdGeom, Usd
from pxr import UsdGeom, UsdShade, Sdf, Vt
import numpy as np

def author_vertex_normals(stage, root_path, weld_tol=1e-6):
    root = stage.GetPrimAtPath(root_path)
    for p in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        if p.GetTypeName() != "Mesh":
            continue
        mesh = UsdGeom.Mesh(p)
        pts    = np.asarray(mesh.GetPointsAttr().Get(), dtype=np.float64)
        counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get(), dtype=np.int32)
        idx    = np.asarray(mesh.GetFaceVertexIndicesAttr().Get(), dtype=np.int64)
        if counts.size == 0 or counts.min() != 3 or counts.max() != 3:
            raise ValueError("triangulate first")
        tri = idx.reshape(-1, 3)

        # 1) weld coincident vertices -> smooth shading across seams
        key = np.round(pts / weld_tol).astype(np.int64)
        _, inv = np.unique(key, axis=0, return_inverse=True)

        # 2) area-weighted face normals (zero-area tris contribute nothing)
        a, b, c = pts[tri[:, 0]], pts[tri[:, 1]], pts[tri[:, 2]]
        fn = np.cross(b - a, c - a)

        acc = np.zeros((inv.max() + 1, 3))
        for k in range(3):
            np.add.at(acc, inv[tri[:, k]], fn)

        n = acc[inv]
        ln = np.linalg.norm(n, axis=1, keepdims=True)
        n = np.where(ln > 1e-20, n / np.maximum(ln, 1e-20), np.array([0.0, 0.0, 1.0]))

        mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(n.astype(np.float32)))
        mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)   # len(normals) == len(points)

        # 3) refresh extent
        mesh.CreateExtentAttr(UsdGeom.Boundable.ComputeExtentFromPlugins(
            mesh, Usd.TimeCode.Default()))

def mesh_report(stage, root_path):
    root = stage.GetPrimAtPath(root_path)
    for p in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        if p.GetTypeName() != "Mesh":
            continue
        m = UsdGeom.Mesh(p)
        pts    = np.array(m.GetPointsAttr().Get() or [])
        counts = np.array(m.GetFaceVertexCountsAttr().Get() or [])
        idx    = np.array(m.GetFaceVertexIndicesAttr().Get() or [])
        nrm    = m.GetNormalsAttr().Get()

        # degenerate / zero-area triangles
        zero = -1
        if len(counts) and counts.max() == 3 and counts.min() == 3:
            tri = idx.reshape(-1, 3)
            a, b, c = pts[tri[:, 0]], pts[tri[:, 1]], pts[tri[:, 2]]
            area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
            zero = int((area < 1e-12).sum())

        print({
            "path": str(p.GetPath()),
            "pts": len(pts),
            "faces": len(counts),
            "idx_max_vs_pts": (int(idx.max()) if len(idx) else -1, len(pts)),
            "ngons": sorted(set(counts.tolist()))[:5],
            "zero_area_tris": zero,
            "dup_verts": len(pts) - len(np.unique(pts, axis=0)) if len(pts) else 0,
            "normals": None if nrm is None else len(nrm),
            "normals_interp": m.GetNormalsInterpolation() if nrm is not None else None,
            "subdiv": m.GetSubdivisionSchemeAttr().Get(),
            "doubleSided": m.GetDoubleSidedAttr().Get(),
            "orientation": m.GetOrientationAttr().Get(),
            "extent": m.GetExtentAttr().Get(),
            "purpose": m.GetPurposeAttr().Get(),
            "subsets": len(UsdGeom.Subset.GetAllGeomSubsets(m)),
        })

SUSPECT = ("opacity", "alpha", "transmission", "transparen", "thin", "cutout", "dissolve")
def audit_materials(stage, root_path):
    root = stage.GetPrimAtPath(root_path)
    for p in Usd.PrimRange(root):
        if p.GetTypeName() != "Mesh":
            continue
        mat, rel = UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()
        print(f"\n{p.GetPath()}  ->  {mat.GetPath() if mat else None}")
        if not mat:
            continue
        for sp in Usd.PrimRange(mat.GetPrim()):
            shader = UsdShade.Shader(sp)
            if not shader:
                continue
            for inp in shader.GetInputs():
                name = inp.GetBaseName().lower()
                if any(s in name for s in SUSPECT):
                    print(f"   {sp.GetName()}.{inp.GetBaseName()} = {inp.Get()}"
                          f"{'  <-- CONNECTED' if inp.HasConnectedSource() else ''}")
                    
def kill_bogus_opacity(stage, root_path, verbose=True):
    root = stage.GetPrimAtPath(root_path)
    for p in Usd.PrimRange(root):
        if p.GetTypeName() != "Mesh":
            continue
        mat, _ = UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()
        if not mat:
            continue
        for sp in Usd.PrimRange(mat.GetPrim()):
            sh = UsdShade.Shader(sp)
            if not sh:
                continue
            for base, val in (("enable_opacity",         False),
                              ("enable_opacity_texture", False),
                              ("opacity_constant",       1.0),
                              ("opacity_threshold",      0.5)):
                inp = sh.GetInput(base)
                if inp:
                    srcs = inp.GetConnectedSources()[0]
                    if srcs:
                        inp.DisconnectSource()
                    inp.Set(val)

            tex = sh.GetInput("opacity_texture")
            if tex:
                if tex.GetConnectedSources()[0]:
                    tex.DisconnectSource()
                tex.Set(Sdf.AssetPath(""))
                tex.GetAttr().Block()      # drop the authored opinion entirely

            if verbose:
                print(f"cleaned {sp.GetPath()}")