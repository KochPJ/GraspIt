import numpy as np
import cv2 
from copy import deepcopy
import open3d as o3d
from pathlib import Path
from scipy.spatial.transform import Rotation as R

def project_points(pts3d, R, t, K):
    """pts3d: (N,3) in meters (object frame). R:(3,3), t:(3,) mm. K:(3,3).
    Returns (N,2) pixel coords."""
    t_m = np.asarray(t, dtype=np.float64) / 1000.0        # mm -> m
    cam = (np.asarray(R) @ pts3d.T).T + t_m[None, :]      # (N,3)
    cam = cam[cam[:, 2] > 1e-6]                           # drop points behind cam
    proj = (K @ cam.T).T
    proj = proj[:, :2] / proj[:, 2:3]
    return proj


def draw_bbox_3d(img, model_points, R, t, K, color=(0, 255, 0), thickness=2):
    """Draw the object's 3D bounding box edges projected into the image."""
    mn, mx = model_points.min(0), model_points.max(0)
    corners = np.array([[x, y, z]
                        for x in (mn[0], mx[0])
                        for y in (mn[1], mx[1])
                        for z in (mn[2], mx[2])], dtype=np.float64)  # (8,3)

    t_m = np.asarray(t) / 1000.0
    cam = (np.asarray(R) @ corners.T).T + t_m[None, :]
    proj = (K @ cam.T).T
    proj = (proj[:, :2] / proj[:, 2:3]).astype(int)

    # 8-corner cube edges (ordering matches the loop above)
    edges = [(0,1),(0,2),(1,3),(2,3),          # one face
             (4,5),(4,6),(5,7),(6,7),          # opposite face
             (0,4),(1,5),(2,6),(3,7)]          # connectors
    for a, b in edges:
        cv2.line(img, tuple(proj[a]), tuple(proj[b]), color, thickness, cv2.LINE_AA)
    return img


def draw_pose_axes(img, R, t, K, length=0.05, thickness=2):
    """Draw XYZ axes at the object origin (length in meters)."""
    axes = np.float64([[0,0,0],[length,0,0],[0,length,0],[0,0,length]])
    t_m = np.asarray(t) / 1000.0
    cam = (np.asarray(R) @ axes.T).T + t_m[None, :]
    proj = (K @ cam.T).T
    proj = (proj[:, :2] / proj[:, 2:3]).astype(int)
    o, x, y, z = proj
    cv2.line(img, tuple(o), tuple(x), (0,0,255), thickness, cv2.LINE_AA)   # X red
    cv2.line(img, tuple(o), tuple(y), (0,255,0), thickness, cv2.LINE_AA)   # Y green
    cv2.line(img, tuple(o), tuple(z), (255,0,0), thickness, cv2.LINE_AA)   # Z blue
    return img


def draw_model_overlay(img, model_points, R, t, K, color=(0,255,0), alpha=0.5):
    """Splat projected model points as a translucent mask (dense overlay)."""
    proj = project_points(model_points, R, t, K).astype(int)
    h, w = img.shape[:2]
    m = (proj[:,0]>=0)&(proj[:,0]<w)&(proj[:,1]>=0)&(proj[:,1]<h)
    proj = proj[m]
    layer = img.copy()
    for u, v in proj:
        cv2.circle(layer, (int(u),int(v)), 1, color, -1)
    return cv2.addWeighted(layer, alpha, img, 1-alpha, 0)

def visualize_view(image_bgr, K, dets_results, model_points,
                   score_thresh=0.3, mode="bbox", save_path=None):
    """
    image_bgr    : HxWx3 uint8 (BGR for cv2)
    dets_results : list of {"score","R","t"} for this (obj, view)
    mode         : "bbox" | "axes" | "overlay" | "all"
    """
    vis = image_bgr.copy()
    for det in dets_results:
        if det["score"] < score_thresh:
            continue
        R = np.asarray(det["R"]).reshape(3, 3)
        t = np.asarray(det["t"]).reshape(3)

        if mode in ("bbox", "all"):
            vis = draw_bbox_3d(vis, model_points, R, t, K)
        if mode in ("axes", "all"):
            vis = draw_pose_axes(vis, R, t, K)
        if mode in ("overlay", "all"):
            vis = draw_model_overlay(vis, model_points, R, t, K)

        # score label at projected origin
        o = project_points(np.zeros((1,3)), R, t, K)
        if len(o):
            u, v = o[0].astype(int)
            cv2.putText(vis, f"{det['score']:.2f}", (u, v-8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,255), 1, cv2.LINE_AA)

    if save_path:
        cv2.imwrite(save_path, vis)
    return vis

def visualize_averaged_poses(
    pcd,
    object_ids,
    q_BO,
    t_BO,
    meshes=None,
    mesh_scale=1e-3,
    frame_size=0.05,
):
    """
    Visualize averaged object poses in a base-frame point cloud.

    Parameters
    ----------
    pcd : open3d.geometry.PointCloud or path-like
        Point cloud expressed in the base frame, in metres.
    object_ids : (N,)
        Object ID for each averaged pose.
    q_BO : (N, 4)
        Object-to-base quaternions in SciPy xyzw convention.
    t_BO : (N, 3)
        Object-to-base translations in metres.
    meshes : dict, optional
        Mapping from object ID to an Open3D mesh or mesh file path.
        Meshes are assumed to use their object/model coordinate frame.
    mesh_scale : float
        Mesh-unit to point-cloud-unit scale. Use 1e-3 for mm -> m.
    frame_size : float
        Size of each displayed coordinate frame, in metres.
    """
    if isinstance(pcd, (str, Path)):
        pcd = o3d.io.read_point_cloud(str(pcd))

    if not isinstance(pcd, o3d.geometry.PointCloud):
        raise TypeError("pcd must be an Open3D PointCloud or a file path.")

    object_ids = np.asarray(object_ids)
    q_BO = np.asarray(q_BO, dtype=np.float64)
    t_BO = np.asarray(t_BO, dtype=np.float64)

    n = len(object_ids)

    if q_BO.shape != (n, 4):
        raise ValueError(f"Expected q_BO shape {(n, 4)}, got {q_BO.shape}.")
    if t_BO.shape != (n, 3):
        raise ValueError(f"Expected t_BO shape {(n, 3)}, got {t_BO.shape}.")

    q_norms = np.linalg.norm(q_BO, axis=1)

    if np.any(~np.isfinite(q_norms)) or np.any(q_norms < 1e-12):
        raise ValueError("Invalid quaternion encountered.")

    q_BO = q_BO / q_norms[:, None]

    geometries = [deepcopy(pcd)]

    colors = [
        [1.0, 0.2, 0.2],
        [0.2, 1.0, 0.2],
        [0.2, 0.4, 1.0],
        [1.0, 0.8, 0.2],
        [1.0, 0.2, 1.0],
        [0.2, 1.0, 1.0],
    ]

    for index, (object_id, quaternion, translation) in enumerate(
        zip(object_ids, q_BO, t_BO)
    ):  
        
        T_BO = np.eye(4, dtype=np.float64)
        T_BO[:3, :3] = R.from_quat(quaternion).as_matrix()
        T_BO[:3, 3] = translation

        coordinate_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(
            size=frame_size
        )
        coordinate_frame.transform(T_BO)
        geometries.append(coordinate_frame)

        if meshes is None or object_id not in meshes:
            continue

        mesh_source = meshes[object_id]

        if isinstance(mesh_source, (str, Path)):
            mesh = o3d.io.read_triangle_mesh(str(mesh_source))
        elif isinstance(mesh_source, o3d.geometry.TriangleMesh):
            mesh = deepcopy(mesh_source)
        else:
            raise TypeError(
                f"Mesh for object {object_id!r} must be a path "
                "or Open3D TriangleMesh."
            )

        if mesh.is_empty():
            raise ValueError(f"Mesh for object {object_id!r} is empty.")

        # Scale about the model origin so its object frame is preserved.
        mesh.scale(mesh_scale, center=(0.0, 0.0, 0.0))
        mesh.compute_vertex_normals()
        mesh.paint_uniform_color(colors[index % len(colors)])

        # Transform mesh from object coordinates into the base frame.
        mesh.transform(T_BO)
        geometries.append(mesh)

    o3d.visualization.draw_geometries(
        geometries,
        window_name="Averaged object poses",
        width=1280,
        height=720,
    )

def visualize_icp_pose(
        pcd, 
        mesh_source,
        T_BO,
        frame_size=0.05,
        mesh_scale=1e-3
):
    geometries = [deepcopy(pcd)]
    
    colors = [
        [1.0, 0.2, 0.2],
        [0.2, 1.0, 0.2],
        [0.2, 0.4, 1.0],
        [1.0, 0.8, 0.2],
        [1.0, 0.2, 1.0],
        [0.2, 1.0, 1.0],
    ]
    mesh = deepcopy(mesh_source)
    coordinate_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(
                size=frame_size
            )
    coordinate_frame.transform(T_BO)
    geometries.append(coordinate_frame)
    mesh.scale(mesh_scale, center=(0.0, 0.0, 0.0))
    mesh.compute_vertex_normals()
    mesh.paint_uniform_color([0.0, 1.0, 0.0])

    # Transform mesh from object coordinates into the base frame.
    mesh.transform(T_BO)
    geometries.append(mesh)

    o3d.visualization.draw_geometries(
        geometries,
        window_name="Pose after ICP",
        width=1280,
        height=720,
    )
        