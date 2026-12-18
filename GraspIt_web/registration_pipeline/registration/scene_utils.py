import glob
import os
import json

import open3d as o3d
import numpy as np
import matplotlib.pyplot as plt

from copy import deepcopy

import cam_utils as c_utils


def build_fused_scene_tsdf(views, T_cam_tcp,
                           voxel_length_m=0.003,
                           sdf_trunc_m=0.012,
                           depth_scale_to_m=10000.0,
                           depth_trunc_m=0.5):
    """Fuse all RGBD views of a scene into a base-frame TSDF reconstruction.

    Args:
        views: list of dicts with keys:
               'color'      HxWx3 uint8 RGB
               'depth'      HxW raw depth (e.g. uint16 mm)
               'intrinsics' open3d.camera.PinholeCameraIntrinsic
               'T_tcp_base' 4x4 TCP-in-base (from FK)
        T_cam_tcp: 4x4 hand-eye calibration (constant).
        voxel_length_m: TSDF voxel size (meters)
        sdf_trunc_m:    truncation distance (meters)
        depth_scale_to_m: raw-units-per-meter
        depth_trunc_m: discard depth beyond this (meters).
    Returns:
        (mesh, pcd): extracted TriangleMesh and PointCloud, both in base frame.
    """
    volume = o3d.pipelines.integration.ScalableTSDFVolume(
        voxel_length=voxel_length_m,
        sdf_trunc=sdf_trunc_m,
        color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8,
    )

    for v in views:
        intr = v['intrinsics']

        rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
            o3d.geometry.Image(np.ascontiguousarray(v['color'])),
            o3d.geometry.Image(np.ascontiguousarray(v['depth'])),
            depth_scale=depth_scale_to_m,
            depth_trunc=depth_trunc_m,
            convert_rgb_to_intensity=False,
        )

        # TSDF integrate() expects the EXTRINSIC = T_base_cam = world->camera,
        # i.e. the inverse of our camera-in-base transform.
        T_cam_base = v['T_tcp_base'] @ T_cam_tcp
        extrinsic = np.linalg.inv(T_cam_base)   # T_base_cam

        volume.integrate(rgbd, intr, extrinsic)

    mesh = volume.extract_triangle_mesh()
    mesh.compute_vertex_normals()

    pcd = volume.extract_point_cloud()
    return mesh, pcd

def backproject_view(view, T_cam_tcp, depth_scale_to_m=10000.0,
                     depth_trunc_m=0.6, voxel_size_m=0.003):
    """Back-project a single view into a base-frame point cloud."""
    intr  = view['intrinsics']
    rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
        o3d.geometry.Image(np.ascontiguousarray(view['color'])),
        o3d.geometry.Image(np.ascontiguousarray(view['depth'])),
        depth_scale=depth_scale_to_m, depth_trunc=depth_trunc_m,
        convert_rgb_to_intensity=False,
    )
    pcd = o3d.geometry.PointCloud.create_from_rgbd_image(rgbd, intr)
    T_cam_base = view['T_tcp_base'] @ T_cam_tcp
    pcd.transform(T_cam_base)
    return pcd.voxel_down_sample(voxel_size_m)


def parse_scene(scene_path: str, order=None):
    """parse scene directory for scene fusion

    Args:
        scene_path: relative path to scene directory
    
    Returns:
        views: list of dicts with keys:
               'color'      HxWx3 uint8 RGB
               'depth'      HxW raw depth (e.g. uint16 mm)
               'intrinsics' open3d.camera.PinholeCameraIntrinsic
               'T_tcp_base' 4x4 TCP-in-base (from FK)
    """
    
    n_frame = np.array(sorted(glob.glob(os.path.join(scene_path, "cam_*.png"))))
    n_depth = np.array(sorted(glob.glob(os.path.join(scene_path, "depth_*.png"))))
    n_json = np.array(sorted(glob.glob(os.path.join(scene_path, "*[0-9].json"))))
    if order is not None:
        n_frame = n_frame[order]
        n_depth = n_depth[order]
        n_json = n_json[order]

    views = []
    for frame, depth, _json in zip(n_frame, n_depth, n_json):
        rgb = o3d.io.read_image(frame)
        depth = np.array(o3d.io.read_image(depth))
        depth[depth < 0.1 * 10000] = 0
        depth = o3d.geometry.Image(depth)
        with open(_json, "r") as f:
            meta_data = json.load(f)
            
            flange_pos = meta_data["flange"]["position_m"]
            flange_quat = meta_data["flange"]["quat_xyzw"]
            flange = c_utils.pose_to_hmat(flange_pos, flange_quat)

            T_tcp_base = flange
            fx, fy, cx, cy = c_utils.load_intrinsics(_json)
            intrinsics = o3d.camera.PinholeCameraIntrinsic(
                width=1280,
                height=720,
                fx=fx,
                fy=fy,
                cx=cx,
                cy=cy
            )
            T_cam_base = c_utils.load_extrinsics(_json)
            views.append({"color": rgb,
                          "depth": depth,
                          "intrinsics": intrinsics,
                          "T_tcp_base": T_tcp_base})
    return views

def detect_pose_outliers(views, T_cam_tcp, voxel_size_m=0.003):
    """Leave-one-out consistency score per view.

    Returns a list of dicts with per-view distance statistics (mm).
    High median/p90 => likely faulty pose.
    """
    # pre-compute each view's base-frame cloud once
    clouds = [backproject_view(v, T_cam_tcp, voxel_size_m=voxel_size_m)
              for v in views]
    results = []
    for i in range(len(clouds)):
        # reference = all other views merged
        ref = o3d.geometry.PointCloud()
        for j, c in enumerate(clouds):
            if j != i:
                ref += c
        ref = ref.voxel_down_sample(voxel_size_m)

        d = np.asarray(clouds[i].compute_point_cloud_distance(ref))
        results.append({
            "view": i,
            "median_mm": float(np.median(d) * 1000),
            "p90_mm": float(np.percentile(d, 90) * 1000),
            "mean_mm": float(d.mean() * 1000),
        })
    return results

def flag_outliers(results, k_mad=3.5):
    """Flag views whose median distance is an outlier via robust MAD.

    k_mad ~ 3.5 is a common threshold; lower = stricter.
    """
    med = np.array([r["median_mm"] for r in results])
    center = np.median(med)
    mad = np.median(np.abs(med - center)) + 1e-9
    scores = 0.6745 * (med - center) / mad  # robust z-score
    for r, s in zip(results, scores):
        r["robust_z"] = float(s)
        r["outlier"] = bool(s > k_mad)
    return results


def visualize_scene(fused, frame_size_m=0.1):
    base_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=frame_size_m)
    o3d.visualization.draw_geometries([fused, base_frame])

def build_scene_pcd(path, load_pcd=False, save_pcd=False, ret=False, vis=True, order=None):
    if load_pcd:
        pcd = o3d.io.read_point_cloud(os.path.join(path, "pcd.ply"))
    else:
        views = parse_scene(path, order)
        results = detect_pose_outliers(views, c_utils.eye_in_hand())
        results = flag_outliers(results, k_mad=6.)

        for r in sorted(results, key=lambda x: -x["median_mm"]):
            tag = "  <-- OUTLIER" if r["outlier"] else ""
            print(f"view {r['view']:2d}: median={r['median_mm']:6.2f} mm  "
                f"p90={r['p90_mm']:6.2f} mm  z={r['robust_z']:+5.2f}{tag}")

        good_views = [v for v, r in zip(views, results) if not r["outlier"]]
        mesh, pcd = build_fused_scene_tsdf(good_views, c_utils.eye_in_hand())

    if vis:
        visualize_scene(pcd)
    if save_pcd:
        o3d.io.write_point_cloud(filename= os.path.join(path, "pcd.ply"), pointcloud=pcd)
    if ret:
        return pcd

def refine_pose_icp(
    mesh,
    scene_pcd,
    T_BO_init,
    mesh_scale=1e-3,
    crop_margin_m=0.04,
    voxel_size_m=0.003,
    coarse_distance_m=0.02,
    fine_distance_m=0.007,
    sample_count=10000,
):
    """
    Refine an object-to-base pose using cropped, multi-stage ICP.

    Parameters
    ----------
    mesh : open3d.geometry.TriangleMesh
        Object mesh in its model coordinate frame.
    scene_pcd : open3d.geometry.PointCloud
        Scene point cloud in the base frame and metres.
    T_BO_init : (4, 4)
        Averaged initial object-to-base transformation.
    mesh_scale : float
        Mesh-unit to metre scale. Use 1e-3 for mm -> m.
    crop_margin_m : float
        Padding added around the initially transformed mesh.
    """
    T_BO_init = np.asarray(T_BO_init, dtype=np.float64)

    if T_BO_init.shape != (4, 4):
        raise ValueError("T_BO_init must have shape (4, 4).")

    # Prepare model point cloud in object coordinates.
    model_mesh = deepcopy(mesh)
    model_mesh.scale(mesh_scale, center=(0.0, 0.0, 0.0))
    model_mesh.compute_vertex_normals()

    source = model_mesh.sample_points_uniformly(
        number_of_points=sample_count
    )

    # Determine the target crop from the initial model placement.
    source_at_init = deepcopy(source)
    source_at_init.transform(T_BO_init)

    initial_bbox = source_at_init.get_axis_aligned_bounding_box()
    min_bound = initial_bbox.min_bound - crop_margin_m
    max_bound = initial_bbox.max_bound + crop_margin_m

    crop_bbox = o3d.geometry.AxisAlignedBoundingBox(
        min_bound=min_bound,
        max_bound=max_bound,
    )

    target = scene_pcd.crop(crop_bbox)

    if len(target.points) < 20:
        raise ValueError(
            f"ICP crop contains too few points: {len(target.points)}."
        )

    # Downsample both clouds.
    source_ds = source.voxel_down_sample(voxel_size_m)
    target_ds = target.voxel_down_sample(voxel_size_m)

    if len(source_ds.points) < 20 or len(target_ds.points) < 20:
        raise ValueError("Too few points remain after voxel downsampling.")

    normal_radius = 3.0 * voxel_size_m
    normal_parameters = o3d.geometry.KDTreeSearchParamHybrid(
        radius=normal_radius,
        max_nn=30,
    )

    source_ds.estimate_normals(normal_parameters)
    target_ds.estimate_normals(normal_parameters)

    # Coarse point-to-point ICP is less dependent on normal quality.
    coarse = o3d.pipelines.registration.registration_icp(
        source_ds,
        target_ds,
        coarse_distance_m,
        T_BO_init,
        o3d.pipelines.registration.TransformationEstimationPointToPoint(),
        o3d.pipelines.registration.ICPConvergenceCriteria(
            max_iteration=50
        ),
    )

    # Fine point-to-plane refinement.
    fine = o3d.pipelines.registration.registration_icp(
        source_ds,
        target_ds,
        fine_distance_m,
        coarse.transformation,
        o3d.pipelines.registration.TransformationEstimationPointToPlane(),
        o3d.pipelines.registration.ICPConvergenceCriteria(
            max_iteration=50
        ),
    )

    return {
        "T_BO_refined": fine.transformation,
        "fitness": fine.fitness,
        "inlier_rmse_m": fine.inlier_rmse,
        "target_crop": target,
        "crop_bbox": crop_bbox,
        "coarse_result": coarse,
        "fine_result": fine,
    }

if __name__ == "__main__":
    build_scene_pcd(os.path.expanduser("~/RegistrationPipeline/Data/scenes/scene_0003"))