from __future__ import annotations

import json
import logging
logger = logging.getLogger(__name__)
from scipy.spatial.transform import Rotation as R
import json
from typing import Hashable, Mapping, Sequence

import numpy as np

def make_transform(rotation, translation) -> np.ndarray:
    """Build a 4x4 homogeneous transform.

    Args:
        rotation: 3x3 rotation matrix, or scipy Rotation, or quaternion [x,y,z,w].
        translation: length-3 translation (in meters).
    Returns:
        4x4 homogeneous transform matrix.
    """
    T = np.eye(4)
    if isinstance(rotation, R):
        Rm = rotation.as_matrix()
    else:
        rotation = np.asarray(rotation)
        if rotation.shape == (3, 3):
            Rm = rotation
        elif rotation.shape == (4,):  # quaternion [x, y, z, w]
            Rm = R.from_quat(rotation).as_matrix()
        else:
            raise ValueError(f"Unsupported rotation shape: {rotation.shape}")
    T[:3, :3] = Rm
    T[:3, 3] = np.asarray(translation, dtype=float).ravel()
    return T

def load_intrinsics(path):
    """Loads camera intrinsics for given scene_path
    Args:
        path: path to json file with camera intrinsics per scene
    Returns:
        (fx, fy, cx, cy)
    """
    with open(path, "r") as f:
        meta_data = json.load(f)
        intrinsics = meta_data["image"]["intrinsics"]
        fx, fy, cx, cy = intrinsics["fx"], intrinsics["fy"], intrinsics["ppx"], intrinsics["ppy"]
        return (fx, fy, cx, cy)

def invert_transform(T: np.ndarray) -> np.ndarray:
    """Efficient inverse of a rigid 4x4 transform."""
    Rm = T[:3, :3]
    t = T[:3, 3]
    Ti = np.eye(4)
    Ti[:3, :3] = Rm.T
    Ti[:3, 3] = -Rm.T @ t
    return Ti

def camera_to_base(T_tcp_base: np.ndarray, T_cam_tcp: np.ndarray) -> np.ndarray:
    """Compose the eye-in-hand chain: camera frame -> robot base frame.

    Args:
        T_tcp_base: 4x4, TCP/flange pose in base (from robot FK), per view.
        T_cam_tcp:  4x4, camera pose in TCP frame (hand-eye calib), constant.
    Returns:
        T_cam_base: 4x4, camera pose in base frame.
    """
    return T_tcp_base @ T_cam_tcp

def pose_to_hmat(pos: np.ndarray, quat: np.ndarray):
    """Return 4x4 matrix from position and (x, y, z, w) - quaternion

    Args: 
        pos: 3x1 matrix with translation
        quat: 4x1 (x, y, z, w) rotation quaternion
    Returns:
        4x4 pose
    """
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R.from_quat(quat).as_matrix()
    T[:3, 3] = pos
    return T

def eye_in_hand():
    """Returns static hand-eye-calib for camera and scene
    Args: 

    Returns: 4x4 transformation matrix
    """
    h_t = np.array([-0.006056, 0.0907, 0.080564])
    h_quat = np.array([0.086947, -0.002139, -0.010563, 0.99615])
    return pose_to_hmat(h_t, h_quat)

def build_scene_camera_poses(tcp_poses_base, T_cam_tcp):
    """Compute T_cam^base for every view of a scene.

    Args:
        tcp_poses_base: list of N 4x4 TCP-in-base transforms (from robot logs/FK).
        T_cam_tcp:      4x4 hand-eye calibration (constant).
    Returns:
        list of N 4x4 camera-in-base transforms.
    """
    return [camera_to_base(T_tcp_base, T_cam_tcp) for T_tcp_base in tcp_poses_base]

def object_pose_in_base(T_obj_cam: np.ndarray, T_cam_base: np.ndarray) -> np.ndarray:
    """Transform an object pose from camera frame to base frame."""
    return T_cam_base @ T_obj_cam

def load_extrinsics(json_path: str) -> np.ndarray:
    """Load extrinsic camera pose in camera frame"""
    with open(json_path, "r") as f:
        meta_data = json.load(f)
    pos_m = meta_data["flange"]["position_m"]
    rot_m = meta_data["flange"]["quat_xyzw"]
    T_cam = make_transform(rot_m, pos_m)

    return camera_to_base(T_cam, eye_in_hand())


"""E-optimal view selection for a fixed set of camera poses.

views : Mapping[key, {"T_BC": (4,4) ndarray, ...}]  or  Sequence[{"T_BC": ...}]
        T_BC = camera -> robot base transform.

Objective: maximize lambda_min of the normalized triangulation information
matrix  M = (1/sum_w) * sum_i w_i * (I - d_i d_i^T),  where d_i is the unit
viewing ray. (I - d d^T) is the projector onto directions *orthogonal* to the
ray, i.e. the directions that view i actually constrains. Maximizing the
smallest eigenvalue = E-optimal design = strengthen the weakest axis.
"""


# --------------------------------------------------------------------------- #
# helpers
# --------------------------------------------------------------------------- #
def _stack_poses(views) -> tuple[list[Hashable], np.ndarray]:
    """Return (keys, T) with T of shape (N, 4, 4)."""
    items = list(views.items()) if isinstance(views, Mapping) else list(enumerate(views))
    keys, mats = [], []
    for k, v in items:
        T = np.asarray(v["T_BC"] if isinstance(v, Mapping) else v, dtype=float)
        if T.shape != (4, 4):
            raise ValueError(f"view {k!r}: T_BC must be (4,4), got {T.shape}")
        keys.append(k)
        mats.append(T)
    if len(keys) < 3:
        raise ValueError("need at least 3 views")
    return keys, np.stack(mats)


def estimate_scene_center(T: np.ndarray) -> np.ndarray:
    """Least-squares intersection of all optical axes (good for a sweep)."""
    c = T[:, :3, 3]
    d = T[:, :3, 2]
    d = d / np.linalg.norm(d, axis=1, keepdims=True)
    P = np.eye(3)[None] - d[:, :, None] * d[:, None, :]      # (N,3,3)
    A = P.sum(axis=0)
    b = np.einsum("nij,nj->i", P, c)
    return np.linalg.lstsq(A, b, rcond=None)[0]


def view_rays(
    T: np.ndarray,
    scene_center: np.ndarray | None = None,
    direction_mode: str = "to_center",
) -> tuple[np.ndarray, np.ndarray]:
    """Return (unit directions (N,3), scene_center (3,))."""
    c = T[:, :3, 3]
    if scene_center is None:
        scene_center = estimate_scene_center(T)
    scene_center = np.asarray(scene_center, dtype=float).reshape(3)

    if direction_mode == "to_center":
        d = scene_center - c
    elif direction_mode == "optical_axis":
        d = T[:, :3, 2]
    else:
        raise ValueError("direction_mode must be 'to_center' or 'optical_axis'")

    n = np.linalg.norm(d, axis=1, keepdims=True)
    if np.any(n < 1e-12):
        raise ValueError("degenerate viewing direction (camera at scene center?)")
    return d / n, scene_center


def fps_subset_deterministic(views, n, preselected=(), candidates=None):
    """Angular farthest-point sampling. Deterministic seed = most
    mutually-separated pair, so no RNG enters the versioned subset."""
    keys, T = _stack_poses(views)

    if len(keys) < n:
        n = len(keys)

    k2i = {k: i for i, k in enumerate(keys)}
    d, center = view_rays(T)

    pool = np.array([k2i[k] for k in candidates]) if candidates is not None \
           else np.arange(len(keys))
    sel = [k2i[k] for k in preselected]

    if not sel:                                   # seed: widest pair in pool
        C = d[pool] @ d[pool].T
        i, j = np.unravel_index(np.argmin(C), C.shape)
        sel = [int(pool[i]), int(pool[j])]

    ang = lambda a, b: np.degrees(np.arccos(np.clip(a @ b, -1, 1)))
    dist = np.min([ang(d[pool], d[s]) for s in sel], axis=0)

    while len(sel) < n:
        dist[np.isin(pool, sel)] = -1
        # tie-break on lowest view index -> fully reproducible
        best_local = int(np.lexsort((pool, -dist))[0])
        s = int(pool[best_local])
        sel.append(s)
        dist = np.minimum(dist, ang(d[pool], d[s]))

    M = (np.eye(3)[None] - d[sel][:, :, None] * d[sel][:, None, :]).mean(axis=0)
    ev = np.linalg.eigvalsh(M)
    return {
        "keys": [keys[i] for i in sel],
        "indices": sorted(sel),
        "isotropy": float(ev[0] / (2 / 3)),
        "cond": float(ev[2] / ev[0]),
        "scene_center": center,
    }


def save_subset(result: dict, path: str, *, meta: dict | None = None) -> None:
    payload = {
        "version": 1,
        "method": "greedy_e_optimal_lambda_min",
        "n_views": len(result["indices"]),
        "view_keys": [str(k) for k in result["keys"]],
        "indices": [int(i) for i in result["indices"]],
        "scene_center": [float(x) for x in result["scene_center"]],
        "eigvals_subset": [float(x) for x in result["eigvals_subset"]],
        "efficiency": float(result["efficiency"]),
        "cond_subset": float(result["cond_subset"]),
        **(meta or {}),
    }
    with open(path, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2)

def spread_stats(views, subset_keys):
    keys, T = _stack_poses(views)
    k2i = {k: i for i, k in enumerate(keys)}
    d, _ = view_rays(T)
    ds = d[[k2i[k] for k in subset_keys]]
    C = np.clip(ds @ ds.T, -1, 1)
    ang = np.degrees(np.arccos(C))
    np.fill_diagonal(ang, np.inf)
    nn = ang.min(axis=1)
    return {
        "min_pair_deg": float(nn.min()),
        "median_nn_deg": float(np.median(nn)),
        "n_pairs_under_10deg": int((ang < 10).sum() // 2),
        "n_pairs_under_15deg": int((ang < 15).sum() // 2),
    }

def fps_subset(views, n, seed=0):
    keys, T = _stack_poses(views)
    d, _ = view_rays(T)
    rng = np.random.default_rng(seed)
    sel = [int(rng.integers(len(keys)))]
    dist = np.degrees(np.arccos(np.clip(d @ d[sel[0]], -1, 1)))
    for _ in range(n - 1):
        i = int(np.argmax(dist))
        sel.append(i)
        dist = np.minimum(dist, np.degrees(np.arccos(np.clip(d @ d[i], -1, 1))))
    return [keys[i] for i in sel]
    