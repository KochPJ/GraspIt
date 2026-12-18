from scipy.spatial.transform import Rotation as R
import numpy as np


def construct_arrays(ism_raw, pem_raw, obj_map, batch_dir):
    obj_ids = []
    view_ids = []
    q_cf = []
    t_cf = []
    ism_scores = []
    pem_scores = []
    T_bc = []

    for obj in pem_raw:
        obj_ism = ism_raw[obj]
        obj_pem = pem_raw[obj]

        for view in obj_pem:

            view_pem = obj_pem[view][0]
            obj_ids.append(obj_map[obj])
            view_ids.append(int(view.split("_")[-1]))

            pem_scores.append(view_pem["score"])

            view_ism = max(obj_ism[view], key=lambda d: d["score"])
            ism_scores.append(view_ism["score"])
            q_cf.append(R.from_matrix(view_pem["R"]).as_quat())
            t_cf.append(np.array(view_pem["t"]).reshape(3))
            T_bc.append(batch_dir[view]["T_BC"])

    arrays = {
        "obj_ids": np.asarray(obj_ids),
        "view_ids": np.asarray(view_ids),
        "q_cf": np.asarray(q_cf),
        "t_cf": np.asarray(t_cf),
        "ism_scores": np.asarray(ism_scores),
        "pem_scores": np.asarray(pem_scores),
        "T_bc": np.asarray(T_bc)
    }
    return arrays

def transform_poses_to_base(arrays):
    T_bc = np.asarray(arrays["T_bc"], dtype=np.float64)
    q_CO = np.asarray(arrays["q_cf"], dtype=np.float64)
    t_CO = np.asarray(arrays["t_cf"], dtype=np.float64) * 1e-3

    n = q_CO.shape[0]

    T_bc[:, :3, 3]

    if T_bc.shape != (n, 4, 4):
        raise ValueError(
            f"Expected T_bc shape {(n, 4, 4)}, got {T_bc.shape}."
        )
    if q_CO.shape != (n, 4):
        raise ValueError(
            f"Expected q_cf shape {(n, 4)}, got {q_CO.shape}."
        )
    if t_CO.shape != (n, 3):
        raise ValueError(
            f"Expected t_cf shape {(n, 3)}, got {t_CO.shape}."
        )

    r_BC = R.from_matrix(T_bc[:, :3, :3])
    r_CO = R.from_quat(q_CO)

    r_BO = r_BC * r_CO

    t_BO = r_BC.apply(t_CO) + T_bc[:, :3, 3]

    result = arrays.copy()
    result["q_BO"] = r_BO.as_quat()
    result["t_BO"] = t_BO
    return result

def select_pose_consensus(
    translations,
    quaternions,
    raw_weights=None,
    translation_threshold_mm=30.0,
    rotation_threshold_deg=15.0,
):
    t = np.asarray(translations, dtype=np.float64)
    q = np.asarray(quaternions, dtype=np.float64)

    n = len(t)

    if t.shape != (n, 3):
        raise ValueError(f"Expected translations with shape {(n, 3)}.")
    if q.shape != (n, 4):
        raise ValueError(f"Expected quaternions with shape {(n, 4)}.")
    if n == 0:
        raise ValueError("Cannot compute consensus from zero poses.")

    if raw_weights is None:
        raw_weights = np.ones(n, dtype=np.float64)
    else:
        raw_weights = np.asarray(raw_weights, dtype=np.float64)

    if raw_weights.shape != (n,):
        raise ValueError(f"Expected raw_weights with shape {(n,)}.")

    valid = (
        np.all(np.isfinite(t), axis=1)
        & np.all(np.isfinite(q), axis=1)
        & np.isfinite(raw_weights)
        & (raw_weights >= 0.0)
    )

    q_norms = np.linalg.norm(q, axis=1)
    valid &= q_norms > 1e-12

    if not np.any(valid):
        raise ValueError("No valid poses available for consensus.")

    q = q.copy()
    q[valid] /= q_norms[valid, None]

    rotations = R.from_quat(q[valid])
    valid_indices = np.flatnonzero(valid)
    t_valid = t[valid]
    w_valid = raw_weights[valid]

    m = len(valid_indices)

    # Pairwise translation distances.
    delta_t = t_valid[:, None, :] - t_valid[None, :, :]
    pair_translation = np.linalg.norm(delta_t, axis=2)

    # Pairwise angular distances.
    pair_rotation = np.zeros((m, m), dtype=np.float64)

    for i in range(m):
        relative = rotations[i].inv() * rotations
        pair_rotation[i] = np.rad2deg(relative.magnitude())

    compatible = (
        (pair_translation <= translation_threshold_mm)
        & (pair_rotation <= rotation_threshold_deg)
    )

    # Evaluate every pose as a possible consensus seed.
    best_seed = None
    best_key = None

    for seed in range(m):
        seed_inliers = compatible[seed]

        inlier_count = int(np.count_nonzero(seed_inliers))
        confidence_sum = float(np.sum(w_valid[seed_inliers]))

        normalized_translation = (
            pair_translation[seed, seed_inliers]
            / translation_threshold_mm
        )
        normalized_rotation = (
            pair_rotation[seed, seed_inliers]
            / rotation_threshold_deg
        )

        mean_residual = float(
            np.mean(normalized_translation + normalized_rotation)
        )

        key = (
            inlier_count,
            confidence_sum,
            -mean_residual,
        )

        if best_key is None or key > best_key:
            best_key = key
            best_seed = seed

    initial_inliers = compatible[best_seed]

    # Normalize weights only within the selected consensus set.
    selected_weights = w_valid[initial_inliers].copy()

    if selected_weights.sum() <= 0:
        selected_weights[:] = 1.0

    selected_weights /= selected_weights.sum()

    # Preliminary consensus pose.
    t_mean = np.sum(
        selected_weights[:, None] * t_valid[initial_inliers],
        axis=0,
    )

    r_mean = rotations[initial_inliers].mean(
        weights=selected_weights
    )

    # Re-evaluate all valid poses against the preliminary mean.
    translation_residuals_valid = np.linalg.norm(
        t_valid - t_mean,
        axis=1,
    )

    rotation_residuals_valid = np.rad2deg(
        (r_mean.inv() * rotations).magnitude()
    )

    final_inliers_valid = (
        (translation_residuals_valid <= translation_threshold_mm)
        & (rotation_residuals_valid <= rotation_threshold_deg)
    )

    # Recompute the final mean.
    final_weights = w_valid[final_inliers_valid].copy()

    if final_weights.sum() <= 0:
        final_weights[:] = 1.0

    final_weights /= final_weights.sum()

    final_t_mean = np.sum(
        final_weights[:, None] * t_valid[final_inliers_valid],
        axis=0,
    )

    final_r_mean = rotations[final_inliers_valid].mean(
        weights=final_weights
    )

    # Final residuals relative to the returned pose.
    translation_residuals_valid = np.linalg.norm(
        t_valid - final_t_mean,
        axis=1,
    )

    rotation_residuals_valid = np.rad2deg(
        (final_r_mean.inv() * rotations).magnitude()
    )

    final_mask = np.zeros(n, dtype=bool)
    final_mask[valid_indices[final_inliers_valid]] = True

    translation_residuals = np.full(n, np.nan)
    rotation_residuals = np.full(n, np.nan)
    normalized_weights = np.zeros(n)

    translation_residuals[valid_indices] = translation_residuals_valid
    rotation_residuals[valid_indices] = rotation_residuals_valid
    normalized_weights[valid_indices[final_inliers_valid]] = final_weights

    return {
        "inlier_mask": final_mask,
        "q_mean": final_r_mean.as_quat(),
        "t_mean": final_t_mean,
        "normalized_weights": normalized_weights,
        "translation_residuals_mm": translation_residuals,
        "rotation_residuals_deg": rotation_residuals,
    }