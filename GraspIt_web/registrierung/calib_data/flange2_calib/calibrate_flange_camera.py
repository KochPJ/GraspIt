#!/usr/bin/env python3
"""Hand-eye calibration of a flange (eye-in-hand) camera from a capture of the Registrierung page
(Start + Fotos): per view NNNN.json with the flange pose base -> tool0, the camera's picture of a
fixed ChArUco board and its intrinsics.

    T_base_tool0_i · X · T_cam_board_i = Z      X = T_tool0_cam (wanted), Z = T_base_board

1. X from the classic AX = XB (cv2.calibrateHandEye, several methods), Z as the mean over the views.
2. X and Z refined together by Levenberg-Marquardt on the reprojection error of all board corners
   in all views - what the camera actually saw, rather than per-view poses.

T_A_B is B's pose in A. `base` is the UR's base frame, as in the captures.

Writes <out dir>/T_tool0_<camera>.json and prints the quality figures. With --compare X.json (or
the built-in eye_in_hand() of Registration/cam_utils.py, --compare-known) it also prints how far
another calibration's board pose lies from this one's - the board must not have moved in between.

Usage: python3 calibrate_flange_camera.py <capture dir> <out dir>
"""
import datetime
import glob
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, '/calib_data/top_camera_calib')
import calibrate_top_camera as C   # noqa: E402  pose helpers, board detection, intrinsics

SQUARES = (10, 7)              # as found for this board (calibrate_top_camera.find_board)
DICTIONARY = cv2.aruco.DICT_ARUCO_ORIGINAL
METHODS = ('TSAI', 'PARK', 'HORAUD', 'ANDREFF', 'DANIILIDIS')


def rt_to_T(rvec, t):
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(np.asarray(rvec, dtype=float).reshape(3, 1))[0]
    T[:3, 3] = np.asarray(t, dtype=float).ravel()
    return T


def T_to_rt(T):
    return cv2.Rodrigues(T[:3, :3])[0].ravel(), T[:3, 3].copy()


def charuco_detector(board):
    """Markers of ~25 px (10 mm at ~40 cm) are read only partly with OpenCV's defaults: read them on
    the image scaled up 2x, with 8 px per marker bit when unwarping and wider thresholding windows."""
    p = cv2.aruco.DetectorParameters()
    p.perspectiveRemovePixelPerCell = 8
    p.perspectiveRemoveIgnoredMarginPerCell = 0.25
    p.adaptiveThreshWinSizeMin, p.adaptiveThreshWinSizeMax, p.adaptiveThreshWinSizeStep = 5, 45, 4
    p.errorCorrectionRate = 0.8
    return cv2.aruco.CharucoDetector(board, cv2.aruco.CharucoParameters(), p)


def detect_corners(board, detector, g):
    """(obj [N x 3], img [N x 2], how) of the board corners in a picture, or None.

    All 54 inner corners from the plain chessboard detector where it finds the grid; the grid alone
    fits four orderings, and the one whose corners lie on the ChArUco corners the markers identify
    wins. Otherwise just the ChArUco corners."""
    big = cv2.resize(g, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
    ch_corners, ch_ids, _, _ = detector.detectBoard(big)
    n_ch = 0 if ch_ids is None else len(ch_ids)
    if n_ch:
        ch_corners = ch_corners.reshape(-1, 2) / 2.0
        ch_ids = ch_ids.ravel()
    nx, ny = board.getChessboardSize()
    obj_all = np.asarray(board.getChessboardCorners(), dtype=np.float64).reshape(-1, 3)
    ok, grid = cv2.findChessboardCornersSB(g, (nx - 1, ny - 1),
                                           flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
    if ok and n_ch >= 4:
        grid = grid.reshape(ny - 1, nx - 1, 2)
        best = None
        for fr in (False, True):
            for fc in (False, True):
                cand = grid[::-1] if fr else grid
                cand = (cand[:, ::-1] if fc else cand).reshape(-1, 2)
                err = float(np.median(np.linalg.norm(cand[ch_ids] - ch_corners, axis=1)))
                if best is None or err < best[0]:
                    best = (err, cand)
        if best[0] < 3.0:
            return obj_all, np.ascontiguousarray(best[1], dtype=np.float64), f'grid 54, markers {n_ch}'
    if n_ch >= C.MIN_CORNERS:
        return obj_all[ch_ids], ch_corners.astype(np.float64), f'ChArUco {n_ch}'
    return None


def pnp(obj, img, K, dist):
    ok, rvec, tvec = cv2.solvePnP(obj, img, K, dist, flags=cv2.SOLVEPNP_IPPE)
    rvec, tvec = cv2.solvePnPRefineLM(obj, img, K, dist, rvec, tvec)
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, dist)
    rms = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))
    return rt_to_T(rvec, tvec), rms


def load_views(capture, board):
    views = []
    detector = charuco_detector(board)
    for path in sorted(glob.glob(os.path.join(capture, '[0-9]' * 4 + '.json'))):
        name = os.path.basename(path)[:4]
        with open(path) as f:
            meta = json.load(f)
        _, g = C.gray(os.path.join(capture, meta['image']['color']))
        K, dist = C.camera(meta['image']['intrinsics'])
        found = detect_corners(board, detector, g)
        if found is None:
            print(f'  {name}: board not found')
            continue
        obj, imgp, how = found
        T_cam_board, rms = pnp(obj, imgp, K, dist)
        print(f'  {name}: {how}, PnP {rms:.2f} px, board at {1000 * np.linalg.norm(T_cam_board[:3, 3]):.0f} mm')
        views.append({
            'name': name,
            'T_base_tool0': C.pose(meta['flange']['position_m'], meta['flange']['quat_xyzw']),
            'T_cam_board': T_cam_board, 'pnp_rms': rms, 'obj': obj, 'img': imgp,
            'K': K, 'dist': dist, 'frame_id': meta['image'].get('frame_id'),
        })
    return views


def residuals(params, views):
    X = rt_to_T(params[0:3], params[3:6])
    Z = rt_to_T(params[6:9], params[9:12])
    Xi = C.inv(X)
    out = []
    for v in views:
        T = Xi @ C.inv(v['T_base_tool0']) @ Z          # T_cam_board predicted
        rvec, _ = cv2.Rodrigues(T[:3, :3])
        proj, _ = cv2.projectPoints(v['obj'], rvec, T[:3, 3], v['K'], v['dist'])
        out.append((proj.reshape(-1, 2) - v['img']).ravel())
    return np.concatenate(out)


def refine(X, Z, views, iterations=50):
    """Levenberg-Marquardt over X and Z (rotation vectors and translations), numeric Jacobian."""
    p = np.concatenate([*T_to_rt(X), *T_to_rt(Z)])
    r = residuals(p, views)
    cost = float(r @ r)
    lam = 1e-3
    for _ in range(iterations):
        J = np.empty((len(r), len(p)))
        for k in range(len(p)):
            step = 1e-6 if k % 6 < 3 else 1e-7 * 10
            dp = np.zeros_like(p)
            dp[k] = step
            J[:, k] = (residuals(p + dp, views) - residuals(p - dp, views)) / (2 * step)
        A, g = J.T @ J, J.T @ r
        improved = False
        for _ in range(10):
            delta = -np.linalg.solve(A + lam * np.diag(np.diag(A)), g)
            r_new = residuals(p + delta, views)
            cost_new = float(r_new @ r_new)
            if cost_new < cost:
                p, r, cost = p + delta, r_new, cost_new
                lam = max(lam / 3, 1e-9)
                improved = True
                break
            lam *= 4
        if not improved or np.linalg.norm(delta) < 1e-10:
            break
    # 1-sigma of X from the covariance s² (JᵀJ)⁻¹: rotation [°] and translation [mm].
    s2 = cost / max(1, len(r) - len(p))
    cov = s2 * np.linalg.inv(J.T @ J)
    sd = np.sqrt(np.diag(cov))
    sigma = (float(np.degrees(np.linalg.norm(sd[0:3]))), float(1000 * np.linalg.norm(sd[3:6])))
    return rt_to_T(p[0:3], p[3:6]), rt_to_T(p[6:9], p[9:12]), r, sigma


def board_in_base(views, X):
    Ts = [v['T_base_tool0'] @ X @ v['T_cam_board'] for v in views]
    mean = C.average(Ts)
    devs = C.deviations(Ts, mean)
    return mean, devs


def compare(label, Za, Zb):
    print(f'  {label}: board {1000 * np.linalg.norm(Za[:3, 3] - Zb[:3, 3]):.2f} mm, '
          f'{C.angle_deg(Za[:3, :3], Zb[:3, :3]):.2f}° apart')


def main():
    if len(sys.argv) < 3:
        raise SystemExit(__doc__)
    capture, out_dir = sys.argv[1], sys.argv[2]
    board = cv2.aruco.CharucoBoard(SQUARES, C.SQUARE_M, C.MARKER_M,
                                   cv2.aruco.getPredefinedDictionary(DICTIONARY))
    print(f'Capture {capture}:')
    views = load_views(capture, board)
    if len(views) < 4:
        raise SystemExit(f'only {len(views)} views with the board')
    frame = views[0]['frame_id'] or 'camera'
    camera_name = frame.replace('_color_optical_frame', '')
    Tg = [v['T_base_tool0'] for v in views]
    angles = [C.angle_deg(a[:3, :3], b[:3, :3]) for i, a in enumerate(Tg) for b in Tg[i + 1:]]
    print(f'  {len(views)} views with the board, flange rotation between pairs: '
          f'median {np.median(angles):.0f}°, max {max(angles):.0f}°')

    # 1. Classic AX = XB.
    Rg = [T[:3, :3] for T in Tg]
    tg = [T[:3, 3] for T in Tg]
    Rt = [v['T_cam_board'][:3, :3] for v in views]
    tt = [v['T_cam_board'][:3, 3] for v in views]
    classic = {}
    for m in METHODS:
        R, t = cv2.calibrateHandEye(Rg, tg, Rt, tt, method=getattr(cv2, 'CALIB_HAND_EYE_' + m))
        X = np.eye(4)
        X[:3, :3], X[:3, 3] = R, t.ravel()
        _, devs = board_in_base(views, X)
        classic[m] = (X, devs)
        print(f'  {m:10s} t = {np.round(X[:3, 3], 4).tolist()}  board spread '
              f'{np.mean([d[0] for d in devs]):.2f} mm, {np.mean([d[1] for d in devs]):.2f}°')
    start = min(classic, key=lambda m: np.mean([d[0] for d in classic[m][1]]))
    X0 = classic[start][0]
    Z0, _ = board_in_base(views, X0)

    # 2. Joint refinement on the reprojection error.
    X, Z, r, sigma = refine(X0, Z0, views)
    per_view = []
    i = 0
    for v in views:
        n = 2 * len(v['obj'])
        per_view.append(float(np.sqrt(np.mean(r[i:i + n].reshape(-1, 2) ** 2) * 2)))
        i += n
    rms = float(np.sqrt(np.mean(r.reshape(-1, 2) ** 2) * 2))
    _, devs = board_in_base(views, X)
    print(f'\nRefined (start: {start}): reprojection RMS {rms:.2f} px over {len(r) // 2} corners, '
          f'worst view {max(per_view):.2f} px ({views[int(np.argmax(per_view))]["name"]})')
    print(f'  change from {start}: {1000 * np.linalg.norm(X[:3, 3] - X0[:3, 3]):.2f} mm, '
          f'{C.angle_deg(X[:3, :3], X0[:3, :3]):.2f}°')
    print(f'  board spread {np.mean([d[0] for d in devs]):.2f} mm (max {max(d[0] for d in devs):.2f}), '
          f'{np.mean([d[1] for d in devs]):.2f}° (max {max(d[1] for d in devs):.2f})')
    print(f'  uncertainty of X (1 sigma, from the fit): {sigma[1]:.2f} mm, {sigma[0]:.3f}°')
    q = C.rot_to_quat(X[:3, :3])
    print(f'\nT_tool0_cam ({frame} in tool0):')
    print(f'  translation [m]  {np.round(X[:3, 3], 5).tolist()}')
    print(f'  quat xyzw        {np.round(q, 6).tolist()}')
    print(f'  board in base    {np.round(Z[:3, 3], 4).tolist()} m')

    os.makedirs(out_dir, exist_ok=True)
    result = {
        'created': datetime.datetime.now(datetime.timezone.utc).astimezone().isoformat(timespec='seconds'),
        'parent_frame': 'tool0',
        'child_frame': frame,
        'translation_m': X[:3, 3].tolist(),
        'quat_xyzw': q.tolist(),
        'matrix': X.tolist(),
        'T_base_board': Z.tolist(),
        'method': f'calibrateHandEye {start}, then LM on the reprojection error (X and T_base_board)',
        'stats': {
            'views_used': [v['name'] for v in views],
            'reprojection_rms_px': rms, 'reprojection_view_max_px': max(per_view),
            'board_spread_mm_mean': float(np.mean([d[0] for d in devs])),
            'board_spread_deg_mean': float(np.mean([d[1] for d in devs])),
            'flange_rotation_median_deg': float(np.median(angles)),
            'sigma_mm': sigma[1], 'sigma_deg': sigma[0],
        },
        'classic': {m: {'translation_m': classic[m][0][:3, 3].tolist(),
                        'quat_xyzw': C.rot_to_quat(classic[m][0][:3, :3]).tolist()} for m in METHODS},
        'capture': capture,
    }
    out = os.path.join(out_dir, f'T_tool0_{camera_name}.json')
    with open(out, 'w') as f:
        json.dump(result, f, indent=2)
    try:
        st = os.stat(out_dir)
        os.chown(out, st.st_uid, st.st_gid)
    except OSError:
        pass
    print(f'\nWritten: {out}')


if __name__ == '__main__':
    main()
