#!/usr/bin/env python3
"""The static top camera (D435, cam_025222070412) in the robot's base frame, from a ChArUco board
that the hand-eye-calibrated flange camera and the top camera both see.

    T_base_board = T_base_tool0 · T_tool0_cam · T_cam_board     per flange view, averaged
    T_base_top   = T_base_board · T_top_board⁻¹                 T_top_board averaged over the top images

T_A_B maps B coordinates into A (B's pose in A): T_base_top is the top camera's pose in the base
frame. `base` is the UR's base frame - the one the captures' flange poses are in (base -> tool0);
ROS/MoveIt's base_link is it turned 180° about z.

Inputs (paths inside the registrierung container, /calib_data = CALIB_DATA_DIR on the host):
    capture     a capture of the Registrierung page (Start + Fotos): per view NNNN.json with the
                flange pose, the image and its intrinsics - the flange camera cam_419122270994
    top images  the top camera's snapshots with their JSON (intrinsics) in TOP_DIR

The hand-eye calibration of the flange camera is Registration/cam_utils.py eye_in_hand() - the one
the registration uses with the same captures.

Writes into TOP_DIR: T_base_top.json, check_top_camera.png (the base frame's axes drawn into a top
image - its origin must sit at the centre of the robot's base) and check_board_<view>.png.

Usage: python3 calibrate_top_camera.py [capture dir] [top dir]
"""
import datetime
import glob
import json
import os
import sys

import cv2
import numpy as np

CAPTURE = sys.argv[1] if len(sys.argv) > 1 else '/calib_data/captures/20261208_162027_cali_15_poses'
TOP_DIR = sys.argv[2] if len(sys.argv) > 2 else '/calib_data/top_camera_calib'

# The board: 7 x 10 squares, 20 mm squares, 10 mm markers. Its dictionary and layout are found
# from the images (find_board).
SQUARES = (7, 10)
SQUARE_M = 0.020
MARKER_M = 0.010
MIN_CORNERS = 8

# Registration/cam_utils.py eye_in_hand(): the flange camera's pose in tool0.
HAND_EYE_T = [-0.006056, 0.0907, 0.080564]
HAND_EYE_Q = [0.086947, -0.002139, -0.010563, 0.99615]   # x, y, z, w

TOP_FRAME = 'cam_025222070412_color_optical_frame'
# Views off the others' mean by more than this (and 3x the median deviation) are left out.
OUTLIER_MM = 3.0
OUTLIER_DEG = 1.0


# --- poses ---------------------------------------------------------------------------------

def quat_to_rot(q):
    x, y, z, w = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rot_to_quat(R):
    """x, y, z, w with w >= 0."""
    m = R
    tr = np.trace(m)
    if tr > 0:
        s = 2 * np.sqrt(tr + 1)
        q = [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, s / 4]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2 * np.sqrt(1 + m[0, 0] - m[1, 1] - m[2, 2])
        q = [s / 4, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s]
    elif m[1, 1] > m[2, 2]:
        s = 2 * np.sqrt(1 + m[1, 1] - m[0, 0] - m[2, 2])
        q = [(m[0, 1] + m[1, 0]) / s, s / 4, (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s]
    else:
        s = 2 * np.sqrt(1 + m[2, 2] - m[0, 0] - m[1, 1])
        q = [(m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, s / 4, (m[1, 0] - m[0, 1]) / s]
    q = np.array(q) / np.linalg.norm(q)
    return q if q[3] >= 0 else -q


def pose(t, q):
    T = np.eye(4)
    T[:3, :3] = quat_to_rot(q)
    T[:3, 3] = t
    return T


def inv(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def angle_deg(Ra, Rb):
    c = (np.trace(Ra.T @ Rb) - 1) / 2
    return float(np.degrees(np.arccos(np.clip(c, -1, 1))))


def average(Ts):
    """Mean pose: mean translation, rotation from the quaternions' principal eigenvector."""
    t = np.mean([T[:3, 3] for T in Ts], axis=0)
    qs = [rot_to_quat(T[:3, :3]) for T in Ts]
    qs = [q if np.dot(q, qs[0]) >= 0 else -q for q in qs]
    M = sum(np.outer(q, q) for q in qs)
    q = np.linalg.eigh(M)[1][:, -1]
    return pose(t, q)


def deviations(Ts, mean):
    return [(1000 * float(np.linalg.norm(T[:3, 3] - mean[:3, 3])), angle_deg(T[:3, :3], mean[:3, :3]))
            for T in Ts]


# --- the board -----------------------------------------------------------------------------

def gray(path):
    img = cv2.imread(path)
    if img is None:
        raise SystemExit(f'cannot read {path}')
    return img, cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


def find_board(images):
    """The dictionary with the most markers of the board's id range in these images, then the
    layout (7x10 or 10x7, OpenCV's or the legacy pattern) giving the most ChArUco corners."""
    aruco = cv2.aruco
    n_markers = SQUARES[0] * SQUARES[1] // 2
    best = None
    for name in sorted(n for n in dir(aruco) if n.startswith('DICT_')):
        dictionary = aruco.getPredefinedDictionary(getattr(aruco, name))
        detector = aruco.ArucoDetector(dictionary, aruco.DetectorParameters())
        count = 0
        for g in images:
            _, ids, _ = detector.detectMarkers(g)
            if ids is not None:
                count += len({int(i) for i in ids.ravel() if i < n_markers})
        if best is None or count > best[0]:
            best = (count, name, dictionary)
    count, name, dictionary = best
    if count == 0:
        raise SystemExit('no ArUco markers found in any dictionary')
    layouts = []
    for size in (SQUARES, SQUARES[::-1]):
        for legacy in (False, True):
            board = aruco.CharucoBoard(size, SQUARE_M, MARKER_M, dictionary)
            board.setLegacyPattern(legacy)
            detector = aruco.CharucoDetector(board)
            corners = sum(len(c) for c, *_ in (detector.detectBoard(g) for g in images) if c is not None)
            layouts.append((corners, size, legacy, board))
    corners, size, legacy, board = max(layouts, key=lambda x: x[0])
    print(f'Board: {name}, {size[0]}x{size[1]} squares{" (legacy pattern)" if legacy else ""} - '
          f'{count} markers, {corners} corners in the {len(images)} test images')
    return board, name, size, legacy


def board_pose(board, g, K, dist):
    """T_cam_board and the RMS reprojection error [px], or None (too few corners)."""
    corners, ids, _, _ = cv2.aruco.CharucoDetector(board).detectBoard(g)
    if ids is None or len(ids) < MIN_CORNERS:
        return None
    obj, img = board.matchImagePoints(corners, ids)
    ok, rvec, tvec = cv2.solvePnP(obj, img, K, dist, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return None
    rvec, tvec = cv2.solvePnPRefineLM(obj, img, K, dist, rvec, tvec)
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, dist)
    rms = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img.reshape(-1, 2)) ** 2, axis=1))))
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(rvec)[0]
    T[:3, 3] = tvec.ravel()
    return T, rms, len(ids)


def square_darkness(board, H, g):
    """Per square of the board (rows x cols, in board coordinates): its mean brightness near the
    corners, away from the marker (markers sit in the middle half of the white squares). NaN
    where outside the image. H maps the board plane (metres) into the image."""
    nx, ny = board.getChessboardSize()
    s = board.getSquareLength()
    vals = np.full((ny, nx), np.nan)
    h, w = g.shape
    for j in range(ny):
        for i in range(nx):
            pts = np.array([[[(i + a) * s, (j + b) * s] for a in (0.13, 0.87) for b in (0.13, 0.87)]],
                           dtype=np.float64)
            uv = cv2.perspectiveTransform(pts, H)[0]
            if np.all((uv[:, 0] >= 1) & (uv[:, 0] < w - 2) & (uv[:, 1] >= 1) & (uv[:, 1] < h - 2)):
                vals[j, i] = np.mean([cv2.getRectSubPix(g, (3, 3), (float(u), float(v))).mean()
                                      for u, v in uv])
    return vals


def dark_parity(board, vals):
    """Which parity of (row + col) the black squares have, from measured brightnesses; and how
    clearly (the share of squares agreeing)."""
    ok = ~np.isnan(vals)
    dark = vals < np.nanmedian(vals)
    jj, ii = np.indices(vals.shape)
    par = (ii + jj) % 2 == 1
    agree = float(np.mean(dark[ok] == par[ok]))
    return (1, agree) if agree >= 0.5 else (0, 1 - agree)


def chessboard_pose(board, g, K, dist, parity, front):
    """T_cam_board from the plain chessboard corners - for an image whose markers are too small to
    read. The corner grid alone fits four orderings: turned by 180° (the black squares then lie
    where the flange views saw white ones: parity) and mirrored, which solvePnP fits as well, with
    the camera behind the board (front: the sign of the camera's z in board coordinates)."""
    nx, ny = board.getChessboardSize()
    ok, found = cv2.findChessboardCornersSB(g, (nx - 1, ny - 1),
                                            flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
    if not ok:
        return None
    obj = np.asarray(board.getChessboardCorners(), dtype=np.float64).reshape(-1, 3)
    grid = found.reshape(ny - 1, nx - 1, 2)
    best = None
    for flip_rows in (False, True):
        for flip_cols in (False, True):
            img = grid[::-1] if flip_rows else grid
            img = img[:, ::-1] if flip_cols else img
            img = np.ascontiguousarray(img.reshape(-1, 1, 2), dtype=np.float64)
            okp, rvec, tvec = cv2.solvePnP(obj, img, K, dist, flags=cv2.SOLVEPNP_IPPE)
            if not okp:
                continue
            rvec, tvec = cv2.solvePnPRefineLM(obj, img, K, dist, rvec, tvec)
            R = cv2.Rodrigues(rvec)[0]
            if np.sign((-R.T @ tvec.ravel())[2]) != front:
                continue   # the mirror image: camera behind the board
            proj, _ = cv2.projectPoints(obj, rvec, tvec, K, dist)
            rms = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img.reshape(-1, 2)) ** 2, axis=1))))
            H, _ = cv2.findHomography(obj[:, :2], img.reshape(-1, 2))
            p, agree = dark_parity(board, square_darkness(board, H, g))
            score = agree if p == parity else 1 - agree
            if best is None or (rms < 2.0, score) > (best[0] < 2.0, best[1]):
                best = (rms, score, rvec, tvec, len(obj))
    if best is None or best[0] >= 2.0 or best[1] < 0.8:
        return None
    rms, score, rvec, tvec, n = best
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(rvec)[0]
    T[:3, 3] = tvec.ravel()
    return T, rms, n, score


def camera(intr):
    K = np.array([[intr['fx'], 0, intr['ppx']], [0, intr['fy'], intr['ppy']], [0, 0, 1]], dtype=float)
    # librealsense's (inverse) Brown-Conrady: k1, k2, p1, p2, k3 - OpenCV's order and model for
    # projecting (rs2_project_point_to_pixel); the D4xx color coefficients are small anyway.
    return K, np.array(intr.get('coeffs', [0] * 5), dtype=float)


# --- main ----------------------------------------------------------------------------------

def own(path):
    try:
        st = os.stat(TOP_DIR)
        os.chown(path, st.st_uid, st.st_gid)
    except OSError:
        pass


def main():
    views = []
    for path in sorted(glob.glob(os.path.join(CAPTURE, '[0-9][0-9][0-9][0-9].json'))):
        with open(path) as f:
            meta = json.load(f)
        views.append((os.path.basename(path)[:4], meta))
    tops = []
    for path in sorted(glob.glob(os.path.join(TOP_DIR, 'cam_025222070412_*.json'))):
        with open(path) as f:
            meta = json.load(f)
        tops.append((os.path.basename(path)[:-5], meta))
    if not views or not tops:
        raise SystemExit(f'{len(views)} flange views in {CAPTURE}, {len(tops)} top images in {TOP_DIR}')

    test = [gray(os.path.join(CAPTURE, meta['image']['color']))[1] for _, meta in views[:4]]
    board, dict_name, size, legacy = find_board(test)

    # The board in the base frame, from each flange view.
    T_tool0_cam = pose(HAND_EYE_T, HAND_EYE_Q)
    flange = []
    print(f'\nFlange camera ({CAPTURE}):')
    for name, meta in views:
        img, g = gray(os.path.join(CAPTURE, meta['image']['color']))
        K, dist = camera(meta['image']['intrinsics'])
        found = board_pose(board, g, K, dist)
        if found is None:
            print(f'  {name}: board not found')
            continue
        T_cam_board, rms, n = found
        T_base_tool0 = pose(meta['flange']['position_m'], meta['flange']['quat_xyzw'])
        flange.append((name, T_base_tool0 @ T_tool0_cam @ T_cam_board, rms, n, img, K, dist, T_cam_board))
    if len(flange) < 3:
        raise SystemExit(f'only {len(flange)} flange views with the board')

    mean = average([f[1] for f in flange])
    devs = deviations([f[1] for f in flange], mean)
    med_t = float(np.median([d[0] for d in devs]))
    med_r = float(np.median([d[1] for d in devs]))
    kept = []
    for f, (dt, dr) in zip(flange, devs):
        out = (dt > max(OUTLIER_MM, 3 * med_t)) or (dr > max(OUTLIER_DEG, 3 * med_r))
        print(f'  {f[0]}: {f[3]:2d} corners, reprojection {f[2]:.2f} px, off the mean '
              f'{dt:5.2f} mm {dr:5.2f}°{"  <- left out" if out else ""}')
        if not out:
            kept.append(f)
    T_base_board = average([f[1] for f in kept])
    devs = deviations([f[1] for f in kept], T_base_board)
    spread_mm = [d[0] for d in devs]
    spread_deg = [d[1] for d in devs]
    print(f'  board in base from {len(kept)}/{len(views)} views: spread mean {np.mean(spread_mm):.2f} mm '
          f'(max {max(spread_mm):.2f}), {np.mean(spread_deg):.2f}° (max {max(spread_deg):.2f})')
    print(f'  board origin in base: {np.round(T_base_board[:3, 3], 4).tolist()} m')

    # Which squares are black, in board coordinates - read where the markers identify the board,
    # for the top camera, which sees only the corner grid.
    votes = []
    for f in kept:
        g = cv2.cvtColor(f[4], cv2.COLOR_BGR2GRAY)
        corners, ids, _, _ = cv2.aruco.CharucoDetector(board).detectBoard(g)
        obj, img = board.matchImagePoints(corners, ids)
        H, _ = cv2.findHomography(obj.reshape(-1, 3)[:, :2], img.reshape(-1, 2))
        votes.append(dark_parity(board, square_darkness(board, H, g)))
    parity = int(round(np.mean([p for p, _ in votes])))
    print(f'  black squares: (row + col) % 2 == {parity}, agreeing views '
          f'{sum(p == parity for p, _ in votes)}/{len(votes)}, squares agreeing '
          f'{100 * np.mean([a for p, a in votes if p == parity]):.0f} %')
    # The board's front: the side the cameras look at it from (the sign of z in board coordinates).
    sides = [np.sign(inv(f[7])[2, 3]) for f in kept]
    front = 1.0 if sum(sides) > 0 else -1.0
    print(f'  front of the board: camera z {"> 0" if front > 0 else "< 0"} in board coordinates '
          f'({sum(s == front for s in sides)}/{len(sides)} views)')

    # The board in the top camera.
    print(f'\nTop camera ({TOP_DIR}):')
    top = []
    for name, meta in tops:
        img, g = gray(meta['color'])
        K, dist = camera(meta['intrinsics'])
        found = board_pose(board, g, K, dist)
        how = 'ChArUco'
        if found is None:
            found = chessboard_pose(board, g, K, dist, parity, front)
            how = 'chessboard'
            if found is not None:
                how += f', squares matching {100 * found[3]:.0f} %'
                found = found[:3]
        if found is None:
            print(f'  {name}: board not found')
            continue
        T_top_board, rms, n = found
        top.append((name, T_top_board, rms, n, img, K, dist))
        print(f'  {name}: {n:2d} corners ({how}), reprojection {rms:.2f} px, board at '
              f'{1000 * np.linalg.norm(T_top_board[:3, 3]):.0f} mm')
    if not top:
        raise SystemExit('board not found in any top image')
    T_top_board = average([t[1] for t in top])
    tdevs = deviations([t[1] for t in top], T_top_board)
    print(f'  spread between the images: max {max(d[0] for d in tdevs):.2f} mm, '
          f'{max(d[1] for d in tdevs):.2f}°')

    T_base_top = T_base_board @ inv(T_top_board)
    t = T_base_top[:3, 3]
    q = rot_to_quat(T_base_top[:3, :3])
    view_dir = T_base_top[:3, 2]
    T_baselink_base = pose([0, 0, 0], [0, 0, 1, 0])   # 180° about z
    T_baselink_top = T_baselink_base @ T_base_top
    q_bl = rot_to_quat(T_baselink_top[:3, :3])
    print(f'\nT_base_top ({TOP_FRAME} in base):')
    print(f'  translation [m]  {np.round(t, 4).tolist()}')
    print(f'  quat xyzw        {np.round(q, 5).tolist()}')
    print(f'  looks along      {np.round(view_dir, 3).tolist()} (base), '
          f'{np.degrees(np.arcsin(-view_dir[2])):.1f}° down')
    print(f'  in base_link     {np.round(T_baselink_top[:3, 3], 4).tolist()} m, quat {np.round(q_bl, 5).tolist()}')

    # Checks: the base frame's axes in a top image, the board's axes in a flange view.
    name, _, _, _, img, K, dist = top[0]
    T_top_base = inv(T_base_top)
    rvec = cv2.Rodrigues(T_top_base[:3, :3])[0]
    check = img.copy()
    cv2.drawFrameAxes(check, K, dist, rvec, T_top_base[:3, 3], 0.15, 3)
    rvec_b = cv2.Rodrigues(T_top_board[:3, :3])[0]
    cv2.drawFrameAxes(check, K, dist, rvec_b, T_top_board[:3, 3], 0.05, 2)
    check_path = os.path.join(TOP_DIR, 'check_top_camera.png')
    cv2.imwrite(check_path, check)
    own(check_path)
    worst = max(kept, key=lambda f: f[2])
    fimg = worst[4].copy()
    T_cam_board = worst[7]
    cv2.drawFrameAxes(fimg, worst[5], worst[6], cv2.Rodrigues(T_cam_board[:3, :3])[0], T_cam_board[:3, 3], 0.05, 2)
    fpath = os.path.join(TOP_DIR, f'check_board_{worst[0]}.png')
    cv2.imwrite(fpath, fimg)
    own(fpath)

    result = {
        'created': datetime.datetime.now(datetime.timezone.utc).astimezone().isoformat(timespec='seconds'),
        'parent_frame': 'base',
        'child_frame': TOP_FRAME,
        'translation_m': t.tolist(),
        'quat_xyzw': q.tolist(),
        'matrix': T_base_top.tolist(),
        'base_link': {'translation_m': T_baselink_top[:3, 3].tolist(), 'quat_xyzw': q_bl.tolist()},
        'board': {'squares': list(size), 'square_m': SQUARE_M, 'marker_m': MARKER_M,
                  'dictionary': dict_name, 'legacy_pattern': legacy,
                  'T_base_board': T_base_board.tolist()},
        'hand_eye_tool0_cam': {'translation_m': HAND_EYE_T, 'quat_xyzw': HAND_EYE_Q},
        'stats': {
            'flange_views_used': [f[0] for f in kept], 'flange_views_total': len(views),
            'board_spread_mm_mean': float(np.mean(spread_mm)), 'board_spread_mm_max': float(max(spread_mm)),
            'board_spread_deg_mean': float(np.mean(spread_deg)), 'board_spread_deg_max': float(max(spread_deg)),
            'flange_reprojection_px_max': float(max(f[2] for f in kept)),
            'top_images': len(top), 'top_reprojection_px_max': float(max(x[2] for x in top)),
            'top_board_distance_m': float(np.linalg.norm(T_top_board[:3, 3])),
        },
        'capture': CAPTURE,
        'top_images': [x[0] for x in top],
    }
    out = os.path.join(TOP_DIR, 'T_base_top.json')
    with open(out, 'w') as f:
        json.dump(result, f, indent=2)
    own(out)
    print(f'\nWritten: {out}, {check_path}, {fpath}')
    print('Static TF (ROS 2):\n  ros2 run tf2_ros static_transform_publisher '
          f'--x {t[0]:.5f} --y {t[1]:.5f} --z {t[2]:.5f} '
          f'--qx {q[0]:.6f} --qy {q[1]:.6f} --qz {q[2]:.6f} --qw {q[3]:.6f} '
          f'--frame-id base --child-frame-id {TOP_FRAME}')


if __name__ == '__main__':
    main()
