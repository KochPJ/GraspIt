#!/usr/bin/env python3
"""Static camera cam_025222070412 in the robot base, chained over the board and flange camera 419:
   T_base_static = T_base_board (joint hand-eye fit of cam 419, 24 views) * inv(T_static_board)
Writes T_tool0_cam_419122270994.json, T_base_static.json, camera_calibration.json and check images here."""
import contextlib, datetime, glob, io, json, os, sys
import cv2, numpy as np
HERE = '/calib_data/calib_20261210'
sys.path.insert(0, HERE)
import calibrate_flange as G
F, C = G.F, G.C
CAPS = ['/calib_data/captures/20261210_150244_cali_poses_419', '/calib_data/captures/20261210_150706_cali_poses_260']
NOW = datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds')
CAP260 = '/calib_data/captures/20261210_151951_cali_poses_260'
board = cv2.aruco.CharucoBoard(F.SQUARES, C.SQUARE_M, C.MARKER_M, cv2.aruco.getPredefinedDictionary(F.DICTIONARY))
det = F.charuco_detector(board)
with contextlib.redirect_stdout(io.StringIO()):
    groups = [F.load_views(c, board) for c in CAPS]
views = groups[0] + groups[1]
assert {v['frame_id'] for v in views} == {'cam_419122270994_color_optical_frame'}
h = G.handeye(views); hs = [G.handeye(g) for g in groups]
G.show('cam 419', h, views)

with contextlib.redirect_stdout(io.StringIO()):
    v260 = F.load_views(CAP260, board)
assert {v['frame_id'] for v in v260} == {'cam_260322271196_color_optical_frame'}
h2 = G.handeye(v260); G.show('cam 260', h2, v260)
print('board by 260 vs 419: centre %.2f mm, %.2f deg' % (1000*np.linalg.norm((h2['Z']@[.1,.07,0,1]-h['Z']@[.1,.07,0,1])[:3]), C.angle_deg(h2['Z'][:3,:3], h['Z'][:3,:3])))

# board still where it was? one later picture of cam 419 (arm elsewhere), taken after the static camera's pictures
m = json.load(open(f'{HERE}/probe_260/cam_419122270994.json'))
p = f"{HERE}/probe_260/{os.path.basename(m['color'])}"
tf = open(f'{HERE}/probe_260/T_base_tool0.txt').read().split()
Tbt = C.pose([float(x) for x in tf[:3]], [float(x) for x in tf[3:7]])
found = F.detect_corners(board, det, C.gray(p)[1])
if found:
    K, d = C.camera(m['intrinsics']); T, r = F.pnp(found[0], found[1], K, d)
    Zn = Tbt @ h['X'] @ T; ctr = np.array([.10, .07, 0, 1])
    print(f"board check with a later 419 picture ({found[2]}, {r:.2f} px): board centre {1000*np.linalg.norm((Zn@ctr-h['Z']@ctr)[:3]):.2f} mm, "
          f"{C.angle_deg(Zn[:3,:3], h['Z'][:3,:3]):.2f} deg off (TF read to 1 mm)")

# static camera
votes, front = [], []
for v in views[:8]:
    H, _ = cv2.findHomography(v['obj'][:, :2], v['img'])
    votes.append(C.dark_parity(board, C.square_darkness(board, H, C.gray(next(f"{c}/cam_1__replay_{int(v['name']):03d}.png" for c, g in zip(CAPS, groups) if any(v is x for x in g)))[1])))
    front.append(np.sign(C.inv(v['T_cam_board'])[2, 3]))
parity = int(round(np.mean([a for a, _ in votes]))); front = 1.0 if sum(front) > 0 else -1.0
tops = []
for j in sorted(glob.glob(f'{HERE}/top/cam_025222070412_*.json')):
    m = json.load(open(j)); img, g = C.gray(m['color']); K, d = C.camera(m['intrinsics'])
    f = C.chessboard_pose(board, g, K, d, parity, front)
    if f: tops.append((os.path.basename(j)[:-5], f, img, m))
Ts = [t[1][0] for t in tops]; Tsb = C.average(Ts); dv = C.deviations(Ts, Tsb)
T = h['Z'] @ C.inv(Tsb)
print(f"static: {len(tops)} pictures, rms max {max(t[1][1] for t in tops):.3f} px, spread max {max(x[0] for x in dv):.2f} mm {max(x[1] for x in dv):.3f} deg, board at {1000*np.linalg.norm(Tsb[:3,3]):.0f} mm")
# uncertainty of the single static view (corner error does not average out between still pictures)
obj = np.asarray(board.getChessboardCorners(), float).reshape(-1, 3)
_, J = cv2.projectPoints(obj, *F.T_to_rt(Tsb), K, d); s = max(t[1][1] for t in tops) / np.sqrt(2)
rng = np.random.default_rng(0); proj = cv2.projectPoints(obj, *F.T_to_rt(Tsb), K, d)[0].reshape(-1, 2); mc = []
for _ in range(400):
    Ti, _ = F.pnp(obj, proj + rng.normal(0, s, proj.shape), K, d); mc.append(h['Z'] @ C.inv(Ti))
mcd = C.deviations(mc, T); sd = (float(np.sqrt(np.mean([x[0]**2 for x in mcd]))), float(np.sqrt(np.mean([x[1]**2 for x in mcd]))))
print(f'  uncertainty from the single board view: {sd[0]:.1f} mm, {sd[1]:.2f} deg')
for hh, c in zip(hs, CAPS): print(f'  static pose with only {os.path.basename(c)}: {G.diff(hh["Z"] @ C.inv(Tsb), T)} from the result')
q = C.rot_to_quat(T[:3, :3]); print('T_base_static t', np.round(T[:3, 3], 5).tolist(), 'q', np.round(q, 6).tolist())

T2 = h2['Z'] @ C.inv(Tsb); via260 = G.diff(T2, T)
print('  static pose chained over cam 260 instead:', via260, 'from the result')
for P in ([.23,.32,0],[.2,0,0],[.5,.3,0],[.4,-.2,0]): print('    table point', P, 'moves %.2f mm' % (1000*np.linalg.norm((T2 @ C.inv(T) @ [*P,1])[:3]-P)))

# against 2026-12-08
old = json.load(open('/calib_data/camera_calibration_20261208.json'))['cameras']
for n, X in (('cam_419122270994', h['X']), ('cam_260322271196', h2['X']), ('cam_025222070412', T)):
    print(f"  {n}: {G.diff(X, C.pose(old[n]['translation_m'], old[n]['quat_xyzw']))} from 2026-12-08")
# overlay: base axes and all board corners through the whole chain
img = tops[0][2].copy(); Ti = C.inv(T); rv, tv = F.T_to_rt(Ti)
cv2.drawFrameAxes(img, K, d, rv, tv, 0.15, 3)
cv2.drawFrameAxes(img, K, d, *F.T_to_rt(Tsb), 0.05, 2)
cv2.imwrite(f'{HERE}/check_static.png', img)

def rec(T, parent, child, **kw):
    return {'created': NOW, 'parent_frame': parent, 'child_frame': child, 'translation_m': T[:3,3].tolist(),
            'quat_xyzw': C.rot_to_quat(T[:3,:3]).tolist(), 'matrix': T.tolist(), **kw}
r419 = rec(h['X'], 'tool0', 'cam_419122270994_color_optical_frame', T_base_board=h['Z'].tolist(), captures=CAPS,
    stats={'views': len(views), 'reprojection_rms_px': h['rms'], 'board_spread_mm_mean': h['spread'][0], 'board_spread_deg_mean': h['spread'][2],
           'sigma_mm': h['sigma'][1], 'sigma_deg': h['sigma'][0], 'two_captures_apart': G.diff(hs[0]['X'], hs[1]['X'])})
r260 = rec(h2['X'], 'tool0', 'cam_260322271196_color_optical_frame', T_base_board=h2['Z'].tolist(), captures=[CAP260],
    stats={'views': len(v260), 'reprojection_rms_px': h2['rms'], 'board_spread_mm_mean': h2['spread'][0], 'board_spread_deg_mean': h2['spread'][2],
           'sigma_mm': h2['sigma'][1], 'sigma_deg': h2['sigma'][0]})
rst = rec(T, 'base', 'cam_025222070412_color_optical_frame', chain='base -> tool0 -> cam_419122270994 -> board -> static', T_static_board=Tsb.tolist(),
    stats={'pictures': len(tops), 'reprojection_rms_px': max(t[1][1] for t in tops), 'sigma_mm': sd[0], 'sigma_deg': sd[1], 'chained_over_cam_260_instead': via260})
for n, r in (('T_tool0_cam_419122270994', r419), ('T_tool0_cam_260322271196', r260), ('T_base_static', rst)):
    json.dump(r, open(f'{HERE}/{n}.json', 'w'), indent=2)
new = json.load(open('/calib_data/camera_calibration_20261208.json')); new['created'] = NOW
new['note'] += ' 2026-12-10: all three cameras recalibrated; the static camera is chained over the board and cam_419122270994. estimated_2026_12_10 = fx, fy, cx, cy fitted together with the hand-eye (factory distortion), for comparison only: the extrinsics belong to the factory intrinsics.'
EST = {'cam_419122270994': [653.87, 653.31, 631.36, 357.43], 'cam_260322271196': [658.45, 658.69, 632.42, 367.28]}   # check_intrinsics.py, mode K
for n, r, f in (('cam_419122270994', r419, 'T_tool0_cam_419122270994.json'), ('cam_260322271196', r260, 'T_tool0_cam_260322271196.json'), ('cam_025222070412', rst, 'T_base_static.json')):
    new['cameras'][n].update(translation_m=r['translation_m'], quat_xyzw=r['quat_xyzw'], source=f'calib_20261210/{f}')
for n, e in EST.items(): new['cameras'][n]['intrinsics']['estimated_2026_12_10'] = dict(zip(('fx', 'fy', 'cx', 'cy'), e))
for n, v in (('cam_419122270994', views[0]), ('cam_260322271196', v260[0]), ('cam_025222070412', {'K': K, 'dist': d})):   # still the cameras' values?
    i = new['cameras'][n]['intrinsics']['full_frame']
    assert np.allclose([i['fx'], i['fy'], i['cx'], i['cy'], *i['coeffs_k1_k2_p1_p2_k3']], [v['K'][0,0], v['K'][1,1], v['K'][0,2], v['K'][1,2], *v['dist']])
json.dump(new, open(f'{HERE}/camera_calibration.json', 'w'), indent=2)
