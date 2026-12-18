#!/usr/bin/env python3
"""Hand-eye + intrinsics of a flange camera from one or more captures of the SAME, unmoved board.
Reuses flange2_calib/calibrate_flange_camera.py. Views whose frame_id is not the wanted camera are refused.
Usage: calibrate_flange.py <camera> <out dir> <capture dir> [capture dir ...]"""
import datetime, json, os, sys
import cv2, numpy as np
sys.path.insert(0, '/calib_data/flange2_calib')
import calibrate_flange_camera as F
C = F.C

def handeye(views):
    Tg = [v['T_base_tool0'] for v in views]
    best = None
    for m in F.METHODS:
        R, t = cv2.calibrateHandEye([T[:3,:3] for T in Tg], [T[:3,3] for T in Tg],
            [v['T_cam_board'][:3,:3] for v in views], [v['T_cam_board'][:3,3] for v in views],
            method=getattr(cv2, 'CALIB_HAND_EYE_'+m))
        X = np.eye(4); X[:3,:3], X[:3,3] = R, t.ravel()
        s = np.mean([d[0] for d in F.board_in_base(views, X)[1]])
        if best is None or s < best[0]: best = (s, m, X)
    _, m, X0 = best
    X, Z, r, sigma = F.refine(X0, F.board_in_base(views, X0)[0], views)
    e = r.reshape(-1, 2); per = []; i = 0
    for v in views:
        n = len(v['obj']); per.append(float(np.sqrt(np.mean(np.sum(e[i:i+n]**2, axis=1))))); i += n
    devs = F.board_in_base(views, X)[1]
    return dict(X=X, Z=Z, method=m, rms=float(np.sqrt(np.mean(np.sum(e**2, axis=1)))), per=per, sigma=sigma,
                spread=(float(np.mean([d[0] for d in devs])), float(max(d[0] for d in devs)),
                        float(np.mean([d[1] for d in devs]))))

def show(label, h, views):
    w = int(np.argmax(h['per']))
    print(f"{label}: {len(views)} views, rms {h['rms']:.3f} px (worst {h['per'][w]:.2f}, {views[w]['name']}), board spread "
          f"{h['spread'][0]:.2f} mm (max {h['spread'][1]:.2f}) {h['spread'][2]:.2f} deg, sigma {h['sigma'][1]:.2f} mm {h['sigma'][0]:.3f} deg")
    print(f"    t {np.round(h['X'][:3,3]*1000,2).tolist()} mm  q {np.round(C.rot_to_quat(h['X'][:3,:3]),5).tolist()}  board in base {np.round(h['Z'][:3,3]*1000,2).tolist()} mm")

def diff(a, b): return f"{1000*np.linalg.norm(a[:3,3]-b[:3,3]):.2f} mm, {C.angle_deg(a[:3,:3], b[:3,:3]):.3f} deg"

def intrinsics(views, flags=0):
    K0, d0 = views[0]['K'].copy(), views[0]['dist'].copy()
    rms, K, d, _, _, sd, _, _ = cv2.calibrateCameraExtended(
        [v['obj'].astype(np.float32) for v in views], [v['img'].astype(np.float32) for v in views], (1280, 720),
        K0, d0, flags=cv2.CALIB_USE_INTRINSIC_GUESS | flags)
    return rms, K, d.ravel(), sd.ravel()[:9]

def with_K(views, K, d):
    out = []
    for v in views:
        T, r = F.pnp(v['obj'], v['img'], K, d)
        out.append(dict(v, K=K, dist=d, T_cam_board=T, pnp_rms=r))
    return out

def main():
    cam, out_dir, caps = sys.argv[1], sys.argv[2], sys.argv[3:]
    board = cv2.aruco.CharucoBoard(F.SQUARES, C.SQUARE_M, C.MARKER_M, cv2.aruco.getPredefinedDictionary(F.DICTIONARY))
    groups = []
    for c in caps:
        print(c); vs = F.load_views(c, board)
        wrong = {v['frame_id'] for v in vs if v['frame_id'] != f'{cam}_color_optical_frame'}
        if wrong: raise SystemExit(f'{c}: pictures of {wrong}, not {cam}')
        for v in vs: v['name'] = os.path.basename(c)[9:15] + '/' + v['name']
        groups.append(vs)
    allv = [v for g in groups for v in g]
    print('\n-- factory intrinsics')
    for c, g in zip(caps, groups): show(os.path.basename(c), handeye(g), g)
    hf = handeye(allv); show('all', hf, allv)
    print('\n-- intrinsics estimated from the views')
    rms, K, d, sd = intrinsics(allv)
    print(f'rms {rms:.3f} px  fx {K[0,0]:.2f}+-{sd[0]:.2f} fy {K[1,1]:.2f}+-{sd[1]:.2f} cx {K[0,2]:.2f}+-{sd[2]:.2f} cy {K[1,2]:.2f}+-{sd[3]:.2f} dist {np.round(d,5).tolist()}')
    ve = with_K(allv, K, d); he = handeye(ve); show('all, estimated K', he, ve)
    print('    vs factory K:', 'X', diff(hf['X'], he['X']), ' board', diff(hf['Z'], he['Z']))
    for c, g in zip(caps, groups):
        h = handeye(with_K(g, K, d)); show('  ' + os.path.basename(c) + ', estimated K', h, g)
    np.savez(os.path.join(out_dir, f'{cam}_work.npz'), Xf=hf['X'], Zf=hf['Z'], Xe=he['X'], Ze=he['Z'], K=K, d=d, sd=sd)
    return allv, hf, he

if __name__ == '__main__': main()
