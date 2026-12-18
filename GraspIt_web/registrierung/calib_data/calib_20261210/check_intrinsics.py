"""Which intrinsics of a flange camera fit best: joint fit (hand-eye X, board Z, optionally K / dist / board scale) on
the reprojection error, cross-validated between two captures, and PnP depth against the measured depth image."""
import sys, os, json
import cv2, numpy as np
sys.path.insert(0, '/calib_data/calib_20261210')
import calibrate_flange as G
F, C = G.F, G.C
CAM, CAPS = sys.argv[1], sys.argv[2:]   # one capture: cross-validated between its even and odd views
board = cv2.aruco.CharucoBoard(F.SQUARES, C.SQUARE_M, C.MARKER_M, cv2.aruco.getPredefinedDictionary(F.DICTIONARY))
import io, contextlib
with contextlib.redirect_stdout(io.StringIO()):
    groups = [F.load_views(c, board) for c in CAPS]
files = [(c, v) for c, g in zip(CAPS, groups) for v in g]
if len(groups) == 1: groups = [groups[0][::2], groups[0][1::2]]
K0, D0 = groups[0][0]['K'], groups[0][0]['dist']
k0 = np.array([K0[0,0], K0[1,1], K0[0,2], K0[1,2]])
def unpack(p, mode):
    i = 12; k, d, s = k0.copy(), D0.copy(), 1.0
    if 'K' in mode: k = k0 * (1 + p[i:i+4]); i += 4
    if 'D' in mode: d = D0 + p[i:i+5]; i += 5
    if 'S' in mode: s = 1 + p[i]; i += 1
    return F.rt_to_T(p[:3], p[3:6]), F.rt_to_T(p[6:9], p[9:12]), np.array([[k[0],0,k[2]],[0,k[1],k[3]],[0,0,1.]]), d, s
def res(p, views, mode):
    X, Z, K, d, s = unpack(p, mode); Xi = C.inv(X); out = []
    for v in views:
        T = Xi @ C.inv(v['T_base_tool0']) @ Z
        q, _ = cv2.projectPoints(v['obj'] * s, cv2.Rodrigues(T[:3,:3])[0], T[:3,3], K, d)
        out.append((q.reshape(-1,2) - v['img']).ravel())
    return np.concatenate(out)
class R: pass
def least_squares(fun, p, args=(), **_):
    p = np.array(p, float); r = fun(p, *args); c = r @ r; lam = 1e-3
    for _ in range(60):
        J = np.stack([(fun(p + e, *args) - fun(p - e, *args)) / 2e-6 for e in 1e-6*np.eye(len(p))], axis=1)
        A, g = J.T @ J, J.T @ r; ok = False
        for _ in range(12):
            dl = -np.linalg.solve(A + lam*np.diag(np.diag(A)), g); rn = fun(p + dl, *args)
            if rn @ rn < c:
                done = (c - rn @ rn) < 1e-9 * c
                p, r, c, lam, ok = p + dl, rn, rn @ rn, max(lam/5, 1e-10), True
                break
            lam *= 5
        if not ok or done: break
    o = R(); o.x, o.fun, o.jac, o.cost = p, r, J, c/2
    return o
rms = lambda r: float(np.sqrt(np.mean(np.sum(r.reshape(-1,2)**2, axis=1))))
def fit(views, mode):
    h = G.handeye(views)
    p0 = np.concatenate([*F.T_to_rt(h['X']), *F.T_to_rt(h['Z']), np.zeros(4*('K' in mode)+5*('D' in mode)+('S' in mode))])
    r = least_squares(res, p0, args=(views, mode), x_scale='jac', method='trf')
    cov = np.linalg.inv(r.jac.T @ r.jac) * 2*r.cost/(len(r.fun)-len(p0))
    return r, np.sqrt(np.diag(cov))
allv = groups[0] + groups[1]
for mode in ('', 'S', 'K', 'KD', 'KS'):
    r, sd = fit(allv, mode); X, Z, K, d, s = unpack(r.x, mode)
    line = f"{mode or 'factory':8s} rms {rms(r.fun):.3f} px  t {np.round(X[:3,3]*1000,2).tolist()}  fx {K[0,0]:.2f} fy {K[1,1]:.2f} cx {K[0,2]:.2f} cy {K[1,2]:.2f} scale {s:.5f}"
    if 'K' in mode: line += f"  sd(K) {np.round(sd[12:16]*k0,2).tolist()}"
    # cross validation: fit on one capture, evaluate on the other
    cv = []
    for a, b in ((0,1),(1,0)):
        ra, _ = fit(groups[a], mode); cv.append(rms(res(ra.x, groups[b], mode)))
    print(line, f" cross-val {cv[0]:.3f}/{cv[1]:.3f} px")
# depth image against PnP
w = np.load('/calib_data/calib_20261210/' + CAM + '_work.npz')
for label, K, d in (('factory', K0, D0), ('calibrateCamera', w['K'], w['d'])):
    ratios = []
    for c, v in files:
        if True:
            m = json.load(open(f"{c}/{v['name']}.json"))['image']
            dep = cv2.imread(f"{c}/{m['depth']}", cv2.IMREAD_UNCHANGED).astype(float) * m['depth_scale_m']
            T, _ = F.pnp(v['obj'], v['img'], K, d)
            z = (v['obj'] @ T[:3,:3].T + T[:3,3])[:,2]
            for (u, vv), zz in zip(v['img'], z):
                u, vv = int(round(u)), int(round(vv)); pa = dep[max(0,vv-3):vv+4, max(0,u-3):u+4]; pa = pa[pa > 0]
                if len(pa) > 10: ratios.append(np.median(pa)/zz)
    print(f"depth image / PnP distance, {label}: median {np.median(ratios):.4f}  (IQR {np.percentile(ratios,25):.4f}..{np.percentile(ratios,75):.4f}, n={len(ratios)})")
