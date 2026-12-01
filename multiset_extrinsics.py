"""
Multi-set extrinsic calibration for fixed cameras using a ChArUco board.

Model
-----
The cameras do NOT move between sets; only the board does.
  * each camera c has ONE fixed pose  T_c<-world   (6 unknowns each)
  * each set s has its own board pose T_world<-board_s  (6 unknowns each)
  * world frame = board frame of the REFERENCE set (first set in which every
    camera sees the board), so that set's board pose is fixed to identity.
Residuals = reprojection error of every detected ChArUco corner in every
camera of every set (Huber loss, then one outlier-rejection pass).

Requirements for the photos
---------------------------
  * cameras fixed (tripod / not touched) for the whole capture
  * for each set both cameras shoot the SAME static board position
    (ideally at the same moment)
  * same resolution / crop / stabilisation as the intrinsics were made for
"""
import itertools

import cv2
import numpy as np
from scipy.optimize import least_squares

DETECTION_SCALES = [1.0, 1.5, 2.0, 0.5]
SUBPIX_WIN = 5
MAX_SUBPIX_SHIFT_PX = 2.0
MIN_CORNERS = 8
OUTLIER_PX = 3.0
WARN_RMS_PX = 1.5
WARN_BOARD_PX = 250


# ------------------------------------------------------------------------------
# DETECTION
# ------------------------------------------------------------------------------
def refine_on_original(gray, corners_up, scale):
    """Map corners from the scaled image back (half-pixel correct) and run
    cornerSubPix on the original image."""
    c = np.asarray(corners_up, dtype=np.float32).reshape(-1, 1, 2)
    if scale != 1.0:
        c = (c + 0.5) / scale - 0.5
    refined = c.copy()
    cv2.cornerSubPix(
        gray, refined, (SUBPIX_WIN, SUBPIX_WIN), (-1, -1),
        (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4),
    )
    shift = np.linalg.norm((refined - c).reshape(-1, 2), axis=1)
    bad = shift > MAX_SUBPIX_SHIFT_PX
    refined[bad] = c[bad]
    return refined


def detect_board(detector, gray):
    """Scale that finds the most corners; corners refined on the original image."""
    best = None
    for scale in DETECTION_SCALES:
        if scale == 1.0:
            test = gray
        else:
            test = cv2.resize(
                gray, (0, 0), fx=scale, fy=scale,
                interpolation=cv2.INTER_CUBIC if scale > 1.0 else cv2.INTER_AREA,
            )
        c, i, _, _ = detector.detectBoard(test)
        if i is None or len(i) < MIN_CORNERS:
            continue
        if best is None or len(i) > len(best[1]):
            best = (c, i, scale)
    if best is None:
        return None
    c, i, scale = best
    return refine_on_original(gray, c, scale), i, scale


# ------------------------------------------------------------------------------
# GEOMETRY HELPERS
# ------------------------------------------------------------------------------
def _pnp(obj, img, K, dist):
    ok, rv, tv = cv2.solvePnP(obj, img, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RuntimeError("solvePnP failed")
    return rv.reshape(3), tv.reshape(3)


def _rod(v):
    return cv2.Rodrigues(np.asarray(v, dtype=np.float64).reshape(3, 1))[0]


def _compose(rv_cam, tv_cam, rv_board, tv_board):
    """T_cam<-board = T_cam<-world * T_world<-board."""
    Rc, Rb = _rod(rv_cam), _rod(rv_board)
    R = Rc @ Rb
    t = Rc @ np.asarray(tv_board).reshape(3) + np.asarray(tv_cam).reshape(3)
    rv, _ = cv2.Rodrigues(R)
    return rv, t


def _centre(rv, tv):
    return -_rod(rv).T @ np.asarray(tv).reshape(3)


# ------------------------------------------------------------------------------
# CORE SOLVER (works on already-detected corners, so it can be tested alone)
# ------------------------------------------------------------------------------
def solve_from_observations(raw, cams, Ks, dists, verbose=True):
    """
    raw   : {(set_index, cam_name): (obj_pts (N,3), img_pts (N,2))}
    cams  : list of camera names, same order as Ks / dists
    Returns dict with 'cams_rt' ({cam: (rvec, tvec)} in the reference-board
    frame, NOT yet flipped) and a 'report' dict.
    """
    nc = len(cams)
    n_sets = 1 + max(si for si, _ in raw)
    usable = [si for si in range(n_sets) if sum((si, c) in raw for c in cams) >= 2]
    skipped = [si for si in range(n_sets) if si not in usable]
    ref = next((si for si in usable if all((si, c) in raw for c in cams)), None)
    if ref is None:
        raise ValueError("No set has the board detected in ALL cameras; cannot define the world frame.")
    order = [ref] + [si for si in usable if si != ref]
    if verbose:
        print(f"\nsets used: {[s + 1 for s in order]}  (set {ref + 1} defines the world frame)")
        if skipped:
            print(f"sets skipped (board seen by fewer than 2 cameras): {[s + 1 for s in skipped]}")

    # ---------- per-set independent baseline (diagnostic) ----------
    per_set_baseline = {}
    for si in usable:
        cen = {}
        for ci, c in enumerate(cams):
            if (si, c) in raw:
                obj, img = raw[(si, c)]
                rv, tv = _pnp(obj, img, Ks[ci], dists[ci])
                cen[c] = _centre(rv, tv)
        for a, b in itertools.combinations(cen, 2):
            per_set_baseline.setdefault((a, b), {})[si] = float(np.linalg.norm(cen[a] - cen[b]))

    # ---------- initial guess ----------
    cam_init = []
    for ci, c in enumerate(cams):
        obj, img = raw[(ref, c)]
        cam_init.append(_pnp(obj, img, Ks[ci], dists[ci]))
    x0 = []
    for rv, tv in cam_init:
        x0 += list(rv) + list(tv)
    for si in order[1:]:
        cands = [(len(raw[(si, c)][0]), ci) for ci, c in enumerate(cams) if (si, c) in raw]
        _, ci = max(cands)
        obj, img = raw[(si, cams[ci])]
        rv_cb, tv_cb = _pnp(obj, img, Ks[ci], dists[ci])
        R_cw = _rod(cam_init[ci][0])
        R_wb = R_cw.T @ _rod(rv_cb)
        t_wb = R_cw.T @ (tv_cb - cam_init[ci][1])
        x0 += list(cv2.Rodrigues(R_wb)[0].reshape(3)) + list(t_wb)
    x0 = np.array(x0, dtype=np.float64)

    # ---------- observations ----------
    obs = []   # (cam_idx, set_pos, set_index, obj, img)
    for k, si in enumerate(order):
        for ci, c in enumerate(cams):
            if (si, c) in raw:
                obj, img = raw[(si, c)]
                obs.append((ci, k, si, obj, img))

    def unpack(x):
        cam_rt = [(x[6 * i:6 * i + 3], x[6 * i + 3:6 * i + 6]) for i in range(nc)]
        boards = [(np.zeros(3), np.zeros(3))]
        for k in range(1, len(order)):
            o = 6 * nc + 6 * (k - 1)
            boards.append((x[o:o + 3], x[o + 3:o + 6]))
        return cam_rt, boards

    def point_errors(x, keeps=None):
        cam_rt, boards = unpack(x)
        errs = []
        for j, (ci, k, _, obj, img) in enumerate(obs):
            rv, tv = _compose(*cam_rt[ci], *boards[k])
            proj, _ = cv2.projectPoints(obj, rv, tv, Ks[ci], dists[ci])
            e = proj.reshape(-1, 2) - img
            if keeps is not None:
                e = e[keeps[j]]
            errs.append(e)
        return errs

    def residuals(x, keeps):
        return np.concatenate([e.ravel() for e in point_errors(x, keeps)])

    def solve(x_init, keeps):
        return least_squares(residuals, x_init, args=(keeps,), loss="huber",
                             f_scale=1.0, method="trf", x_scale="jac")

    keeps = [np.ones(len(o[3]), dtype=bool) for o in obs]
    res = solve(x0, keeps)

    # outlier rejection pass
    pe = point_errors(res.x)
    new_keeps, n_drop = [], 0
    for e in pe:
        k_ = np.linalg.norm(e, axis=1) <= OUTLIER_PX
        if k_.sum() < 6:
            k_ = np.ones_like(k_)
        n_drop += int((~k_).sum())
        new_keeps.append(k_)
    if n_drop:
        keeps = new_keeps
        res = solve(res.x, keeps)
    x = res.x
    cam_rt, boards = unpack(x)

    # ---------- diagnostics ----------
    r_all = residuals(x, keeps)
    n_par = len(x)
    dof = max(len(r_all) - n_par, 1)
    s2 = float(r_all @ r_all) / dof
    if verbose:
        print(f"corner observations: {len(r_all) // 2}, dropped as outliers (> {OUTLIER_PX} px): {n_drop}")
        print(f"\njoint solution reprojection error per set/camera:")
        print(f"{'set':>4} {'cam':<6}{'corners':>8}{'dropped':>8}{'rms px':>8}{'max px':>8}{'span px':>9}")
        pe_final = point_errors(x, keeps)   # inliers only, so a dropped outlier doesn't trigger a false warning
        for (ci, k, si, obj, img), e, kp in zip(obs, pe_final, keeps):
            d = np.linalg.norm(e, axis=1)
            span = max(np.ptp(img[:, 0]), np.ptp(img[:, 1]))
            flag = ""
            if np.sqrt(np.mean(d ** 2)) > WARN_RMS_PX:
                flag += "  <- high error"
            if span < WARN_BOARD_PX:
                flag += "  <- board small"
            print(f"{si + 1:>4} {cams[ci]:<6}{len(d):>8}{int((~kp).sum()):>8}{np.sqrt(np.mean(d ** 2)):>8.2f}"
                  f"{d.max():>8.2f}{span:>9.0f}{flag}")

    # baseline: joint vs independent per-set, plus formal uncertainty
    report = {"baseline": {}, "per_set_baseline": per_set_baseline, "rms_px": float(np.sqrt(np.mean(r_all ** 2)))}
    try:
        J = res.jac
        cov = np.linalg.pinv(J.T @ J) * s2
        rng = np.random.default_rng(0)
        samples = rng.multivariate_normal(x, cov, size=300, check_valid="ignore")
    except Exception:
        samples = None
    if verbose:
        print("\ncamera-to-camera distance (between optical centres):")
    for ia, ib in itertools.combinations(range(nc), 2):
        a, b = cams[ia], cams[ib]
        Ca = _centre(*cam_rt[ia])
        Cb = _centre(*cam_rt[ib])
        joint = float(np.linalg.norm(Ca - Cb))
        std = None
        if samples is not None:
            ds = [np.linalg.norm(_centre(s[6 * ia:6 * ia + 3], s[6 * ia + 3:6 * ia + 6])
                                 - _centre(s[6 * ib:6 * ib + 3], s[6 * ib + 3:6 * ib + 6]))
                  for s in samples]
            std = float(np.std(ds))
        report["baseline"][(a, b)] = {"joint_m": joint, "formal_std_m": std}
        if verbose:
            vals = per_set_baseline.get((a, b), {})
            print(f"  {a} <-> {b}")
            for si, v in sorted(vals.items()):
                print(f"     set {si + 1} alone : {v:.3f} m")
            if len(vals) > 1:
                arr = np.array(list(vals.values()))
                print(f"     spread across sets: mean {arr.mean():.3f} m, std {arr.std() * 100:.1f} cm, "
                      f"range {(arr.max() - arr.min()) * 100:.1f} cm")
            print(f"     JOINT solution    : {joint:.3f} m"
                  + (f"   (formal 1-sigma {std * 100:.1f} cm, optimistic)" if std is not None else ""))
    if verbose:
        print("\nHow to read this: a large spread across 'set alone' values means single-view extrinsics were noisy")
        print("and the joint solution should help. If the sets agree but distances are still wrong, the error is")
        print("elsewhere (intrinsics vs video, keypoints, reference point).")

    return {"cams_rt": {c: cam_rt[i] for i, c in enumerate(cams)}, "report": report}


# ------------------------------------------------------------------------------
# PUBLIC ENTRY POINT
# ------------------------------------------------------------------------------
def calibrate_multiset(sets, intrinsics, board, detector, verbose=True):
    """
    sets       : list of {cam_name: image_path}, ONE entry per board position.
                 Put the set whose board orientation you want as the world frame
                 (the one you used before) FIRST.
    intrinsics : {cam_name: (K, dist)}
    Returns    : {cam_name: (rvec (3,1), tvec (3,1), camera_centre (3,))} already
                 converted to the Pose2Sim convention used in main.py
                 (world-frame flip R @ diag(1,-1,-1), t unchanged), plus
                 the key "_report" with the diagnostics.
    """
    cams = list(intrinsics.keys())
    Ks = [np.asarray(intrinsics[c][0], dtype=np.float64) for c in cams]
    dists = [np.asarray(intrinsics[c][1], dtype=np.float64).reshape(-1) for c in cams]

    raw, sizes = {}, {}
    for si, paths in enumerate(sets):
        for c in cams:
            img = cv2.imread(paths[c])
            if img is None:
                raise FileNotFoundError(f"[set {si + 1} {c}] could not read {paths[c]}")
            hw = img.shape[:2]
            if c in sizes and sizes[c] != hw:
                print(f"WARNING: [{c}] image size differs between sets ({sizes[c]} vs {hw}); "
                      f"all sets for a camera must share the intrinsics' resolution.")
            sizes.setdefault(c, hw)
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            det = detect_board(detector, gray)
            if det is None:
                print(f"[set {si + 1} {c}] no usable ChArUco detection (need >= {MIN_CORNERS} corners)")
                continue
            corners, ids, scale = det
            obj, imgp = board.matchImagePoints(corners, ids)
            raw[(si, c)] = (obj.reshape(-1, 3).astype(np.float64),
                            imgp.reshape(-1, 2).astype(np.float64))
            if verbose:
                print(f"[set {si + 1} {c}] {len(ids)} corners (scale {scale}x)")

    out = solve_from_observations(raw, cams, Ks, dists, verbose=verbose)

    Rx = np.diag([1.0, -1.0, -1.0])
    result = {}
    for c in cams:
        rv, tv = out["cams_rt"][c]
        R_new = _rod(rv) @ Rx
        rvec_new, _ = cv2.Rodrigues(R_new)
        tvec_new = np.asarray(tv, dtype=np.float64).reshape(3, 1)
        centre = (-R_new.T @ tvec_new).flatten()
        result[c] = (rvec_new, tvec_new, centre)
    result["_report"] = out["report"]
    return result
