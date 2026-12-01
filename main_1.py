# ==============================================================================
# CAMERA -> CHARUCO-CENTRE DISTANCE CHECK
# ==============================================================================
# Input : ONE photo per camera, with the ChArUco board visible to both cameras
#         and NOT moved between the two shots (ideally taken simultaneously),
#         plus each camera's intrinsics JSON (must match the image resolution,
#         orientation and crop).
# Method: detect the ChArUco corners (multi-scale, corners re-refined with
#         cornerSubPix on the original image), run solvePnP with the
#         intrinsics, then take the distance from the camera's OPTICAL CENTRE
#         to the centre of the board pattern. Detection thresholds are
#         stricter than the pipeline's (>= 8 corners, minMarkerPerimeterRate
#         0.01), so results may differ slightly from it.
#         Each camera is solved independently against the board.
# Output: optical-centre -> board-centre distance per camera, camera -> camera
#         distance (between optical centres), quality indicators (reprojection
#         error, board size, viewing angle), and diagnostics showing how much
#         the distance depends on the distortion model. If tape values are
#         given, the error and the implied fx / square length are printed.
#         Compare with a tape measure:
#
#   * lens -> middle of the black/white pattern (not the paper's edge).
#     The optical centre is behind the front glass; set
#     OPTICAL_CENTRE_BEHIND_GLASS_M (~0.01-0.02) if you measure to the glass.
#   * lens of Cam1 -> lens of Cam2
# ==============================================================================



import itertools
import json
import os
from pathlib import Path

import cv2
import numpy as np

# ------------------------------------------------------------------------------
# CONFIG
# ------------------------------------------------------------------------------
CAMERAS = {
    "Cam1": {
        "image": r"c:\Users\Genrobotics\Pictures\dist_sample_front_m34.png",
        "intrinsics": "abhi_fullhd_charuco_better.json",   
    },
    "Cam2": {
        "image": r"c:\Users\Genrobotics\Pictures\dist_sample_side_px8.png",
        "intrinsics": "lek_fullhd_charuco_better.json",
    },
}

# Type your tape measurements here (metres) to get the error and implied-fx printed.
# Measure to the same point for every camera (e.g. the front glass of the lens).
TAPE_LENS_TO_CENTER_M = {"Cam1": None, "Cam2": None}
TAPE_CAM_TO_CAM_M = None

# The optical centre sits a bit behind the front glass. If your tape goes to the glass,
# set this to ~0.01-0.02 so the comparison is fair. Estimated distance is reduced by it.
OPTICAL_CENTRE_BEHIND_GLASS_M = 0.0

# Board: MEASURE WITH CALIPERS (several squares across / count) and enter real values.
# SQUARES_X = 8
# SQUARES_Y = 7
# SQUARE_LENGTH_M = 0.0345
# MARKER_LENGTH_M = 0.0205
SQUARES_X = 8   # columns
SQUARES_Y = 6   # rows
SQUARE_LENGTH_M = 0.0435  # 4.35 cm
MARKER_LENGTH_M = 0.0290  # 2.9 cm

DETECTION_SCALES = [1.0, 1.5, 2.0, 0.5]
SUBPIX_WIN = 5
MAX_SUBPIX_SHIFT_PX = 2.0
MIN_CORNERS = 8

OUT_DIR = Path(__file__).resolve().parent / "charuco_distance_debug"

WARN_REPROJ_PX = 1.5
WARN_BOARD_PX = 250
WARN_INCIDENCE_DEG = 60.0
WARN_RADIUS = 0.35          # normalized radius where a large k2 starts to matter


# ------------------------------------------------------------------------------
# BOARD + DETECTOR
# ------------------------------------------------------------------------------
def make_board_and_detector():
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)
    board = cv2.aruco.CharucoBoard(
        size=(SQUARES_X, SQUARES_Y),
        squareLength=SQUARE_LENGTH_M,
        markerLength=MARKER_LENGTH_M,
        dictionary=dictionary,
    )
    detector_params = cv2.aruco.DetectorParameters()
    detector_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    # 0.005 is permissive and can admit false markers; 0.01 is a safer floor.
    detector_params.minMarkerPerimeterRate = 0.01
    detector_params.adaptiveThreshWinSizeMin = 3
    detector_params.adaptiveThreshWinSizeMax = 23
    detector_params.adaptiveThreshWinSizeStep = 10
    detector = cv2.aruco.CharucoDetector(
        board,
        charucoParams=cv2.aruco.CharucoParameters(),
        detectorParams=detector_params,
    )
    return board, detector


def board_pattern_centre(board):
    """Centre of the black/white pattern in board coordinates (metres)."""
    corners = np.array(board.getChessboardCorners(), dtype=np.float64).reshape(-1, 3)
    return corners.mean(axis=0)


def load_intrinsics(path):
    with open(path, "r") as f:
        d = json.load(f)
    K = np.array(d["camera_matrix"], dtype=np.float64)
    dist = np.array(d["dist_coefficients"], dtype=np.float64).reshape(-1)
    res = d.get("image_resolution")
    size = (int(res["width"]), int(res["height"])) if res else None
    return K, dist, size


# ------------------------------------------------------------------------------
# DETECTION
# ------------------------------------------------------------------------------
def refine_on_original(gray, corners_up, scale):
    """Map corners from the scaled image to the original (half-pixel correct),
    then refine with cornerSubPix on the original image."""
    c = np.asarray(corners_up, dtype=np.float32).reshape(-1, 1, 2)
    if scale != 1.0:
        c = (c + 0.5) / scale - 0.5
    refined = c.copy()
    cv2.cornerSubPix(
        gray, refined, (SUBPIX_WIN, SUBPIX_WIN), (-1, -1),
        (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4),
    )
    shift = np.linalg.norm((refined - c).reshape(-1, 2), axis=1)
    refined[shift > MAX_SUBPIX_SHIFT_PX] = c[shift > MAX_SUBPIX_SHIFT_PX]
    return refined


def detect(detector, gray, mode):
    """mode 'first': first scale that finds >= MIN_CORNERS corners.
       mode 'best' : scale that finds the most corners."""
    best = None
    for scale in DETECTION_SCALES:
        if scale == 1.0:
            test_img = gray
        else:
            test_img = cv2.resize(
                gray, (0, 0), fx=scale, fy=scale,
                interpolation=cv2.INTER_CUBIC if scale > 1.0 else cv2.INTER_AREA,
            )
        c, i, _, _ = detector.detectBoard(test_img)
        if i is None or len(i) < MIN_CORNERS:
            continue
        cand = (refine_on_original(gray, c, scale), i, scale)
        if mode == "first":
            return cand
        if best is None or len(i) > len(best[1]):
            best = cand
    return best


# ------------------------------------------------------------------------------
# POSE + DISTANCES
# ------------------------------------------------------------------------------
def pose_and_distance(obj_pts, img_pts, K, dist, centre):
    """Run PnP with a given distortion vector. Returns dict with distance etc."""
    ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RuntimeError("solvePnP failed")
    proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, K, dist)
    pts2d = img_pts.reshape(-1, 2)
    err = np.linalg.norm(proj.reshape(-1, 2) - pts2d, axis=1)

    R, _ = cv2.Rodrigues(rvec)
    t = tvec.reshape(3)
    p_cam = R @ centre + t
    d = float(np.linalg.norm(p_cam))
    normal = R[:, 2]
    cos_inc = abs(float(normal @ p_cam)) / d
    incidence = float(np.degrees(np.arccos(np.clip(cos_inc, 0.0, 1.0))))
    return {
        "rms_px": float(np.sqrt(np.mean(err ** 2))),
        "max_px": float(err.max()),
        "dist_m": d,
        "depth_m": float(p_cam[2]),
        "incidence_deg": incidence,
        "cam_centre_board": -R.T @ t,
        "rvec": rvec, "tvec": tvec,
    }


def estimate_pose(board, corners, ids, K, dist, centre):
    obj_pts, img_pts = board.matchImagePoints(corners, ids)
    r = pose_and_distance(obj_pts, img_pts, K, dist, centre)
    pts2d = img_pts.reshape(-1, 2)
    r.update({
        "n_corners": int(len(ids)),
        "span_px": (float(np.ptp(pts2d[:, 0])), float(np.ptp(pts2d[:, 1]))),
        "corners": corners, "ids": ids,
        "obj_pts": obj_pts, "img_pts": img_pts,
    })
    return r


def radial_info(r, K, dist, centre):
    """Where the board centre sits in the image and how strong the distortion
    polynomial is there (normalized radius r_u, scale factor 1 + k1 r^2 + k2 r^4 [+ k3 r^6])."""
    px, _ = cv2.projectPoints(centre.reshape(1, 1, 3), r["rvec"], r["tvec"], K, dist)
    px = px.reshape(1, 1, 2)
    norm = cv2.undistortPoints(px, K, dist).reshape(2)
    r_u = float(np.hypot(norm[0], norm[1]))
    k1 = dist[0] if len(dist) > 0 else 0.0
    k2 = dist[1] if len(dist) > 1 else 0.0
    k3 = dist[4] if len(dist) > 4 else 0.0
    factor = 1 + k1 * r_u ** 2 + k2 * r_u ** 4 + k3 * r_u ** 6
    return px.reshape(2), r_u, float(factor)


def distortion_sensitivity(r, K, dist, centre):
    """Re-solve PnP with simplified distortion vectors to see how much the
    distance depends on the (possibly badly constrained) k2/k3 terms."""
    variants = [("calibrated", dist.copy())]
    if len(dist) >= 2:
        k1_only = np.zeros_like(dist)
        k1_only[0] = dist[0]
        variants.append(("k1 only", k1_only))
    variants.append(("no distortion", np.zeros_like(dist)))
    out = []
    for label, d in variants:
        try:
            s = pose_and_distance(r["obj_pts"], r["img_pts"], K, d, centre)
            out.append((label, s["dist_m"], s["rms_px"]))
        except RuntimeError:
            out.append((label, float("nan"), float("nan")))
    return out


def save_debug_image(img, res, K, dist, centre, name, tag, out_dir):
    vis = img.copy()
    h, w = vis.shape[:2]
    s = max(1.0, w / 1920.0)
    corners = np.asarray(res["corners"], dtype=np.float32).reshape(-1, 1, 2)
    ids = np.asarray(res["ids"], dtype=np.int32).reshape(-1, 1)
    cv2.aruco.drawDetectedCornersCharuco(vis, corners, ids, (0, 255, 0))
    cv2.drawFrameAxes(vis, K, dist, res["rvec"], res["tvec"], 0.1, int(3 * s))
    px, _ = cv2.projectPoints(centre.reshape(1, 1, 3), res["rvec"], res["tvec"], K, dist)
    u, v = int(round(px[0, 0, 0])), int(round(px[0, 0, 1]))
    cv2.circle(vis, (u, v), int(14 * s), (0, 0, 255), -1)
    cv2.circle(vis, (u, v), int(18 * s), (255, 255, 255), int(3 * s))
    label = f"{name}: lens->centre {res['dist_m']:.3f} m"
    cv2.putText(vis, label, (u + int(26 * s), v - int(10 * s)),
                cv2.FONT_HERSHEY_SIMPLEX, 1.0 * s, (0, 255, 255), int(3 * s))
    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / f"debug_{name}_{tag}.jpg"
    cv2.imwrite(str(path), vis)
    return path


# ------------------------------------------------------------------------------
# PER-CAMERA ANALYSIS
# ------------------------------------------------------------------------------
def analyse_camera(name, cfg, board, detector, centre, out_dir, tape):
    print("\n" + "=" * 70)
    print(name)
    print("=" * 70)
    img = cv2.imread(cfg["image"])
    if img is None:
        raise FileNotFoundError(f"[{name}] Could not read image: {cfg['image']}")
    h, w = img.shape[:2]
    K, dist, res_json = load_intrinsics(cfg["intrinsics"])

    print(f"intrinsics file      : {cfg['intrinsics']}")
    print(f"image size           : {w} x {h}")
    if res_json is not None:
        print(f"intrinsics are for   : {res_json[0]} x {res_json[1]}")
        if (w, h) != res_json:
            print("  WARNING: image size differs from the intrinsics size. Distances will be")
            print("           wrong unless K matches this image exactly (orientation, crop, grid).")
    print(f"fx={K[0, 0]:.1f}  fy={K[1, 1]:.1f}  (fx/fy = {K[0, 0] / K[1, 1]:.3f})   "
          f"cx={K[0, 2]:.1f}  cy={K[1, 2]:.1f}   (image centre {w / 2:.0f}, {h / 2:.0f})")
    print(f"distortion           : {np.array2string(dist, precision=4)}")

    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    results = {}
    for mode, label in (("pipeline", "first"), ("best", "best")):
        det = detect(detector, gray, label)
        if det is None:
            print(f"[{mode}] no ChArUco board found")
            results[mode] = None
            continue
        corners, ids, scale = det
        r = estimate_pose(board, corners, ids, K, dist, centre)
        r["scale"] = scale
        results[mode] = r

        print(f"\n[{mode}] detection at scale {scale}x -> {r['n_corners']} corners")
        print(f"   PnP reprojection error : rms {r['rms_px']:.2f} px, max {r['max_px']:.2f} px")
        print(f"   pattern size in image  : {r['span_px'][0]:.0f} x {r['span_px'][1]:.0f} px")
        print(f"   board angle to camera  : {r['incidence_deg']:.0f} deg (0 = squarely facing the camera)")
        print(f"   lens -> pattern centre : {r['dist_m']:.3f} m   (along the optical axis: {r['depth_m']:.3f} m)")
        if r["rms_px"] > WARN_REPROJ_PX:
            print("   WARNING: high reprojection error (bad corners or wrong intrinsics).")
        if max(r["span_px"]) < WARN_BOARD_PX:
            print("   WARNING: board is small in the image; depth is sensitive to errors.")
        if r["incidence_deg"] > WARN_INCIDENCE_DEG:
            print("   WARNING: board is very oblique to this camera; pose is unreliable.")

    shown = results["best"] or results["pipeline"]
    if shown is not None:
        # ---- diagnostics: is the distance driven by the distortion model? ----
        px, r_u, factor = radial_info(shown, K, dist, centre)
        print("\n   --- DIAGNOSTICS ---")
        print(f"   board centre in image  : ({px[0]:.0f}, {px[1]:.0f}) px, "
              f"normalized radius {r_u:.2f}, distortion scale factor {factor:.3f}")
        if r_u > WARN_RADIUS and len(dist) > 1 and abs(dist[1]) > 0.3:
            print("   WARNING: board is far from the centre AND k2 is large; distortion model")
            print("            is probably unconstrained here. Consider a k1-only calibration")
            print("            and/or calibration frames that cover this region.")
        print("   distance vs distortion model (large spread => distortion model is the problem):")
        for lab, dm, rms in distortion_sensitivity(shown, K, dist, centre):
            print(f"      {lab:<14} {dm:.3f} m   (reproj rms {rms:.2f} px)")

        est = shown["dist_m"] - OPTICAL_CENTRE_BEHIND_GLASS_M
        t = tape.get(name)
        if t is not None:
            ratio = t / est
            print(f"   tape {t:.3f} m vs estimate {est:.3f} m -> error {100 * (est - t) / t:+.1f}%")
            print(f"   implied fx if error were all focal length : {K[0, 0] * ratio:.1f} "
                  f"(current {K[0, 0]:.1f})")
            print(f"   implied square length if all board size   : {SQUARE_LENGTH_M * ratio * 1000:.2f} mm "
                  f"(current {SQUARE_LENGTH_M * 1000:.2f} mm)")

        path = save_debug_image(img, shown, K, dist, centre, name,
                                "best" if results["best"] else "pipeline", out_dir)
        print(f"\n   debug image: {path}")
        print("   (the red dot should sit on the middle of the black/white pattern)")
    return results


# ------------------------------------------------------------------------------
# SUMMARY
# ------------------------------------------------------------------------------
def fmt_tape(value, tape):
    if tape is None:
        return "      -        -"
    diff = value - tape
    return f"{tape:7.3f} {diff * 100:+7.1f} cm ({100 * diff / tape:+.1f}%)"


def print_summary(all_results, tape, tape_c2c):
    for mode, title in (("pipeline", "PIPELINE-STYLE DETECTION (first scale with enough corners)"),
                        ("best", "BEST-SCALE DETECTION (scale with the most corners)")):
        print("\n" + "=" * 70)
        print(title)
        print("=" * 70)
        print(f"{'camera':<8}{'corners':>8}{'rms px':>8}{'angle':>7}{'lens->centre':>14}"
              f"{'depth z':>10}   tape    error")
        for name, res in all_results.items():
            r = res[mode]
            if r is None:
                print(f"{name:<8}  not detected")
                continue
            d = r["dist_m"] - OPTICAL_CENTRE_BEHIND_GLASS_M
            print(f"{name:<8}{r['n_corners']:>8}{r['rms_px']:>8.2f}{r['incidence_deg']:>6.0f}d"
                  f"{d:>13.3f}m{r['depth_m']:>9.3f}m   "
                  f"{fmt_tape(d, tape.get(name))}")
        names = [n for n in all_results if all_results[n][mode] is not None]
        for a, b in itertools.combinations(names, 2):
            ca = all_results[a][mode]["cam_centre_board"]
            cb = all_results[b][mode]["cam_centre_board"]
            d = float(np.linalg.norm(ca - cb))
            t = tape_c2c if (a, b) == (names[0], names[1]) else None
            print(f"{a} <-> {b} camera-to-camera distance: {d:.3f} m   "
                  f"{fmt_tape(d, t) if t is not None else ''}")
    print("\nNote: camera-to-camera distance is only valid if both images show the board in the")
    print("same physical position. Each camera's pose is solved independently (the old LM")
    print("'bundle adjustment' step was removed because it could not change the result).")


def main(cameras=CAMERAS, tape=TAPE_LENS_TO_CENTER_M, tape_c2c=TAPE_CAM_TO_CAM_M, out_dir=OUT_DIR):
    board, detector = make_board_and_detector()
    centre = board_pattern_centre(board)
    print(f"OpenCV {cv2.__version__}")
    print(f"board: {SQUARES_X}x{SQUARES_Y}, square {SQUARE_LENGTH_M * 1000:.2f} mm, "
          f"marker {MARKER_LENGTH_M * 1000:.2f} mm")
    print(f"pattern centre in board coordinates: {np.round(centre, 4)} m "
          f"(expected ~ [{SQUARES_X * SQUARE_LENGTH_M / 2:.4f}, {SQUARES_Y * SQUARE_LENGTH_M / 2:.4f}, 0])")
    all_results = {}
    for name, cfg in cameras.items():
        all_results[name] = analyse_camera(name, cfg, board, detector, centre, out_dir, tape)

    print_summary(all_results, tape, tape_c2c)
    return all_results


if __name__ == "__main__":
    os.chdir(os.path.dirname(os.path.abspath(__file__)))
    main()