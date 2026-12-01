# # # Detects only person 0


# import os

# # Must be set BEFORE importing NumPy / OpenCV / Pose2Sim
# os.environ["KMP_DUPLICATE_LIB_OK"] = "TRUE"
# os.chdir(os.path.dirname(os.path.abspath(__file__)))

# import json
# import shutil
# from pathlib import Path

# import cv2
# import numpy as np
# import pandas as pd
# from scipy.signal import find_peaks

# from multiset_extrinsics import calibrate_multiset

# SUBJECT_HEIGHT_M = 1.73
# TREADMILL_SPEED_KMH = 3.0

# CALIB_CAM1_JSON = "abhi_fullhd_charuco_better.json"
# CALIB_CAM2_JSON = "lek_fullhd_charuco_better.json"

# # ------------------------------------------------------------------------------
# # MULTIPLE CHARUCO IMAGE SETS FOR EXTRINSICS
# # ------------------------------------------------------------------------------
# IMG_CAM1_PATHS = [
#     r"c:\Users\Genrobotics\Downloads\snap_1_front.jpg",
#     r"c:\Users\Genrobotics\Downloads\snap_2_front.jpg",
#     r"c:\Users\Genrobotics\Downloads\snap_3_front.jpg"
# ]
# IMG_CAM2_PATHS = [
#     r"c:\Users\Genrobotics\Downloads\snap_1_side.jpg",
#     r"c:\Users\Genrobotics\Downloads\snap_2_side.jpg",
#     r"c:\Users\Genrobotics\Downloads\snap_3_side.jpg"
# ]

# assert len(IMG_CAM1_PATHS) == len(IMG_CAM2_PATHS), \
#     "need one Cam1 and one Cam2 image per board position"
# EXTRINSIC_SETS = [{"Cam1": a, "Cam2": b} for a, b in zip(IMG_CAM1_PATHS, IMG_CAM2_PATHS)]

# VID_CAM1_PATH = r"c:\Users\Genrobotics\Downloads\abhay_front_20s.mp4"
# VID_CAM2_PATH = r"c:\Users\Genrobotics\Downloads\abhay_side_20s.mp4"

# SQUARES_X = 8   # columns
# SQUARES_Y = 6   # rows
# SQUARE_LENGTH_M = 0.0435  # 4.35 cm
# MARKER_LENGTH_M = 0.0290  # 2.9 cm

# # Only this person (index in each camera's Pose2Sim pose output) is kept, triangulated and
# # analysed. Both cameras are reduced to this person right after pose estimation by
# # keep_only_person(); afterwards the subject is index 0 in every camera's json files.
# # Index 0 is whoever Pose2Sim lists first in each json; if the two cameras list the subject
# # at different positions, use a per-camera dict here, e.g. {"Cam1": 0, "Cam2": 1}.
# SUBJECT_PERSON_INDEX = 0
# CAMERA_NAMES = ("Cam1", "Cam2")


# def _subject_index(cam_name):
#     if isinstance(SUBJECT_PERSON_INDEX, dict):
#         return SUBJECT_PERSON_INDEX[cam_name]
#     return SUBJECT_PERSON_INDEX


# # Gait-event filtering
# EDGE_TRIM_FRAMES = 10        # ignore heel strikes this close to the clip start/end
# FROZEN_WINDOW = 2            # frames on each side used to detect a frozen marker
# FROZEN_TOL_M = 1e-4          # marker moving less than this over the window = frozen

# # Pose2Sim configuration for Native Calibration and Synchronization
# CALIB_SYNC_CONFIG = {
#     "project": {"project_dir": "."},
#     "synchronization": {
#         "synchronization_gui": False,
#         "display_sync_plots": False,
#         "save_sync_plots": True,
#         "keypoints_to_consider": ["RWrist", "LWrist", "RAnkle", "LAnkle"],
#         "approx_time_maxspeed": "auto",
#         "time_range_around_maxspeed": 2.0,
#         "likelihood_threshold_synchronization": 0.4,
#         "filter_cutoff": 6,
#         "filter_order": 4,
#     },
# }

# # Synchronization: Pose2Sim estimates the camera offset from the 2D keypoints (it never touches
# # the video files) and writes time-shifted copies of the keypoint JSONs to 'pose-sync'.
# # Triangulation prefers 'pose-sync' over 'pose'. For steady treadmill walking the correlation
# # has near-equal peaks one step/stride apart, so the offset it picks can be wrong.
# #   False -> still run it and keep its plots/offset for reference (moved to SYNC_REFERENCE_DIR),
# #            but triangulate the UNshifted keypoints ('pose'). Use this when the videos are
# #            already started together.
# #   True  -> old behaviour: triangulate the shifted keypoints from 'pose-sync'.
# APPLY_SYNC_TO_TRIANGULATION = False
# SYNC_REFERENCE_DIR = "sync_reference"

# # Annotated videos of ONE person: a stickman plus labelled hips / knees / ankles (R_Knee, L_Knee, ...)
# # and small markers on the other points below the neck. Nothing is drawn on the head or neck.
# # Drawn from that person's 2D keypoints in the original 'pose' json files (independent of the
# # synchronization above). Both cameras' json files were already reduced to the subject by
# # keep_only_person(), so in both cameras the subject is always index 0 and nobody else is drawn.
# ANNOTATE_VIDEOS = True
# ANNOTATED_DIR = "annotated_videos"       # not 'videos/': Pose2Sim would treat extra files there as cameras
# ANNOTATE_MIN_CONF = 0.3                   # skip keypoints the pose model is unsure about
# ANNOTATE_SKELETON = True                   # draw the stickman (bones) below the neck
# ANNOTATE_SMOOTH_CUTOFF_HZ = 6.0           # low-pass for the drawn points (0 = off); same as the 3D filter
# ANNOTATE_MAX_GAP_FRAMES = 6               # interpolate gaps up to this long; longer gaps are not drawn

# OUTPUT_CSV = "pose-3d/gait_per_frame.csv"

# # Extra tables written next to OUTPUT_CSV, everything the patient report needs:
# #   gait_cycles.csv        one row per stride (per foot): times, lengths, stance/swing, support
# #                          phases, foot rotation, peak joint angles
# #   gait_cycle_curves.csv  hip / knee / ankle angle over 0-100 % of the gait cycle (mean, SD per foot)
# #   gait_report_summary.csv  the report parameters, left / right / overall mean +- SD
# CYCLES_CSV = "pose-3d/gait_cycles.csv"
# CURVES_CSV = "pose-3d/gait_cycle_curves.csv"
# SUMMARY_CSV = "pose-3d/gait_report_summary.csv"
# CYCLE_MIN_S, CYCLE_MAX_S = 0.6, 2.5      # a stride outside this duration is not used
# TOE_OFF_WINDOW = (0.40, 0.90)            # toe-off is searched in this part of the stride
# MIDSTANCE = (0.25, 0.75)                 # part of stance used for the foot rotation angle


# # ==============================================================================
# # CALIBRATION WITHOUT POSE2SIM'S calibration() STEP
# #   intrinsics  : read from your two JSON files
# #   extrinsics  : cv2.solvePnP on the ChArUco board photo of each camera
# #   output      : Calibration/Calib.toml  (Pose2Sim format, read by triangulation)
# # The two photos must show the board in the SAME place (not moved between shots),
# # otherwise the two cameras end up in different world frames.
# # ==============================================================================
# CALIB_DIR = "Calibration"
# # Optional: if automatic board detection fails, give the board region by hand,
# # in PHOTO pixels: (x0, y0, x1, y1). Example: BOARD_ROI = {"Cam1": (1700, 1250, 2300, 1700)}
# BOARD_ROI = {}


# def _load_intrinsics(json_path, img_w, img_h):
#     with open(json_path) as f:
#         d = json.load(f)
#     K = np.array(d["camera_matrix"], dtype=np.float64).reshape(3, 3)
#     dist = np.array(d["dist_coefficients"], dtype=np.float64).flatten()
#     dist = np.concatenate([dist, np.zeros(max(0, 5 - len(dist)))])[:5]
#     res = d.get("image_resolution", {})
#     jw, jh = res.get("width", img_w), res.get("height", img_h)
#     if (jw, jh) != (img_w, img_h):
#         # photo has a different resolution than the calibration: rescale K
#         sx, sy = img_w / jw, img_h / jh
#         print(f"  WARNING: {json_path} is for {jw}x{jh} but photo is {img_w}x{img_h}; rescaling K")
#         K[0, :] *= sx
#         K[1, :] *= sy
#     if abs(dist[4]) > 1e-9:
#         print(f"  NOTE: k3={dist[4]:.4f} in {json_path} is dropped (Pose2Sim stores 4 coefficients).")
#     return K, dist[:4]


# DICT_NAMES = ["DICT_4X4_50", "DICT_4X4_100", "DICT_4X4_250", "DICT_4X4_1000",
#               "DICT_5X5_50", "DICT_5X5_100", "DICT_5X5_250", "DICT_5X5_1000",
#               "DICT_6X6_50", "DICT_6X6_100", "DICT_6X6_250", "DICT_6X6_1000",
#               "DICT_7X7_250", "DICT_ARUCO_ORIGINAL"]


# def _marker_detector(dic):
#     ar = cv2.aruco
#     if hasattr(ar, "ArucoDetector"):
#         det = ar.ArucoDetector(dic, ar.DetectorParameters())
#         return lambda g: det.detectMarkers(g)
#     return lambda g: ar.detectMarkers(g, dic)


# def _make_board(dict_name, legacy=False):
#     ar = cv2.aruco
#     dic = ar.getPredefinedDictionary(getattr(ar, dict_name))
#     if hasattr(ar, "CharucoBoard_create"):
#         board = ar.CharucoBoard_create(SQUARES_X, SQUARES_Y, SQUARE_LENGTH_M, MARKER_LENGTH_M, dic)
#     else:
#         board = ar.CharucoBoard((SQUARES_X, SQUARES_Y), SQUARE_LENGTH_M, MARKER_LENGTH_M, dic)
#         if hasattr(board, "setLegacyPattern"):
#             board.setLegacyPattern(legacy)
#     return board, dic


# def _charuco_corners(gray, board, dic, K, dist4):
#     ar = cv2.aruco
#     if hasattr(ar, "CharucoDetector"):
#         c, i, _, _ = ar.CharucoDetector(board).detectBoard(gray)
#         return (None, None) if i is None else (i.flatten(), c.reshape(-1, 2))
#     mc, mi, _ = _marker_detector(dic)(gray)
#     if mi is None or len(mi) == 0:
#         return None, None
#     _, c, i = ar.interpolateCornersCharuco(mc, mi, gray, board, K, dist4)
#     return (None, None) if i is None else (i.flatten(), c.reshape(-1, 2))


# def _det_params():
#     """Detector settings for SMALL markers (the board is only ~300 px wide in a 4K frame)."""
#     ar = cv2.aruco
#     p = ar.DetectorParameters()
#     p.adaptiveThreshWinSizeMax = 63
#     p.minMarkerPerimeterRate = 0.005
#     p.cornerRefinementMethod = ar.CORNER_REFINE_SUBPIX
#     return p


# def _detect_markers_tuned(g, dic):
#     ar = cv2.aruco
#     prm = _det_params()
#     if hasattr(ar, "ArucoDetector"):
#         c, i, _ = ar.ArucoDetector(dic, prm).detectMarkers(g)
#     else:
#         c, i, _ = ar.detectMarkers(g, dic, parameters=prm)
#     return c, i


# def _seed_roi(g, dic):
#     """Find the board region: detect the few markers visible at full size / 2x, keep the
#     biggest cluster, return (x0, y0, x1, y1, marker_side_px) in photo pixels, or None."""
#     for sc in (1, 2):
#         im = cv2.resize(g, None, fx=sc, fy=sc, interpolation=cv2.INTER_CUBIC) if sc > 1 else g
#         c, i = _detect_markers_tuned(im, dic)
#         if i is None or len(i) < 3:
#             continue
#         pts = np.array([m.reshape(4, 2) for m in c]) / sc          # (n,4,2)
#         ctr = pts.mean(1)
#         side = float(np.median(np.linalg.norm(pts[:, 0] - pts[:, 1], axis=1)))
#         med = np.median(ctr, axis=0)
#         keep = np.linalg.norm(ctr - med, axis=1) < 15 * side
#         if keep.sum() < 3:
#             continue
#         P = pts[keep].reshape(-1, 2)
#         x0, y0 = P.min(0)
#         x1, y1 = P.max(0)
#         pad = 0.6 * max(x1 - x0, y1 - y0)
#         h, w = g.shape
#         return (int(max(0, x0 - pad)), int(max(0, y0 - pad)),
#                 int(min(w, x1 + pad)), int(min(h, y1 + pad)), side)
#     return None


# def _charuco_in_roi(g, roi, side, board, dic, K, dist4):
#     """Detect the ChArUco corners inside an upscaled crop; return corners in photo pixels."""
#     x0, y0, x1, y1 = roi[:4]
#     crop = g[y0:y1, x0:x1]
#     scale = float(np.clip(70.0 / max(side, 1.0), 1.0, 6.0)) if side else 4.0
#     big = cv2.resize(crop, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
#     ar = cv2.aruco
#     if hasattr(ar, "CharucoDetector"):
#         cd = ar.CharucoDetector(board, ar.CharucoParameters(), _det_params())
#         c, i, _, _ = cd.detectBoard(big)
#         if i is None:
#             return None, None
#         ids, c2d = i.flatten(), c.reshape(-1, 2)
#     else:
#         mc, mi = _detect_markers_tuned(big, dic)
#         if mi is None or len(mi) == 0:
#             return None, None
#         _, c, i = ar.interpolateCornersCharuco(mc, mi, big, board)
#         if i is None:
#             return None, None
#         ids, c2d = i.flatten(), c.reshape(-1, 2)
#     return ids, c2d / scale + np.array([x0, y0], dtype=np.float64)


# def _find_board(gray, K, dist4, name, manual_roi=None):
#     """Locate the ChArUco board in a photo where it is small, then detect its corners
#     in an upscaled crop. Falls back to other dictionaries / the legacy pattern."""
#     names = ["DICT_4X4_250"] + [n for n in DICT_NAMES if n != "DICT_4X4_250"]
#     seen = {}
#     for dn in names:
#         if not hasattr(cv2.aruco, dn):
#             continue
#         for legacy in (False, True):
#             if legacy and hasattr(cv2.aruco, "CharucoBoard_create"):
#                 continue
#             board, dic = _make_board(dn, legacy)
#             roi = (tuple(manual_roi) + (0,)) if manual_roi else _seed_roi(gray, dic)
#             if roi is None:
#                 seen[dn] = 0
#                 continue
#             seen[dn] = 1
#             ids, c2d = _charuco_in_roi(gray, roi, roi[4], board, dic, K, dist4)
#             if ids is not None and len(ids) >= 6:
#                 if dn != "DICT_4X4_250" or legacy:
#                     print(f"  {name}: board found with {dn}, legacy_pattern={legacy} "
#                           f"(not your configured setting)")
#                 print(f"  {name}: board region x={roi[0]}..{roi[2]}, y={roi[1]}..{roi[3]}")
#                 return board, ids, c2d, gray
#         if manual_roi is not None:
#             break
#     print(f"  {name}: dictionaries where a marker cluster was found: "
#           f"{[k for k, v in seen.items() if v]}")
#     return None, None, None, None


# def _pose_from_photo(img_path, json_path, name):
#     img = cv2.imread(img_path)
#     if img is None:
#         raise FileNotFoundError(f"Cannot read ChArUco photo for {name}: {img_path}")
#     h, w = img.shape[:2]
#     print(f"  {name}: photo is {w}x{h}")
#     K, dist4 = _load_intrinsics(json_path, w, h)
#     gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
#     board, ids, c2d, _ = _find_board(gray, K, dist4, name, BOARD_ROI.get(name))
#     dbg = f"calib_debug_{name}.jpg"
#     if ids is None:
#         cv2.imwrite(dbg, cv2.resize(img, (w // 3, h // 3)))
#         raise RuntimeError(
#             f"{name}: ChArUco board not found in {img_path}.\n"
#             f"  Look at {dbg}: is the whole board sharp, flat, un-glared and large enough "
#             f"(each marker >= ~25 px)? Also check SQUARES_X/Y={SQUARES_X}x{SQUARES_Y} "
#             f"and that those are SQUARES (not markers) across x down.")
#     obj = _board_corner_xyz(board)[ids]
#     ok, rvec, tvec = cv2.solvePnP(obj, c2d.reshape(-1, 1, 2), K, dist4, flags=cv2.SOLVEPNP_ITERATIVE)
#     if not ok:
#         raise RuntimeError(f"{name}: solvePnP failed")
#     proj, _ = cv2.projectPoints(obj, rvec, tvec, K, dist4)
#     err = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - c2d) ** 2, axis=1))))
#     C = (-cv2.Rodrigues(rvec)[0].T @ tvec).flatten()
#     vis = img.copy()
#     for p in c2d:
#         cv2.circle(vis, (int(p[0]), int(p[1])), 5, (0, 255, 0), -1)
#     cv2.imwrite(dbg, cv2.resize(vis, (w // 3, h // 3)))
#     print(f"  {name}: {len(ids)} corners, reprojection RMS = {err:.2f} px, "
#           f"camera-to-board distance = {np.linalg.norm(C):.2f} m  (debug image: {dbg})")
#     if err > 3:
#         print(f"  WARNING: {name} reprojection error is high; the pose may be unreliable.")
#     return dict(K=K, dist=dist4, rvec=rvec.flatten(), tvec=tvec.flatten(), size=[w, h], err=err, C=C)


# def _board_corner_xyz(board):
#     pts = board.getChessboardCorners() if hasattr(board, "getChessboardCorners") else board.chessboardCorners
#     return np.asarray(pts, dtype=np.float64).reshape(-1, 3)


# def calibrate_native():
#     """Build Calibration/Calib.toml from the JSON intrinsics + ChArUco photos and
#     return the two camera centres (same world frame as the Pose2Sim TRC)."""
#     # Intrinsics + image size per camera (size taken from the first board photo)
#     cams = {}
#     for name, jpath in (("Cam1", CALIB_CAM1_JSON), ("Cam2", CALIB_CAM2_JSON)):
#         img0 = cv2.imread(EXTRINSIC_SETS[0][name])
#         if img0 is None:
#             raise FileNotFoundError(f"Cannot read ChArUco photo for {name}: {EXTRINSIC_SETS[0][name]}")
#         h, w = img0.shape[:2]
#         print(f"  {name}: photo is {w}x{h}, {len(EXTRINSIC_SETS)} board position(s)")
#         K, dist4 = _load_intrinsics(jpath, w, h)
#         cams[name] = dict(K=K, dist=dist4, size=[w, h])

#     # Board + detector (tuned for small markers), then joint multi-set extrinsics
#     board, _ = _make_board("DICT_4X4_250")
#     detector = cv2.aruco.CharucoDetector(board, cv2.aruco.CharucoParameters(), _det_params())
#     calib = calibrate_multiset(
#         EXTRINSIC_SETS,
#         {n: (c["K"], c["dist"]) for n, c in cams.items()},
#         board, detector,
#     )
#     for name in cams:
#         rvec, tvec, _C = calib[name]
#         cams[name]["rvec"] = np.asarray(rvec, dtype=np.float64).flatten()
#         cams[name]["tvec"] = np.asarray(tvec, dtype=np.float64).flatten()

#     def fl(a):
#         return "[" + ", ".join(repr(float(x)) for x in a) + "]"

#     lines = []
#     for name, c in cams.items():
#         K = c["K"]
#         lines += [
#             f"[{name}]",
#             f'name = "{name}"',
#             f"size = [ {float(c['size'][0])}, {float(c['size'][1])},]",
#             "matrix = [ " + ", ".join(fl(r) for r in K) + ",]",
#             "distortions = " + fl(c["dist"]),
#             "rotation = " + fl(c["rvec"]),
#             "translation = " + fl(c["tvec"]),
#             "fisheye = false",
#             "",
#         ]
#     lines += ["[metadata]", "adjusted = false", "error = 0.0", ""]

#     # Remove calib-2d left over from the previous attempt (an empty/odd 'calib*' folder
#     # could be picked up by Pose2Sim instead of 'Calibration').
#     if Path("calib-2d").exists():
#         shutil.rmtree("calib-2d")
#     os.makedirs(CALIB_DIR, exist_ok=True)
#     for old in Path(CALIB_DIR).glob("*.toml"):
#         old.unlink()
#     toml_path = Path(CALIB_DIR) / "Calib.toml"
#     toml_path.write_text("\n".join(lines))

#     # read back to make sure the file parses and the centres match
#     import toml
#     data = toml.load(toml_path)
#     out = []
#     for name in ("Cam1", "Cam2"):
#         R, _ = cv2.Rodrigues(np.array(data[name]["rotation"], dtype=np.float64))
#         out.append((-R.T @ np.array(data[name]["translation"], dtype=np.float64)).flatten())
#     sep = np.linalg.norm(out[0] - out[1])
#     print(f"  wrote {toml_path}; distance between the two cameras = {sep:.2f} m")
#     return out[0], out[1]


# # ==============================================================================
# # KEEP ONLY THE SUBJECT (PERSON 0) IN EACH CAMERA
# # ==============================================================================
# def keep_only_person(cam_name, person_index, backup_root="pose_all_people_backup"):
#     """Rewrite every pose json of `cam_name` so that only people[person_index] remains.
#     The untouched originals are copied to `backup_root` first."""
#     cam_dir = next((p for p in sorted(Path("pose").iterdir())
#                     if p.is_dir() and cam_name in p.name and "json" in p.name), None)
#     if cam_dir is None:
#         raise FileNotFoundError(f"No pose json folder for {cam_name}")
#     backup_dir = Path(backup_root) / cam_dir.name
#     if backup_dir.exists():
#         shutil.rmtree(backup_dir)
#     backup_dir.parent.mkdir(exist_ok=True)
#     shutil.copytree(cam_dir, backup_dir)

#     kept = missing = 0
#     for jf in sorted(cam_dir.glob("*.json")):
#         with open(jf) as f:
#             data = json.load(f)
#         people = data.get("people", [])
#         if person_index < len(people):
#             data["people"] = [people[person_index]]
#             kept += 1
#         else:
#             data["people"] = []
#             missing += 1
#         with open(jf, "w") as f:
#             json.dump(data, f)
#     print(f"{cam_name}: kept person {person_index} in {kept} frames, not found in {missing} frames")


# # ==============================================================================
# # READ THE FILTERED TRC
# # ==============================================================================
# def read_trc(trc_file):
#     """Returns frames, time, markers. Marker positions are reordered with [2, 0, 1] from the
#     TRC's own axis order into the calibration (board) frame, i.e. the same frame as the
#     camera centres from Calib.toml. Units are whatever the TRC header says (metres here)."""
#     with open(trc_file) as f:
#         lines = f.read().splitlines()

#     hi = next(i for i, l in enumerate(lines) if l.startswith("Frame#\tTime"))

#     # Check units from the header (line 3 holds the values, line 2 the names)
#     units = "m"
#     try:
#         names_line = lines[hi - 2].split("\t")
#         values_line = lines[hi - 1].split("\t")
#         units = values_line[names_line.index("Units")].strip()
#     except (ValueError, IndexError):
#         pass
#     scale = 0.001 if units.lower() == "mm" else 1.0
#     if units.lower() not in ("m", "mm"):
#         print(f"WARNING: unexpected TRC units '{units}', assuming metres.")

#     header = lines[hi].split("\t")[2:]
#     names = [header[i].strip() for i in range(0, len(header), 3)]
#     df = pd.read_csv(trc_file, sep="\t", skiprows=hi + 2, header=None)
#     frames = pd.to_numeric(df.iloc[:, 0], errors="coerce").to_numpy(float)
#     df, frames = df[np.isfinite(frames)], frames[np.isfinite(frames)]
#     time = pd.to_numeric(df.iloc[:, 1], errors="coerce").to_numpy(float)

#     markers = {}
#     for k, name in enumerate(names):
#         if name:
#             xyz = np.array(df.iloc[:, 2 + 3 * k: 5 + 3 * k].apply(pd.to_numeric, errors="coerce"),
#                            dtype=float)
#             xyz[np.linalg.norm(np.nan_to_num(xyz), axis=1) < 1e-8] = np.nan
#             markers[name] = xyz[:, [2, 0, 1]] * scale   # TRC (X,Y,Z) -> board frame (Z,X,Y)
#     return frames, time, markers


# def fill_gaps(xyz):
#     """Linear interpolation over NaN gaps. If a marker has almost no valid data,
#     returns an all-NaN array instead of raising, so one bad marker doesn't abort the run."""
#     xyz = xyz.copy()
#     t = np.arange(len(xyz))
#     for k in range(3):
#         ok = np.isfinite(xyz[:, k])
#         if ok.sum() < 2:
#             return np.full_like(xyz, np.nan)
#         xyz[:, k] = np.interp(t, t[ok], xyz[ok, k])
#     return xyz


# def frozen_mask(xyz, win=FROZEN_WINDOW, tol=FROZEN_TOL_M):
#     """True where a marker is (nearly) not moving over a +/- win frame window,
#     i.e. a held / filled value rather than real motion."""
#     n = len(xyz)
#     mask = np.zeros(n, dtype=bool)
#     for i in range(n):
#         seg = xyz[max(0, i - win): min(n, i + win + 1)]
#         mask[i] = np.all(np.ptp(seg, axis=0) < tol)
#     return mask


# # ==============================================================================
# # BODY AXES AND JOINT ANGLES
# # ==============================================================================
# JOINT_COLUMNS = ["R_Hip_Flexion_deg", "L_Hip_Flexion_deg",
#                  "R_Knee_Flexion_deg", "L_Knee_Flexion_deg",
#                  "R_Ankle_Dorsiflexion_deg", "L_Ankle_Dorsiflexion_deg"]


# def _unit(v):
#     n = np.linalg.norm(v)
#     return v / n if n > 0 else v


# def body_axes(mk, fwd):
#     """Return (up, lat). up: from the ankles to the neck, made perpendicular to fwd.
#     lat: towards the subject's right (from the left hip to the right hip), perpendicular
#     to fwd and up. Either is None if the needed markers are unusable."""
#     try:
#         neck = fill_gaps(mk["Neck"])
#         ankles = fill_gaps(0.5 * (mk["RAnkle"] + mk["LAnkle"]))
#         up = np.nanmean(neck - ankles, axis=0)
#         if np.isnan(up).any():
#             return None, None
#         up = _unit(up - (up @ fwd) * fwd)
#     except KeyError:
#         return None, None
#     lat = np.nanmean(mk["RHip"] - mk["LHip"], axis=0)
#     if np.isnan(lat).any():
#         return up, None
#     lat = lat - (lat @ fwd) * fwd - (lat @ up) * up
#     return up, _unit(lat)


# def _sag(v, fwd, up):
#     """Components of vectors v (n,3) in the sagittal plane: (forward, up)."""
#     return v @ fwd, v @ up


# def joint_angles(mk, pelvis, fwd, up):
#     """Sagittal-plane joint angles in degrees, per frame.
#       Hip flexion        : + = thigh in front of the trunk
#       Knee flexion       : + = flexed (0 = straight leg)
#       Ankle dorsiflexion : + = toes up relative to the 90 deg neutral position
#       Trunk lean         : + = leaning forward
#     The vectors are projected on the plane spanned by the walking direction and up,
#     so angles are in the subject's sagittal plane whatever the camera positions."""
#     out = {}
#     neck = fill_gaps(mk["Neck"])
#     f, u = _sag(neck - pelvis, fwd, up)
#     trunk = np.degrees(np.arctan2(f, u))
#     out["Trunk_Lean_deg"] = trunk
#     for s in "RL":
#         hip, knee, ankle = (fill_gaps(mk[f"{s}{j}"]) for j in ("Hip", "Knee", "Ankle"))
#         heel, toe = fill_gaps(mk[f"{s}Heel"]), fill_gaps(mk[f"{s}BigToe"])
#         tf, tu = _sag(knee - hip, fwd, up)              # thigh (hip -> knee)
#         sf, su = _sag(ankle - knee, fwd, up)            # shank (knee -> ankle)
#         thigh_ang = np.arctan2(tf, -tu)                 # from straight down, + knee in front
#         shank_ang = np.arctan2(sf, -su)
#         out[f"{s}_Hip_Flexion_deg"] = np.degrees(thigh_ang) + trunk
#         out[f"{s}_Knee_Flexion_deg"] = np.degrees(thigh_ang - shank_ang)
#         # ankle: angle between the shank (ankle -> knee, pointing up) and the foot (heel -> toe)
#         ff, fu = _sag(toe - heel, fwd, up)
#         ks_f, ks_u = -sf, -su
#         phi = np.arctan2(ks_f * fu - ks_u * ff, ks_f * ff + ks_u * fu)   # signed, -90 deg = neutral
#         ankle_deg = (np.degrees(phi) + 90.0 + 180.0) % 360.0 - 180.0       # wrap to -180..180
#         # Foot markers are the noisiest: drop frames where the heel-toe vector collapses or
#         # stretches (marker glitch), judged against this foot's median length.
#         flen = np.hypot(ff, fu)
#         med = np.nanmedian(flen)
#         ankle_deg[(flen < 0.6 * med) | (flen > 1.5 * med)] = np.nan
#         # also drop isolated spikes (> 30 deg away from the local median)
#         loc = pd.Series(ankle_deg).rolling(7, center=True, min_periods=3).median().to_numpy()
#         ankle_deg[np.abs(ankle_deg - loc) > 30] = np.nan
#         out[f"{s}_Ankle_Dorsiflexion_deg"] = ankle_deg
#     return out


# def foot_rotation(mk, fwd, lat):
#     """Foot progression angle per frame, degrees: heel->toe vector projected on the walking
#     plane, angle from the walking direction. + = toes pointing outward (away from the midline)
#     for both feet. lat points to the subject's right."""
#     out = {}
#     for s, sign in (("R", 1.0), ("L", -1.0)):
#         v = fill_gaps(mk[f"{s}BigToe"]) - fill_gaps(mk[f"{s}Heel"])
#         f, l = v @ fwd, sign * (v @ lat)
#         ang = np.degrees(np.arctan2(l, f))
#         length = np.hypot(f, l)
#         with np.errstate(all="ignore"):
#             ang[length < 0.5 * np.nanmedian(length)] = np.nan     # foot pointing up / down: undefined
#         out[f"{s}_Foot_Rotation_deg"] = ang
#     return out


# # ==============================================================================
# # GAIT CYCLES: toe-off, stance / swing, support phases, per-stride table, mean curves
# # ==============================================================================
# CURVE_JOINTS = [("Hip", "Hip_Flexion_deg"), ("Knee", "Knee_Flexion_deg"),
#                 ("Ankle", "Ankle_Dorsiflexion_deg")]


# def _nanfn(fn, v):
#     v = np.asarray(v, float)
#     return float(fn(v)) if np.isfinite(v).any() else np.nan


# def analyse_cycles(out, mk, time, events, steps, pelvis, fwd, fs):
#     """Fills the cycle columns of `out` and returns (strides DataFrame, curves DataFrame).
#     Heel strikes = `events` (as before). Toe-off = most backward toe position relative to the
#     pelvis inside the stride (the treadmill version of the Zeni et al. 2008 rule).
#     steps: (start frame, end frame, length, time, width) per step; step j lands at events[j+1]."""
#     n = len(out)
#     toe_rel = {}
#     for s in "RL":
#         toe = fill_gaps(mk[f"{s}BigToe"])
#         if np.isnan(toe).any():
#             toe = fill_gaps(mk[f"{s}Ankle"])
#         toe_rel[s] = (toe - pelvis) @ fwd

#     # one toe-off per stride (events k -> k+2 are the same foot)
#     ne = len(events)
#     to_of = {}
#     for k in range(ne - 2):
#         (i0, s), (i1, _) = events[k], events[k + 2]
#         dur = i1 - i0
#         lo, hi = i0 + int(TOE_OFF_WINDOW[0] * dur), i0 + int(TOE_OFF_WINDOW[1] * dur)
#         seg = toe_rel[s][lo:hi + 1]
#         if len(seg) < 3 or not np.isfinite(seg).all():
#             continue
#         j = int(np.argmin(seg))
#         if 0 < j < len(seg) - 1:                    # a real trough, not the edge of the window
#             to_of[k] = lo + j
#     for k, i in to_of.items():
#         out.loc[i, "Toe_Off"] = events[k][1]

#     rows, count = [], {"R": 0, "L": 0}
#     for k in range(ne - 2):
#         (i0, s), (ic, _), (i1, _) = events[k], events[k + 1], events[k + 2]
#         dur = time[i1] - time[i0]
#         if not (CYCLE_MIN_S <= dur <= CYCLE_MAX_S):
#             continue
#         count[s] += 1
#         out.loc[i0:i1 - 1, f"{s}_Stride_Number"] = count[s]
#         out.loc[i0:i1 - 1, f"{s}_Gait_Cycle_pct"] = 100.0 * (np.arange(i0, i1) - i0) / (i1 - i0)
#         r = dict(Side=s, Stride_Number=count[s], Start_Frame=i0, Start_Time_s=time[i0],
#                  Toe_Off_Frame=to_of.get(k, np.nan), End_Frame=i1, Stride_Time_s=dur)
#         if k + 1 < len(steps):                      # the step that lands at the end of this stride
#             r.update(Stride_Length_m=steps[k][2] + steps[k + 1][2],
#                      Step_Length_m=steps[k + 1][2], Step_Time_s=steps[k + 1][3],
#                      Step_Width_m=steps[k + 1][4])
#             r["Walking_Speed_m_s"] = r["Stride_Length_m"] / dur
#             r["Walking_Speed_km_h"] = r["Walking_Speed_m_s"] * 3.6
#         r["Cadence_steps_min"] = 120.0 / dur
#         if k in to_of:
#             t0 = to_of[k]
#             r["Stance_pct"] = 100.0 * (time[t0] - time[i0]) / dur
#             r["Swing_pct"] = 100.0 - r["Stance_pct"]
#             out.loc[i0:t0 - 1, f"{s}_Stance"] = 1
#             out.loc[t0:i1 - 1, f"{s}_Stance"] = 0
#             r["Terminal_DS_pct"] = 100.0 * (time[t0] - time[ic]) / dur       # other foot down -> this toe-off
#             if k - 1 in to_of:                                               # other foot's previous toe-off
#                 r["Initial_DS_pct"] = 100.0 * (time[to_of[k - 1]] - time[i0]) / dur
#                 r["Total_DS_pct"] = r["Initial_DS_pct"] + r["Terminal_DS_pct"]
#                 r["Single_Support_pct"] = r["Stance_pct"] - r["Total_DS_pct"]
#             # foot rotation: median in mid-stance
#             a, b = i0 + int(MIDSTANCE[0] * (t0 - i0)), i0 + int(MIDSTANCE[1] * (t0 - i0))
#             r["Foot_Rotation_deg"] = _nanfn(np.nanmedian, out[f"{s}_Foot_Rotation_deg"].to_numpy()[a:b + 1])
#         # peak joint angles over the stride (the report's range-of-motion rows)
#         seg = lambda c: out[f"{s}_{c}"].to_numpy(float)[i0:i1 + 1]
#         r["Hip_Max_Flexion_deg"] = _nanfn(np.nanmax, seg("Hip_Flexion_deg"))
#         r["Hip_Max_Extension_deg"] = -_nanfn(np.nanmin, seg("Hip_Flexion_deg"))
#         r["Knee_Max_Flexion_deg"] = _nanfn(np.nanmax, seg("Knee_Flexion_deg"))
#         r["Knee_Min_Flexion_deg"] = _nanfn(np.nanmin, seg("Knee_Flexion_deg"))
#         r["Ankle_Max_Dorsiflexion_deg"] = _nanfn(np.nanmax, seg("Ankle_Dorsiflexion_deg"))
#         r["Ankle_Max_Plantarflexion_deg"] = -_nanfn(np.nanmin, seg("Ankle_Dorsiflexion_deg"))
#         rows.append(r)
#     strides = pd.DataFrame(rows)

#     # double support per frame
#     rs, ls = out["R_Stance"], out["L_Stance"]
#     both = rs.notna() & ls.notna()
#     out.loc[both, "Double_Support"] = ((rs[both] == 1) & (ls[both] == 1)).astype(int)

#     # joint angle curves, every valid stride resampled to 0..100 % of the cycle
#     grid = np.linspace(0, 100, 101)
#     curves = pd.DataFrame({"Cycle_pct": grid})
#     for s in "RL":
#         for jname, col in CURVE_JOINTS:
#             stack = []
#             for _, r in strides[strides.Side == s].iterrows():
#                 i0, i1 = int(r.Start_Frame), int(r.End_Frame)
#                 y = out[f"{s}_{col}"].to_numpy(float)[i0:i1 + 1]
#                 x = 100.0 * np.arange(len(y)) / (len(y) - 1)
#                 ok = np.isfinite(y)
#                 if ok.mean() >= 0.7 and ok.sum() >= 5:
#                     stack.append(np.interp(grid, x[ok], y[ok]))
#             if stack:
#                 st = np.array(stack)
#                 curves[f"{s}_{jname}_mean_deg"] = st.mean(axis=0)
#                 curves[f"{s}_{jname}_sd_deg"] = st.std(axis=0)
#                 curves[f"{s}_{jname}_n_strides"] = len(st)
#     return strides, curves


# # (report row, unit, column in the strides table)
# REPORT_ROWS = [
#     ("Cadence", "steps/min", "Cadence_steps_min"),
#     ("Step Time", "s", "Step_Time_s"),
#     ("Stride Time", "s", "Stride_Time_s"),
#     ("Stance Phase", "% of cycle", "Stance_pct"),
#     ("Swing Phase", "% of cycle", "Swing_pct"),
#     ("Initial Double Support", "% of cycle", "Initial_DS_pct"),
#     ("Terminal Double Support", "% of cycle", "Terminal_DS_pct"),
#     ("Single Support", "% of cycle", "Single_Support_pct"),
#     ("Step Length", "m", "Step_Length_m"),
#     ("Stride Length", "m", "Stride_Length_m"),
#     ("Step Width", "m", "Step_Width_m"),
#     ("Foot Rotation Angle (+ = outward)", "deg", "Foot_Rotation_deg"),
#     ("Walking Velocity", "km/h", "Walking_Speed_km_h"),
#     ("Hip Flexion (peak)", "deg", "Hip_Max_Flexion_deg"),
#     ("Hip Extension (peak)", "deg", "Hip_Max_Extension_deg"),
#     ("Knee Flexion (peak)", "deg", "Knee_Max_Flexion_deg"),
#     ("Knee Extension (min flexion; <0 = hyperextension)", "deg", "Knee_Min_Flexion_deg"),
#     ("Ankle Dorsiflexion (peak)", "deg", "Ankle_Max_Dorsiflexion_deg"),
#     ("Ankle Plantarflexion (peak)", "deg", "Ankle_Max_Plantarflexion_deg"),
# ]


# def report_summary(strides):
#     rows = []
#     for label, unit, col in REPORT_ROWS:
#         if col not in strides:
#             continue
#         d = {"Parameter": label, "Unit": unit}
#         for key, sub in (("Left", strides[strides.Side == "L"][col]),
#                          ("Right", strides[strides.Side == "R"][col]),
#                          ("Overall", strides[col])):
#             v = sub.dropna()
#             d[f"{key}_mean"] = v.mean() if len(v) else np.nan
#             d[f"{key}_sd"] = v.std() if len(v) > 1 else np.nan
#             d[f"{key}_n"] = len(v)
#         rows.append(d)
#     return pd.DataFrame(rows)


# # ==============================================================================
# # BUILD THE PER-FRAME CSV
# # ==============================================================================
# def build_csv(trc_file, C1, C2, out_csv, belt_speed_ms, height_m):
#     frames, time, mk = read_trc(trc_file)
#     n = len(frames)
#     fs = 1.0 / np.median(np.diff(time))
#     out = pd.DataFrame({"Frame": frames.astype(int), "Time_s": time})

#     # --- hip / knee distances from each camera (markers reordered into the
#     #     calibration frame, the same frame as the camera centres) ------------
#     for label, name in (("R_Hip", "RHip"), ("L_Hip", "LHip"), ("R_Knee", "RKnee"), ("L_Knee", "LKnee")):
#         P = mk[name]
#         out[f"{label}_Cam1_m"] = np.linalg.norm(P - C1, axis=1)
#         out[f"{label}_Cam2_m"] = np.linalg.norm(P - C2, axis=1)

#     for col in JOINT_COLUMNS + ["Trunk_Lean_deg",
#                                 "Step_Length_m", "Step_Time_s", "Step_Speed_m_s", "Cadence_steps_min",
#                                 "Step_Width_m", "Stride_Length_m", "Stride_Time_s", "Stride_Speed_m_s",
#                                 "R_Foot_Rotation_deg", "L_Foot_Rotation_deg",
#                                 "R_Gait_Cycle_pct", "L_Gait_Cycle_pct"]:
#         out[col] = np.nan
#     for col in ("R_Stride_Number", "L_Stride_Number", "R_Stance", "L_Stance", "Double_Support", "Step_Number"):
#         out[col] = pd.array([pd.NA] * n, dtype="Int64")
#     out["Heel_Strike"] = ""
#     out["Toe_Off"] = ""
#     out["Step_Side"] = ""
#     strides, curves = pd.DataFrame(), pd.DataFrame()

#     # --- gait events -------------------------------------------------------
#     pelvis = fill_gaps(0.5 * (mk["RHip"] + mk["LHip"]))
#     ank = {"R": fill_gaps(mk["RAnkle"]), "L": fill_gaps(mk["LAnkle"])}

#     events = []
#     if np.isnan(pelvis).any() or any(np.isnan(a).any() for a in ank.values()):
#         print("WARNING: hip or ankle marker has no usable data; skipping gait parameters.")
#     else:
#         rel = np.vstack([(a - pelvis) - (a - pelvis).mean(axis=0) for a in ank.values()])
#         fwd = np.linalg.svd(rel, full_matrices=False)[2][0]

#         # Orient the forward axis with toe-minus-heel (skip the check if toes/heels are unusable)
#         toes_heels = []
#         for s in "RL":
#             toe = fill_gaps(mk[f"{s}BigToe"])
#             heel = fill_gaps(mk[f"{s}Heel"])
#             if not (np.isnan(toe).any() or np.isnan(heel).any()):
#                 toes_heels.append(toe - heel)
#         if toes_heels:
#             toe_minus_heel = np.mean(toes_heels, axis=(0, 1))
#             if fwd @ toe_minus_heel < 0:
#                 fwd = -fwd
#         else:
#             print("WARNING: toe/heel markers unusable; forward-axis sign not verified.")

#         for s in "RL":
#             r = (ank[s] - pelvis) @ fwd
#             idx, _ = find_peaks(r, distance=max(1, int(0.4 * fs)), prominence=0.2 * np.ptp(r))
#             frozen = frozen_mask(ank[s])
#             for i in idx:
#                 i = int(i)
#                 if i < EDGE_TRIM_FRAMES or i > n - 1 - EDGE_TRIM_FRAMES:
#                     continue                       # too close to the clip edges
#                 if frozen[i]:
#                     continue                       # held / filled marker value
#                 events.append((i, s))
#         events.sort()

#         # keep strictly alternating R/L events
#         alt = []
#         for e in events:
#             if not alt or alt[-1][1] != e[1]:
#                 alt.append(e)
#         events = alt

#         for i, s in events:
#             out.loc[i, "Heel_Strike"] = s

#         # --- anatomical axes: forward (fwd), up, lateral (lat, towards the subject's right)
#         up, lat = body_axes(mk, fwd)

#         # --- joint angles (sagittal plane), every frame --------------------------------
#         if up is not None:
#             for k, v in joint_angles(mk, pelvis, fwd, up).items():
#                 out[k] = v
#             if lat is not None:
#                 for k, v in foot_rotation(mk, fwd, lat).items():
#                     out[k] = v

#         # --- step / stride parameters ----------------------------------------------
#         heel = {s_: fill_gaps(mk[f"{s_}Heel"]) for s_ in "RL"}
#         use_heel = not any(np.isnan(h).any() for h in heel.values())
#         foot = heel if use_heel else ank          # heel markers for step width if usable
#         step_len_list = []
#         for (i0, _), (i1, s1) in zip(events[:-1], events[1:]):
#             s0 = "L" if s1 == "R" else "R"
#             step_time = time[i1] - time[i0]
#             step_len = float((ank[s1][i1] - ank[s0][i1]) @ fwd)
#             step_wid = float(abs((foot[s1][i1] - foot[s0][i1]) @ lat)) if lat is not None else np.nan
#             out.loc[i0:i1 - 1, "Step_Time_s"] = step_time
#             out.loc[i0:i1 - 1, "Step_Length_m"] = step_len
#             out.loc[i0:i1 - 1, "Step_Speed_m_s"] = step_len / step_time
#             out.loc[i0:i1 - 1, "Cadence_steps_min"] = 60.0 / step_time
#             out.loc[i0:i1 - 1, "Step_Width_m"] = step_wid
#             out.loc[i0:i1 - 1, "Step_Side"] = s1          # foot that lands at the end of this step
#             out.loc[i0:i1 - 1, "Step_Number"] = len(step_len_list) + 1
#             step_len_list.append((i0, i1, step_len, step_time, step_wid))

#         # stride = two consecutive steps (same foot heel strike to the next one)
#         for (a0, a1, la, ta, _), (b0, b1, lb, tb, _) in zip(step_len_list[:-1], step_len_list[1:]):
#             stride_len, stride_time = la + lb, ta + tb
#             out.loc[a0:b1 - 1, "Stride_Length_m"] = stride_len
#             out.loc[a0:b1 - 1, "Stride_Time_s"] = stride_time
#             out.loc[a0:b1 - 1, "Stride_Speed_m_s"] = stride_len / stride_time

#         # --- toe-offs, stance / swing, support phases, per-stride table, joint-angle curves
#         if up is not None:
#             strides, curves = analyse_cycles(out, mk, time, events, step_len_list, pelvis, fwd, fs)

#     out.round(4).to_csv(out_csv, index=False)
#     if len(strides):
#         strides.round(4).to_csv(CYCLES_CSV, index=False)
#         curves.round(3).to_csv(CURVES_CSV, index=False)
#         summ = report_summary(strides)
#         summ.round(4).to_csv(SUMMARY_CSV, index=False)

#     print("\n================================================")
#     print("RESULT")
#     print("================================================")
#     print(f"Per-frame CSV: {Path(out_csv).resolve()}  ({len(out)} frames)")

#     # Sanity check on the distances (should be a plausible camera-to-subject range)
#     for cam in ("Cam1", "Cam2"):
#         d = out[f"R_Hip_{cam}_m"]
#         print(f"R_Hip distance to {cam}: mean {d.mean():.2f} m  (min {d.min():.2f}, max {d.max():.2f})")

#     print(f"Heel strikes used: {len(events)}  ->  {max(len(events) - 1, 0)} steps")
#     for col in JOINT_COLUMNS:
#         v = out[col].dropna()
#         if len(v):
#             print(f"{col:26s} mean {v.mean():6.1f}  min {v.min():6.1f}  max {v.max():6.1f}  (range {np.ptp(v):.1f})")
#     if out["Step_Width_m"].notna().any():
#         w = out.dropna(subset=["Step_Width_m"]).drop_duplicates("Step_Time_s")["Step_Width_m"]
#         print(f"Mean step width:  {w.mean():.3f} m")
#     if out["Stride_Length_m"].notna().any():
#         st_ = out.dropna(subset=["Stride_Length_m"]).drop_duplicates("Stride_Time_s")
#         print(f"Mean stride length: {st_['Stride_Length_m'].mean():.3f} m   stride time {st_['Stride_Time_s'].mean():.3f} s")
#     steps = out.dropna(subset=["Step_Speed_m_s"]).drop_duplicates("Step_Time_s")
#     if len(steps):
#         print(f"Mean cadence:     {steps['Cadence_steps_min'].mean():.1f} steps/min")
#         print(f"Mean step length: {steps['Step_Length_m'].mean():.3f} m")
#         print(f"Mean step speed:  {steps['Step_Speed_m_s'].mean():.3f} m/s   "
#               f"(treadmill belt: {belt_speed_ms:.3f} m/s)")
#     if len(strides):
#         print(f"\nReport tables: {Path(CYCLES_CSV).resolve()}\n               {Path(CURVES_CSV).resolve()}\n"
#               f"               {Path(SUMMARY_CSV).resolve()}")
#         print(f"Valid strides: R {int((strides.Side == 'R').sum())}, L {int((strides.Side == 'L').sum())}")
#         print(f"{'parameter':<52s}{'Left':>9s}{'Right':>9s}{'Overall':>9s}")
#         for _, r in summ.iterrows():
#             print(f"{r.Parameter + ' [' + r.Unit + ']':<52s}{r.Left_mean:9.2f}{r.Right_mean:9.2f}{r.Overall_mean:9.2f}")
#     return out


# # ==============================================================================
# # ANNOTATED VIDEOS (stickman + labelled hips / knees / ankles of one person)
# # ==============================================================================
# # Keypoint index in the pose json (COCO / Halpe-26 body order, the Pose2Sim default).
# # Joints that get a marker AND a text label.
# ANNOTATE_JOINTS = {"L_Hip": 11, "R_Hip": 12, "L_Knee": 13, "R_Knee": 14, "L_Ankle": 15, "R_Ankle": 16}
# # Other points below the neck: small marker only, no text. (Heel / big toe exist only in the
# # Halpe-26 model, the Pose2Sim default; they are skipped automatically otherwise.)
# # The head (nose, eyes, ears, head top = indices 0-4 and 17) and the neck are never drawn.
# ANNOTATE_MARKER_ONLY = {"L_Shoulder": 5, "R_Shoulder": 6, "L_Elbow": 7, "R_Elbow": 8,
#                         "L_Wrist": 9, "R_Wrist": 10,
#                         "L_BigToe": 20, "R_BigToe": 21, "L_Heel": 24, "R_Heel": 25}
# _ALL_POINTS = {**ANNOTATE_JOINTS, **ANNOTATE_MARKER_ONLY}
# # Stickman: bones between the points above (nothing above the shoulders).
# _SKELETON = [("L_Shoulder", "R_Shoulder"), ("L_Hip", "R_Hip"),
#              ("L_Shoulder", "L_Hip"), ("R_Shoulder", "R_Hip"),
#              ("L_Shoulder", "L_Elbow"), ("L_Elbow", "L_Wrist"),
#              ("R_Shoulder", "R_Elbow"), ("R_Elbow", "R_Wrist"),
#              ("L_Hip", "L_Knee"), ("L_Knee", "L_Ankle"),
#              ("R_Hip", "R_Knee"), ("R_Knee", "R_Ankle"),
#              ("L_Ankle", "L_Heel"), ("L_Ankle", "L_BigToe"), ("L_Heel", "L_BigToe"),
#              ("R_Ankle", "R_Heel"), ("R_Ankle", "R_BigToe"), ("R_Heel", "R_BigToe")]
# _COLOR_R = (60, 60, 255)       # BGR: red-ish for the subject's right side
# _COLOR_L = (255, 160, 0)       # BGR: blue-ish for the left side
# _COLOR_C = (0, 200, 0)         # BGR: green for shoulder line / hip line


# def _load_person_keypoints(cam_name, person_index):
#     """{video frame number: (n_keypoints, 3) array of x, y, confidence} for ONE person."""
#     import re
#     cam_dir = next((p for p in sorted(Path("pose").iterdir())
#                     if p.is_dir() and cam_name in p.name and "json" in p.name), None)
#     if cam_dir is None:
#         raise FileNotFoundError(f"No pose json folder for {cam_name} in 'pose'")
#     out = {}
#     for jf in cam_dir.glob("*.json"):
#         nums = re.findall(r"(\d+)", jf.stem)
#         if not nums:
#             continue
#         with open(jf) as f:
#             people = json.load(f).get("people", [])
#         if person_index < len(people):                       # only this person, nobody else
#             out[int(nums[-1])] = np.array(people[person_index]["pose_keypoints_2d"],
#                                           dtype=float).reshape(-1, 3)
#     return out


# def _smooth_tracks(kp, n_frames, fps):
#     """{point name: (n_frames, 2) array of x, y} for display. The pose model detects every frame
#     on its own, so raw keypoints jitter by a few pixels. Per point: drop low-confidence frames,
#     fill short gaps, remove single-frame spikes (median of 5), then a zero-phase Butterworth
#     low-pass. Frames that stay unusable are NaN (not drawn). Display only: the CSV is unaffected."""
#     from scipy.ndimage import median_filter
#     from scipy.signal import butter, filtfilt
#     use_lp = 0 < ANNOTATE_SMOOTH_CUTOFF_HZ < fps / 2.0
#     if use_lp:
#         b, a = butter(4, ANNOTATE_SMOOTH_CUTOFF_HZ / (fps / 2.0))
#         padlen = 3 * max(len(a), len(b))
#     t = np.arange(n_frames)
#     tracks = {}
#     for name, k in _ALL_POINTS.items():
#         xy = np.full((n_frames, 2), np.nan)
#         for i in range(n_frames):
#             pts = kp.get(i)
#             if pts is None or k >= len(pts):
#                 continue
#             x, y, c = pts[k]
#             if c >= ANNOTATE_MIN_CONF and not (x == 0 and y == 0):
#                 xy[i] = (x, y)
#         idx = np.flatnonzero(np.isfinite(xy[:, 0]))
#         for g0, g1 in zip(idx[:-1], idx[1:]):                 # fill short gaps between valid frames
#             if 0 < g1 - g0 - 1 <= ANNOTATE_MAX_GAP_FRAMES:
#                 for d in range(2):
#                     xy[g0 + 1:g1, d] = np.interp(t[g0 + 1:g1], [g0, g1], [xy[g0, d], xy[g1, d]])
#         ok = np.isfinite(xy[:, 0])
#         bounds = np.flatnonzero(np.diff(np.r_[0, ok.astype(int), 0]))
#         for r0, r1 in zip(bounds[::2], bounds[1::2]):         # each uninterrupted run of valid frames
#             if r1 - r0 < 5:
#                 continue
#             for d in range(2):
#                 seg = median_filter(xy[r0:r1, d], size=5, mode="nearest")
#                 if use_lp and len(seg) > padlen:
#                     seg = filtfilt(b, a, seg)
#                 xy[r0:r1, d] = seg
#         tracks[name] = xy
#     return tracks


# def _put_label(img, text, org, color, font_scale, thick, align_right=False):
#     (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, font_scale, thick)
#     x, y = org
#     if align_right:
#         x -= tw
#     cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, font_scale, (0, 0, 0), thick + 2, cv2.LINE_AA)
#     cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, font_scale, color, thick, cv2.LINE_AA)


# def _sp(p):
#     """Sub-pixel point for OpenCV drawing with shift=4 (avoids rounding jitter)."""
#     return int(round(float(p[0]) * 16)), int(round(float(p[1]) * 16))


# def annotate_video(cam_name, person_index, video_path, out_path):
#     kp = _load_person_keypoints(cam_name, person_index)
#     cap = cv2.VideoCapture(str(video_path))
#     if not cap.isOpened():
#         raise FileNotFoundError(f"Cannot open {video_path}")
#     w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
#     fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
#     n_total = max(int(cap.get(cv2.CAP_PROP_FRAME_COUNT)), (max(kp) + 1) if kp else 0)
#     tracks = _smooth_tracks(kp, n_total, fps)
#     Path(out_path).parent.mkdir(parents=True, exist_ok=True)
#     writer = cv2.VideoWriter(str(out_path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))

#     sc = max(h / 1080.0, 0.5)
#     font, thick, rad = 0.8 * sc, max(2, int(round(2 * sc))), max(3, int(round(6 * sc)))
#     line_w = max(2, int(round(3 * sc)))
#     gap = rad + int(round(8 * sc))                           # text distance from the marker
#     draw_list = [(n, k, True) for n, k in ANNOTATE_JOINTS.items()] + \
#                 [(n, k, False) for n, k in ANNOTATE_MARKER_ONLY.items()]
#     n_frames = n_drawn = 0
#     while True:
#         ok, frame = cap.read()
#         if not ok:
#             break
#         i = n_frames
#         pt = {nm: tr[i] for nm, tr in tracks.items()} if i < n_total else {}
#         valid = {nm: np.isfinite(p).all() for nm, p in pt.items()}
#         drawn_any = False
#         if ANNOTATE_SKELETON:                                # bones first, markers on top
#             for a_, b_ in _SKELETON:
#                 if valid.get(a_) and valid.get(b_):
#                     col = _COLOR_R if a_.startswith("R_") and b_.startswith("R_") else \
#                           _COLOR_L if a_.startswith("L_") and b_.startswith("L_") else _COLOR_C
#                     cv2.line(frame, _sp(pt[a_]), _sp(pt[b_]), col, line_w, cv2.LINE_AA, 4)
#                     drawn_any = True
#         for label, k, labeled in draw_list:
#             if not valid.get(label):
#                 continue
#             x, y = pt[label]
#             color = _COLOR_R if label.startswith("R_") else _COLOR_L
#             if not labeled:                                  # marker only
#                 cv2.circle(frame, _sp((x, y)), max(2, rad * 2 // 3) * 16, color, -1, cv2.LINE_AA, 4)
#                 drawn_any = True
#                 continue
#             cv2.circle(frame, _sp((x, y)), rad * 16, color, -1, cv2.LINE_AA, 4)
#             cv2.circle(frame, _sp((x, y)), (rad + 2) * 16, (255, 255, 255), 1, cv2.LINE_AA, 4)
#             # put the text on the side away from the same joint on the other leg, so the
#             # left/right labels do not overlap (front view); stack vertically if they coincide
#             other = label.replace("R_", "L_") if label.startswith("R_") else label.replace("L_", "R_")
#             ox = pt[other][0] if valid.get(other) else None
#             dy = 0
#             if ox is None or abs(x - ox) < 25 * sc:
#                 left_side = False
#                 dy = gap if label.startswith("R_") else -gap
#             else:
#                 left_side = x < ox
#             _put_label(frame, label, (int(round(x)) + (-gap if left_side else gap),
#                                       int(round(y)) + dy + gap // 2),
#                        color, font, thick, align_right=left_side)
#             drawn_any = True
#         n_drawn += drawn_any
#         writer.write(frame)
#         n_frames += 1
#     cap.release()
#     writer.release()
#     print(f"  {cam_name}: annotated person {person_index} in {n_drawn}/{n_frames} frames -> {out_path}")
#     return out_path


# def annotate_all():
#     print("\n=== ANNOTATED VIDEOS (stickman + labelled hips / knees / ankles, one person) ===")
#     for cam in CAMERA_NAMES:
#         # The pose jsons of both cameras were already reduced to the subject by
#         # keep_only_person(), so the subject is index 0 in every camera.
#         annotate_video(cam, 0, f"videos/{cam}.mp4", Path(ANNOTATED_DIR) / f"{cam}_annotated.mp4")


# # ==============================================================================
# # MAIN
# # ==============================================================================
# def main():
#     from Pose2Sim import Pose2Sim

#     os.makedirs("videos", exist_ok=True)
#     os.makedirs("pose-3d", exist_ok=True)
#     shutil.copy2(VID_CAM1_PATH, "videos/Cam1.mp4")
#     shutil.copy2(VID_CAM2_PATH, "videos/Cam2.mp4")

#     print("\n=== CALIBRATION (JSON intrinsics + ChArUco solvePnP) ===")
#     C1, C2 = calibrate_native()

#     for stale in ("pose-sync", "pose-associated"):
#         if Path(stale).exists():
#             shutil.rmtree(stale)

#     print("\n=== POSE2SIM PIPELINE ===")
#     Pose2Sim.poseEstimation(".")

#     # Keep ONLY the subject (person 0) in BOTH cameras, so sync, triangulation, filtering,
#     # the CSVs and the annotated videos all see a single person.
#     print("\n=== KEEPING ONLY THE SUBJECT IN EVERY CAMERA ===")
#     for cam in CAMERA_NAMES:
#         keep_only_person(cam, _subject_index(cam))

#     Pose2Sim.synchronization(CALIB_SYNC_CONFIG)
#     if not Path("pose-sync").exists():
#         raise RuntimeError("Synchronization did not create 'pose-sync'. Check the Pose2Sim log.")
#     if not APPLY_SYNC_TO_TRIANGULATION:
#         # Keep the sync result (plots sync_*.png, shifted jsons) for reference only, and move it
#         # out of the way so triangulation reads the original, unshifted keypoints in 'pose'.
#         ref_dir = Path(SYNC_REFERENCE_DIR)
#         if ref_dir.exists():
#             shutil.rmtree(ref_dir)
#         shutil.move("pose-sync", str(ref_dir))
#         print(f"\nSync result kept for reference only (NOT applied): {ref_dir.resolve()}")
#         print("  -> check the sync_*.png plots there; triangulation uses the unshifted 'pose' folder.")
#     Pose2Sim.triangulation(".")
#     Pose2Sim.filtering(".")

#     trc_files = sorted(Path("pose-3d").glob("*_filt_butterworth.trc"),
#                        key=lambda p: p.stat().st_mtime, reverse=True) \
#         or sorted(Path("pose-3d").glob("*.trc"), key=lambda p: p.stat().st_mtime, reverse=True)
#     if not trc_files:
#         raise FileNotFoundError("No Pose2Sim TRC output found in pose-3d.")

#     build_csv(trc_files[0], C1, C2, OUTPUT_CSV,
#               belt_speed_ms=TREADMILL_SPEED_KMH / 3.6, height_m=SUBJECT_HEIGHT_M)

#     if ANNOTATE_VIDEOS:
#         annotate_all()


# if __name__ == "__main__":
#     main()



###########################################################################################################################

# Need to check the processing time


# import os

# # Must be set BEFORE importing NumPy / OpenCV / Pose2Sim
# os.environ["KMP_DUPLICATE_LIB_OK"] = "TRUE"
# os.chdir(os.path.dirname(os.path.abspath(__file__)))

# import contextlib
# import hashlib
# import json
# import shutil
# import time
# from pathlib import Path

# import cv2
# import numpy as np
# import pandas as pd
# from scipy.signal import find_peaks

# from multiset_extrinsics import calibrate_multiset

# SUBJECT_HEIGHT_M = 1.73
# TREADMILL_SPEED_KMH = 3.0

# # NEW: console output control.
# #   False -> only warnings, errors, stage headers and the final report are printed.
# #   True  -> also prints the diagnostics (calibration details, event-shift statistics, rejected
# #            strides, keypoint-vs-OpenSim comparison table, Config.toml check, ...).
# VERBOSE = False
# # NEW: OpenSim's own logger is what printed the "[info] Frame ... total squared error ..." lines
# # during inverse kinematics. Levels: "Off", "Critical", "Error", "Warn", "Info", "Debug", "Trace".
# OPENSIM_LOG_LEVEL = "Warn"

# # NEW: time-saving switches (none of them changes the results).
# #   REUSE_EXISTING_3D = True   -> analysis-only run. Skips calibration, pose estimation, triangulation
# #       and filtering and starts from the 3D data (TRC in 'pose-3d') and 'Calibration/Calib.toml' of
# #       the last FULL run. Use it when you only changed gait / report settings. Needs a full run first.
# #       (OpenSim and the annotated videos still run if RUN_OPENSIM / ANNOTATE_VIDEOS are on.)
# #   REUSE_CALIBRATION_IF_UNCHANGED = True -> a full run reuses Calibration/Calib.toml when the
# #       intrinsics JSONs, the ChArUco photos, the board size and multiset_extrinsics.py are exactly
# #       the same as when it was built (checked with a hash stored in CALIB_CACHE_FILE). If you change
# #       the board detection settings in THIS file, bump CALIB_CACHE_VERSION or delete CALIB_CACHE_FILE.
# REUSE_EXISTING_3D = False
# REUSE_CALIBRATION_IF_UNCHANGED = True
# CALIB_CACHE_FILE = "calib_cache.json"
# CALIB_CACHE_VERSION = 1


# def _log(*args, **kwargs):
#     """print() that only shows up when VERBOSE is True."""
#     if VERBOSE:
#         print(*args, **kwargs)


# # NEW: stage timer. Every major stage of main() is timed and a summary is printed at the end
# # (also if the run stops with an error), so you can see which stage is worth optimising.
# _TIMINGS = []


# @contextlib.contextmanager
# def _stage(label):
#     t0 = time.perf_counter()
#     try:
#         yield
#     finally:
#         _TIMINGS.append((label, time.perf_counter() - t0))


# def print_timings():
#     if not _TIMINGS:
#         return
#     total = sum(t for _, t in _TIMINGS)
#     print("\n=== TIME PER STAGE ===")
#     for label, t in _TIMINGS:
#         print(f"  {label:<38s}{t:8.1f} s  {100 * t / max(total, 1e-9):5.1f} %")
#     print(f"  {'total of the stages above':<38s}{total:8.1f} s")


# CALIB_CAM1_JSON = "abhi_fullhd_charuco_better.json"
# CALIB_CAM2_JSON = "lek_fullhd_charuco_better.json"

# # ------------------------------------------------------------------------------
# # MULTIPLE CHARUCO IMAGE SETS FOR EXTRINSICS
# # ------------------------------------------------------------------------------
# IMG_CAM1_PATHS = [
#     r"c:\Users\Genrobotics\Downloads\snap_1_front.jpg",
#     r"c:\Users\Genrobotics\Downloads\snap_2_front.jpg",
#     r"c:\Users\Genrobotics\Downloads\snap_3_front.jpg"
# ]
# IMG_CAM2_PATHS = [
#     r"c:\Users\Genrobotics\Downloads\snap_1_side.jpg",
#     r"c:\Users\Genrobotics\Downloads\snap_2_side.jpg",
#     r"c:\Users\Genrobotics\Downloads\snap_3_side.jpg"
# ]

# assert len(IMG_CAM1_PATHS) == len(IMG_CAM2_PATHS), \
#     "need one Cam1 and one Cam2 image per board position"
# EXTRINSIC_SETS = [{"Cam1": a, "Cam2": b} for a, b in zip(IMG_CAM1_PATHS, IMG_CAM2_PATHS)]

# VID_CAM1_PATH = r"c:\Users\Genrobotics\Downloads\abhay_front_20s.mp4"
# VID_CAM2_PATH = r"c:\Users\Genrobotics\Downloads\abhay_side_20s.mp4"

# # NEW: MASK EVERYTHING OUTSIDE THE SUBJECT. The pose model runs once per detected person, so other
# # people in view make pose estimation several times slower (and the wrong person can be picked).
# # Each video is copied to 'videos/' with everything outside its box filled with solid grey. The
# # frame is NOT cropped, so pixel coordinates and the calibration stay valid.
# #   "auto"          : find the subject automatically (default). The person detector Pose2Sim uses
# #                     runs on AUTO_MASK_SAMPLES frames spread over the clip; the subject is the
# #                     person found at the same place in (almost) all of them, preferring large and
# #                     central people (on a treadmill: present all the time, stays in place, closest
# #                     to the camera). The box covers all those detections plus AUTO_MASK_MARGIN.
# #   (x0, y0, x1, y1): keep this box (video pixels), e.g. if "auto" picks the wrong person.
# #   "select"        : drag the box by hand on the first frame (ENTER = ok, C = no mask).
# #   None            : no mask.
# # ALWAYS check 'mask_preview_Cam1.jpg' / 'mask_preview_Cam2.jpg': green = the kept area, the blue
# # boxes = the subject as detected in the sampled frames.
# # The box and the masked copy are reused on the next run if the source video is unchanged.
# MASK_BOX = {"Cam1": "auto", "Cam2": "auto"}
# AUTO_MASK_SAMPLES = 20                # frames sampled for the automatic box
# AUTO_MASK_MARGIN = (0.25, 0.10)       # extra width / height added on EACH side, as a fraction of
#                                       # the subject's box (arm swing, step length, detector error)
# AUTO_MASK_FALLBACK = "select"         # if "auto" finds nobody: "select" (window) or None (no mask)
# MASK_FILL = (128, 128, 128)           # BGR colour outside the box
# VIDEO_CACHE_FILE = "video_cache.json"

# # !! MEASURE THESE ON THE PRINTED BOARD WITH A RULER. The metric scale of the whole 3D
# # !! reconstruction (step length, speed, ...) comes from these two numbers: a 3 % error here is a
# # !! 3 % error in every length and in walking speed. See also scale_check() below.
# SQUARES_X = 8   # columns
# SQUARES_Y = 6   # rows
# SQUARE_LENGTH_M = 0.0435  # 4.35 cm
# MARKER_LENGTH_M = 0.0290  # 2.9 cm

# # Only this person (index in each camera's Pose2Sim pose output) is kept, triangulated and
# # analysed. Both cameras are reduced to this person right after pose estimation by
# # keep_only_person(); afterwards the subject is index 0 in every camera's json files.
# # Index 0 is whoever Pose2Sim lists first in each json; if the two cameras list the subject
# # at different positions, use a per-camera dict here, e.g. {"Cam1": 0, "Cam2": 1}.
# SUBJECT_PERSON_INDEX = 0
# CAMERA_NAMES = ("Cam1", "Cam2")


# def _subject_index(cam_name):
#     if isinstance(SUBJECT_PERSON_INDEX, dict):
#         return SUBJECT_PERSON_INDEX[cam_name]
#     return SUBJECT_PERSON_INDEX


# # Heel strike detection
# #   "heel_velocity": the heel strike is the frame of PEAK DOWNWARD VERTICAL VELOCITY of the heel marker,
# #                    searched in a small window around the old estimate. On your data this lands about
# #                    2-3 frames after the ankle's forward peak and is consistent from stride to stride.
# #   "ankle_peak"   : the previous method (frame where the ankle is furthest forward of the pelvis).
# HEEL_STRIKE_METHOD = "heel_velocity"
# HEEL_STRIKE_SEARCH = (-8, 15)            # frames around the ankle-peak estimate that are searched
# HEEL_STRIKE_MIN_DOWN_SPEED = 0.05        # m/s; if the heel never descends this fast, keep the ankle-peak frame

# # The peak downward velocity happens just BEFORE the heel touches down, which made heel strikes
# # slightly early (stance and double support too long). With this on, the heel strike is moved to the
# # first frame after that peak where the heel has (almost) stopped descending = contact.
# HEEL_CONTACT_REFINE = True
# HEEL_CONTACT_SPEED = 0.05                # m/s; "stopped descending" threshold
# HEEL_CONTACT_MAX_FRAMES = 6              # look at most this many frames after the velocity peak

# # Toe-off detection
# #   "toe_lift": start from the toe's most backward position (Zeni rule), then move back to the first
# #               frame (within TOE_LIFT_BACK_FRAMES) where the toe starts rising faster than
# #               TOE_LIFT_SPEED. The rearmost toe position comes after the real toe-off, so the
# #               plain rule made stance too long.
# #   "toe_back": the previous behaviour (most backward toe position only).
# TOE_OFF_METHOD = "toe_lift"
# TOE_LIFT_SPEED = 0.15                    # m/s upward toe velocity that counts as "lifting"
# TOE_LIFT_BACK_FRAMES = 8                 # at most this many frames before the rearmost position

# # OpenSim kinematics (Pose2Sim.kinematics): rigid segments, so the heel-to-toe length is constant.
# #   Needs OpenSim installed in the same Python environment (see the notes next to the code).
# #   Pose2Sim expects X forward, Y up; your calibration frame is not floor-aligned (the board was
# #   upright), so the TRC is rotated into that frame before the call and restored afterwards.
# RUN_OPENSIM = False
# KINEMATICS_DIR = "kinematics"                       # folder Pose2Sim writes the .osim / .mot files to
# LEVELED_BACKUP_DIR = "pose-3d_before_leveling"      # originals of the TRC files, restored after the call
# OS_CURVES_CSV = "pose-3d/gait_cycle_curves_opensim.csv"
# OS_SUMMARY_CSV = "pose-3d/gait_report_summary_opensim.csv"
# # The report you should use: spatio-temporal rows from the keypoints, hip / knee / ankle
# # rows from OpenSim (the keypoint knee/ankle angles show artefacts: false left/right asymmetry,
# # knee hyperextension). A 'Source' column says where each row comes from.
# FINAL_SUMMARY_CSV = "pose-3d/gait_report_summary_final.csv"
# FINAL_CURVES_CSV = "pose-3d/gait_cycle_curves_final.csv"      # joint-angle curves from OpenSim

# # Gait-event filtering
# # 60 frames (1 s at 60 Hz) instead of 10: the first heel strike of your clip (frame 45)
# # was a false / start-up event and produced a 0.80 m "stride".
# EDGE_TRIM_FRAMES = 60        # ignore heel strikes this close to the clip start/end
# FROZEN_WINDOW = 2            # frames on each side used to detect a frozen marker
# FROZEN_TOL_M = 1e-4          # marker moving less than this over the window = frozen

# # Stride outlier rejection. A stride is dropped when its duration or length differs from the
# # median of all strides by more than these tolerances (start-up transients, missed / false events).
# STRIDE_TIME_TOL_S = 0.10
# STRIDE_LEN_TOL_M = 0.15

# # Pose2Sim configuration for Native Calibration and Synchronization
# CALIB_SYNC_CONFIG = {
#     "project": {"project_dir": "."},
#     "synchronization": {
#         "synchronization_gui": False,
#         "display_sync_plots": False,
#         "save_sync_plots": True,
#         "keypoints_to_consider": ["RWrist", "LWrist", "RAnkle", "LAnkle"],
#         "approx_time_maxspeed": "auto",
#         "time_range_around_maxspeed": 2.0,
#         "likelihood_threshold_synchronization": 0.4,
#         "filter_cutoff": 6,
#         "filter_order": 4,
#     },
# }

# # Synchronization: Pose2Sim estimates the camera offset from the 2D keypoints (it never touches
# # the video files) and writes time-shifted copies of the keypoint JSONs to 'pose-sync'.
# # Triangulation prefers 'pose-sync' over 'pose'. For steady treadmill walking the correlation
# # has near-equal peaks one step/stride apart, so the offset it picks can be wrong.
# #   False -> synchronization is NOT run at all (its result was never used in this mode), and
# #            triangulation reads the UNshifted keypoints ('pose'). Use this when the videos are
# #            already started together. No sync plots / offset are produced.
# #   True  -> run it and triangulate the shifted keypoints from 'pose-sync'.
# APPLY_SYNC_TO_TRIANGULATION = False

# # Annotated videos of ONE person: a stickman plus labelled hips / knees / ankles (R_Knee, L_Knee, ...)
# # and small markers on the other points below the neck. Nothing is drawn on the head or neck.
# # Drawn from that person's 2D keypoints in the original 'pose' json files (independent of the
# # synchronization above). Both cameras' json files were already reduced to the subject by
# # keep_only_person(), so in both cameras the subject is always index 0 and nobody else is drawn.
# ANNOTATE_VIDEOS = False   # NEW: off by default (re-reads and re-encodes both videos); set True when needed
# ANNOTATED_DIR = "annotated_videos"       # not 'videos/': Pose2Sim would treat extra files there as cameras
# ANNOTATE_MIN_CONF = 0.3                   # skip keypoints the pose model is unsure about
# ANNOTATE_SKELETON = True                   # draw the stickman (bones) below the neck
# ANNOTATE_SMOOTH_CUTOFF_HZ = 6.0           # low-pass for the drawn points (0 = off); same as the 3D filter
# ANNOTATE_MAX_GAP_FRAMES = 6               # interpolate gaps up to this long; longer gaps are not drawn

# OUTPUT_CSV = "pose-3d/gait_per_frame.csv"

# # Extra tables written next to OUTPUT_CSV, everything the patient report needs:
# #   gait_cycles.csv        one row per stride (per foot): times, lengths, stance/swing, support
# #                          phases, foot rotation, peak joint angles
# #   gait_cycle_curves.csv  hip / knee / ankle angle over 0-100 % of the gait cycle (mean, SD per foot)
# #   gait_report_summary.csv  the report parameters, left / right / overall mean +- SD
# CYCLES_CSV = "pose-3d/gait_cycles.csv"
# CURVES_CSV = "pose-3d/gait_cycle_curves.csv"
# SUMMARY_CSV = "pose-3d/gait_report_summary.csv"
# CYCLE_MIN_S, CYCLE_MAX_S = 0.6, 2.5      # a stride outside this duration is not used
# TOE_OFF_WINDOW = (0.40, 0.90)            # toe-off is searched in this part of the stride
# MIDSTANCE = (0.25, 0.75)                 # part of stance used for the foot rotation angle


# # ==============================================================================
# # CALIBRATION WITHOUT POSE2SIM'S calibration() STEP
# #   intrinsics  : read from your two JSON files
# #   extrinsics  : cv2.solvePnP on the ChArUco board photo of each camera
# #   output      : Calibration/Calib.toml  (Pose2Sim format, read by triangulation)
# # The two photos must show the board in the SAME place (not moved between shots),
# # otherwise the two cameras end up in different world frames.
# # ==============================================================================
# CALIB_DIR = "Calibration"
# # Optional: if automatic board detection fails, give the board region by hand,
# # in PHOTO pixels: (x0, y0, x1, y1). Example: BOARD_ROI = {"Cam1": (1700, 1250, 2300, 1700)}
# BOARD_ROI = {}


# def _load_intrinsics(json_path, img_w, img_h):
#     with open(json_path) as f:
#         d = json.load(f)
#     K = np.array(d["camera_matrix"], dtype=np.float64).reshape(3, 3)
#     dist = np.array(d["dist_coefficients"], dtype=np.float64).flatten()
#     dist = np.concatenate([dist, np.zeros(max(0, 5 - len(dist)))])[:5]
#     res = d.get("image_resolution", {})
#     jw, jh = res.get("width", img_w), res.get("height", img_h)
#     if (jw, jh) != (img_w, img_h):
#         # photo has a different resolution than the calibration: rescale K
#         sx, sy = img_w / jw, img_h / jh
#         print(f"  WARNING: {json_path} is for {jw}x{jh} but photo is {img_w}x{img_h}; rescaling K")
#         K[0, :] *= sx
#         K[1, :] *= sy
#     if abs(dist[4]) > 1e-9:
#         _log(f"  NOTE: k3={dist[4]:.4f} in {json_path} is dropped (Pose2Sim stores 4 coefficients).")
#     return K, dist[:4]


# DICT_NAMES = ["DICT_4X4_50", "DICT_4X4_100", "DICT_4X4_250", "DICT_4X4_1000",
#               "DICT_5X5_50", "DICT_5X5_100", "DICT_5X5_250", "DICT_5X5_1000",
#               "DICT_6X6_50", "DICT_6X6_100", "DICT_6X6_250", "DICT_6X6_1000",
#               "DICT_7X7_250", "DICT_ARUCO_ORIGINAL"]


# def _marker_detector(dic):
#     ar = cv2.aruco
#     if hasattr(ar, "ArucoDetector"):
#         det = ar.ArucoDetector(dic, ar.DetectorParameters())
#         return lambda g: det.detectMarkers(g)
#     return lambda g: ar.detectMarkers(g, dic)


# def _make_board(dict_name, legacy=False):
#     ar = cv2.aruco
#     dic = ar.getPredefinedDictionary(getattr(ar, dict_name))
#     if hasattr(ar, "CharucoBoard_create"):
#         board = ar.CharucoBoard_create(SQUARES_X, SQUARES_Y, SQUARE_LENGTH_M, MARKER_LENGTH_M, dic)
#     else:
#         board = ar.CharucoBoard((SQUARES_X, SQUARES_Y), SQUARE_LENGTH_M, MARKER_LENGTH_M, dic)
#         if hasattr(board, "setLegacyPattern"):
#             board.setLegacyPattern(legacy)
#     return board, dic


# def _charuco_corners(gray, board, dic, K, dist4):
#     ar = cv2.aruco
#     if hasattr(ar, "CharucoDetector"):
#         c, i, _, _ = ar.CharucoDetector(board).detectBoard(gray)
#         return (None, None) if i is None else (i.flatten(), c.reshape(-1, 2))
#     mc, mi, _ = _marker_detector(dic)(gray)
#     if mi is None or len(mi) == 0:
#         return None, None
#     _, c, i = ar.interpolateCornersCharuco(mc, mi, gray, board, K, dist4)
#     return (None, None) if i is None else (i.flatten(), c.reshape(-1, 2))


# def _det_params():
#     """Detector settings for SMALL markers (the board is only ~300 px wide in a 4K frame)."""
#     ar = cv2.aruco
#     p = ar.DetectorParameters()
#     p.adaptiveThreshWinSizeMax = 63
#     p.minMarkerPerimeterRate = 0.005
#     p.cornerRefinementMethod = ar.CORNER_REFINE_SUBPIX
#     return p


# def _detect_markers_tuned(g, dic):
#     ar = cv2.aruco
#     prm = _det_params()
#     if hasattr(ar, "ArucoDetector"):
#         c, i, _ = ar.ArucoDetector(dic, prm).detectMarkers(g)
#     else:
#         c, i, _ = ar.detectMarkers(g, dic, parameters=prm)
#     return c, i


# def _seed_roi(g, dic):
#     """Find the board region: detect the few markers visible at full size / 2x, keep the
#     biggest cluster, return (x0, y0, x1, y1, marker_side_px) in photo pixels, or None."""
#     for sc in (1, 2):
#         im = cv2.resize(g, None, fx=sc, fy=sc, interpolation=cv2.INTER_CUBIC) if sc > 1 else g
#         c, i = _detect_markers_tuned(im, dic)
#         if i is None or len(i) < 3:
#             continue
#         pts = np.array([m.reshape(4, 2) for m in c]) / sc          # (n,4,2)
#         ctr = pts.mean(1)
#         side = float(np.median(np.linalg.norm(pts[:, 0] - pts[:, 1], axis=1)))
#         med = np.median(ctr, axis=0)
#         keep = np.linalg.norm(ctr - med, axis=1) < 15 * side
#         if keep.sum() < 3:
#             continue
#         P = pts[keep].reshape(-1, 2)
#         x0, y0 = P.min(0)
#         x1, y1 = P.max(0)
#         pad = 0.6 * max(x1 - x0, y1 - y0)
#         h, w = g.shape
#         return (int(max(0, x0 - pad)), int(max(0, y0 - pad)),
#                 int(min(w, x1 + pad)), int(min(h, y1 + pad)), side)
#     return None


# def _charuco_in_roi(g, roi, side, board, dic, K, dist4):
#     """Detect the ChArUco corners inside an upscaled crop; return corners in photo pixels."""
#     x0, y0, x1, y1 = roi[:4]
#     crop = g[y0:y1, x0:x1]
#     scale = float(np.clip(70.0 / max(side, 1.0), 1.0, 6.0)) if side else 4.0
#     big = cv2.resize(crop, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
#     ar = cv2.aruco
#     if hasattr(ar, "CharucoDetector"):
#         cd = ar.CharucoDetector(board, ar.CharucoParameters(), _det_params())
#         c, i, _, _ = cd.detectBoard(big)
#         if i is None:
#             return None, None
#         ids, c2d = i.flatten(), c.reshape(-1, 2)
#     else:
#         mc, mi = _detect_markers_tuned(big, dic)
#         if mi is None or len(mi) == 0:
#             return None, None
#         _, c, i = ar.interpolateCornersCharuco(mc, mi, big, board)
#         if i is None:
#             return None, None
#         ids, c2d = i.flatten(), c.reshape(-1, 2)
#     return ids, c2d / scale + np.array([x0, y0], dtype=np.float64)


# def _find_board(gray, K, dist4, name, manual_roi=None):
#     """Locate the ChArUco board in a photo where it is small, then detect its corners
#     in an upscaled crop. Falls back to other dictionaries / the legacy pattern."""
#     names = ["DICT_4X4_250"] + [n for n in DICT_NAMES if n != "DICT_4X4_250"]
#     seen = {}
#     for dn in names:
#         if not hasattr(cv2.aruco, dn):
#             continue
#         for legacy in (False, True):
#             if legacy and hasattr(cv2.aruco, "CharucoBoard_create"):
#                 continue
#             board, dic = _make_board(dn, legacy)
#             roi = (tuple(manual_roi) + (0,)) if manual_roi else _seed_roi(gray, dic)
#             if roi is None:
#                 seen[dn] = 0
#                 continue
#             seen[dn] = 1
#             ids, c2d = _charuco_in_roi(gray, roi, roi[4], board, dic, K, dist4)
#             if ids is not None and len(ids) >= 6:
#                 if dn != "DICT_4X4_250" or legacy:
#                     print(f"  {name}: board found with {dn}, legacy_pattern={legacy} "
#                           f"(not your configured setting)")
#                 _log(f"  {name}: board region x={roi[0]}..{roi[2]}, y={roi[1]}..{roi[3]}")
#                 return board, ids, c2d, gray
#         if manual_roi is not None:
#             break
#     print(f"  {name}: dictionaries where a marker cluster was found: "
#           f"{[k for k, v in seen.items() if v]}")
#     return None, None, None, None


# def _pose_from_photo(img_path, json_path, name):
#     img = cv2.imread(img_path)
#     if img is None:
#         raise FileNotFoundError(f"Cannot read ChArUco photo for {name}: {img_path}")
#     h, w = img.shape[:2]
#     _log(f"  {name}: photo is {w}x{h}")
#     K, dist4 = _load_intrinsics(json_path, w, h)
#     gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
#     board, ids, c2d, _ = _find_board(gray, K, dist4, name, BOARD_ROI.get(name))
#     dbg = f"calib_debug_{name}.jpg"
#     if ids is None:
#         cv2.imwrite(dbg, cv2.resize(img, (w // 3, h // 3)))
#         raise RuntimeError(
#             f"{name}: ChArUco board not found in {img_path}.\n"
#             f"  Look at {dbg}: is the whole board sharp, flat, un-glared and large enough "
#             f"(each marker >= ~25 px)? Also check SQUARES_X/Y={SQUARES_X}x{SQUARES_Y} "
#             f"and that those are SQUARES (not markers) across x down.")
#     obj = _board_corner_xyz(board)[ids]
#     ok, rvec, tvec = cv2.solvePnP(obj, c2d.reshape(-1, 1, 2), K, dist4, flags=cv2.SOLVEPNP_ITERATIVE)
#     if not ok:
#         raise RuntimeError(f"{name}: solvePnP failed")
#     proj, _ = cv2.projectPoints(obj, rvec, tvec, K, dist4)
#     err = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - c2d) ** 2, axis=1))))
#     C = (-cv2.Rodrigues(rvec)[0].T @ tvec).flatten()
#     vis = img.copy()
#     for p in c2d:
#         cv2.circle(vis, (int(p[0]), int(p[1])), 5, (0, 255, 0), -1)
#     cv2.imwrite(dbg, cv2.resize(vis, (w // 3, h // 3)))
#     _log(f"  {name}: {len(ids)} corners, reprojection RMS = {err:.2f} px, "
#          f"camera-to-board distance = {np.linalg.norm(C):.2f} m  (debug image: {dbg})")
#     if err > 3:
#         print(f"  WARNING: {name} reprojection error is high; the pose may be unreliable.")
#     return dict(K=K, dist=dist4, rvec=rvec.flatten(), tvec=tvec.flatten(), size=[w, h], err=err, C=C)


# def _board_corner_xyz(board):
#     pts = board.getChessboardCorners() if hasattr(board, "getChessboardCorners") else board.chessboardCorners
#     return np.asarray(pts, dtype=np.float64).reshape(-1, 3)


# def calibrate_native():
#     """Build Calibration/Calib.toml from the JSON intrinsics + ChArUco photos and
#     return the two camera centres (same world frame as the Pose2Sim TRC)."""
#     _log(f"  Board dimensions used for the metric scale: squares {SQUARES_X}x{SQUARES_Y}, "
#          f"square {SQUARE_LENGTH_M * 1000:.1f} mm, marker {MARKER_LENGTH_M * 1000:.1f} mm "
#          f"-> measure the printed board and confirm these numbers.")
#     # Intrinsics + image size per camera (size taken from the first board photo)
#     cams = {}
#     for name, jpath in (("Cam1", CALIB_CAM1_JSON), ("Cam2", CALIB_CAM2_JSON)):
#         img0 = cv2.imread(EXTRINSIC_SETS[0][name])
#         if img0 is None:
#             raise FileNotFoundError(f"Cannot read ChArUco photo for {name}: {EXTRINSIC_SETS[0][name]}")
#         h, w = img0.shape[:2]
#         _log(f"  {name}: photo is {w}x{h}, {len(EXTRINSIC_SETS)} board position(s)")
#         K, dist4 = _load_intrinsics(jpath, w, h)
#         cams[name] = dict(K=K, dist=dist4, size=[w, h])

#     # Board + detector (tuned for small markers), then joint multi-set extrinsics
#     board, _ = _make_board("DICT_4X4_250")
#     detector = cv2.aruco.CharucoDetector(board, cv2.aruco.CharucoParameters(), _det_params())
#     calib = calibrate_multiset(
#         EXTRINSIC_SETS,
#         {n: (c["K"], c["dist"]) for n, c in cams.items()},
#         board, detector,
#     )
#     for name in cams:
#         rvec, tvec, _C = calib[name]
#         cams[name]["rvec"] = np.asarray(rvec, dtype=np.float64).flatten()
#         cams[name]["tvec"] = np.asarray(tvec, dtype=np.float64).flatten()

#     def fl(a):
#         return "[" + ", ".join(repr(float(x)) for x in a) + "]"

#     lines = []
#     for name, c in cams.items():
#         K = c["K"]
#         lines += [
#             f"[{name}]",
#             f'name = "{name}"',
#             f"size = [ {float(c['size'][0])}, {float(c['size'][1])},]",
#             "matrix = [ " + ", ".join(fl(r) for r in K) + ",]",
#             "distortions = " + fl(c["dist"]),
#             "rotation = " + fl(c["rvec"]),
#             "translation = " + fl(c["tvec"]),
#             "fisheye = false",
#             "",
#         ]
#     lines += ["[metadata]", "adjusted = false", "error = 0.0", ""]

#     # Remove calib-2d left over from the previous attempt (an empty/odd 'calib*' folder
#     # could be picked up by Pose2Sim instead of 'Calibration').
#     if Path("calib-2d").exists():
#         shutil.rmtree("calib-2d")
#     os.makedirs(CALIB_DIR, exist_ok=True)
#     for old in Path(CALIB_DIR).glob("*.toml"):
#         old.unlink()
#     toml_path = Path(CALIB_DIR) / "Calib.toml"
#     toml_path.write_text("\n".join(lines))

#     # read back to make sure the file parses and the centres match
#     C1, C2 = _centres_from_toml(toml_path)
#     sep = np.linalg.norm(C1 - C2)
#     print(f"  wrote {toml_path}; distance between the two cameras = {sep:.2f} m")
#     return C1, C2


# def _centres_from_toml(toml_path):
#     """Camera centres (board frame) from a Pose2Sim Calib.toml."""
#     import toml
#     data = toml.load(toml_path)
#     out = []
#     for name in ("Cam1", "Cam2"):
#         R, _ = cv2.Rodrigues(np.array(data[name]["rotation"], dtype=np.float64))
#         out.append((-R.T @ np.array(data[name]["translation"], dtype=np.float64)).flatten())
#     return out[0], out[1]


# def _file_sha1(path):
#     h = hashlib.sha1()
#     with open(path, "rb") as f:
#         for chunk in iter(lambda: f.read(1 << 20), b""):
#             h.update(chunk)
#     return h.hexdigest()


# def _calib_fingerprint():
#     """Hash of everything the calibration depends on, or None if a file cannot be read
#     (then calibrate_native() runs and reports the problem itself)."""
#     try:
#         import multiset_extrinsics
#         parts = {
#             "version": CALIB_CACHE_VERSION,
#             "board": [SQUARES_X, SQUARES_Y, SQUARE_LENGTH_M, MARKER_LENGTH_M],
#             "intrinsics": [_file_sha1(CALIB_CAM1_JSON), _file_sha1(CALIB_CAM2_JSON)],
#             "images": [[_file_sha1(s_["Cam1"]), _file_sha1(s_["Cam2"])] for s_ in EXTRINSIC_SETS],
#             "solver": _file_sha1(multiset_extrinsics.__file__),
#         }
#         return hashlib.sha1(json.dumps(parts, sort_keys=True).encode()).hexdigest()
#     except Exception:
#         return None


# def get_calibration():
#     """calibrate_native(), unless Calib.toml was already built from exactly the same inputs."""
#     fp = _calib_fingerprint() if REUSE_CALIBRATION_IF_UNCHANGED else None
#     toml_path = Path(CALIB_DIR) / "Calib.toml"
#     cache = Path(CALIB_CACHE_FILE)
#     if fp and toml_path.exists() and cache.exists():
#         try:
#             if json.loads(cache.read_text()).get("fingerprint") == fp:
#                 if Path("calib-2d").exists():          # same cleanup as calibrate_native()
#                     shutil.rmtree("calib-2d")
#                 C1, C2 = _centres_from_toml(toml_path)
#                 print(f"  inputs unchanged since the last run: reusing {toml_path} "
#                       f"(distance between the two cameras = {np.linalg.norm(C1 - C2):.2f} m)")
#                 return C1, C2
#         except Exception:
#             pass                                        # unreadable cache: just recalibrate
#     C1, C2 = calibrate_native()
#     if fp:
#         try:
#             cache.write_text(json.dumps({"fingerprint": fp}))
#         except OSError:
#             pass
#     return C1, C2


# # ==============================================================================
# # KEEP ONLY THE SUBJECT (PERSON 0) IN EACH CAMERA
# # ==============================================================================
# # NEW: the backup copy of every pose json (thousands of small files) is only useful when you want
# # to look at the other people the pose model found. Off by default.
# KEEP_POSE_BACKUP = False


# def keep_only_person(cam_name, person_index, backup_root="pose_all_people_backup"):
#     """Rewrite the pose jsons of `cam_name` so that only people[person_index] remains.
#     Files that already hold just that person (or nobody) are left untouched, so with one person
#     in view nothing is rewritten. With KEEP_POSE_BACKUP the originals are copied to `backup_root`."""
#     cam_dir = next((p for p in sorted(Path("pose").iterdir())
#                     if p.is_dir() and cam_name in p.name and "json" in p.name), None)
#     if cam_dir is None:
#         raise FileNotFoundError(f"No pose json folder for {cam_name}")
#     if KEEP_POSE_BACKUP:
#         backup_dir = Path(backup_root) / cam_dir.name
#         if backup_dir.exists():
#             shutil.rmtree(backup_dir)
#         backup_dir.parent.mkdir(exist_ok=True)
#         shutil.copytree(cam_dir, backup_dir)

#     def _one(jf):
#         """-> (kept, missing, rewritten) for one file. Files with 0 or 1 person are only counted
#         (a quick text search, no json parsing) and never rewritten."""
#         raw = jf.read_bytes()
#         n_people = raw.count(b'"pose_keypoints_2d"')
#         if n_people <= 1 and person_index == 0:
#             return (1, 0, 0) if n_people == 1 else (0, 1, 0)
#         data = json.loads(raw)
#         people = data.get("people", [])
#         if person_index < len(people):
#             res = (1, 0, 1)
#             if len(people) == 1:
#                 return (1, 0, 0)
#             data["people"] = [people[person_index]]
#         else:
#             if not people:
#                 return (0, 1, 0)
#             res = (0, 1, 1)
#             data["people"] = []
#         jf.write_text(json.dumps(data))
#         return res

#     # NEW: files are handled in parallel threads; on Windows the time is mostly file-open overhead
#     # (antivirus scanning), not CPU, so threads help a lot.
#     from concurrent.futures import ThreadPoolExecutor
#     with ThreadPoolExecutor(max_workers=16) as ex:
#         res = list(ex.map(_one, sorted(cam_dir.glob("*.json"))))
#     kept, missing, rewritten = (sum(r[i] for r in res) for i in range(3))
#     _log(f"{cam_name}: {rewritten} pose json files rewritten")
#     # Only worth a line when the subject was lost in some frames
#     if missing or VERBOSE:
#         print(f"{cam_name}: kept person {person_index} in {kept} frames, not found in {missing} frames")


# # ==============================================================================
# # READ THE FILTERED TRC
# # ==============================================================================
# def read_trc(trc_file):
#     """Returns frames, time, markers. Marker positions are reordered with [2, 0, 1] from the
#     TRC's own axis order into the calibration (board) frame, i.e. the same frame as the
#     camera centres from Calib.toml. Units are whatever the TRC header says (metres here)."""
#     with open(trc_file) as f:
#         lines = f.read().splitlines()

#     hi = next(i for i, l in enumerate(lines) if l.startswith("Frame#\tTime"))

#     # Check units from the header (line 3 holds the values, line 2 the names)
#     units = "m"
#     try:
#         names_line = lines[hi - 2].split("\t")
#         values_line = lines[hi - 1].split("\t")
#         units = values_line[names_line.index("Units")].strip()
#     except (ValueError, IndexError):
#         pass
#     scale = 0.001 if units.lower() == "mm" else 1.0
#     if units.lower() not in ("m", "mm"):
#         print(f"WARNING: unexpected TRC units '{units}', assuming metres.")

#     header = lines[hi].split("\t")[2:]
#     names = [header[i].strip() for i in range(0, len(header), 3)]
#     df = pd.read_csv(trc_file, sep="\t", skiprows=hi + 2, header=None)
#     frames = pd.to_numeric(df.iloc[:, 0], errors="coerce").to_numpy(float)
#     df, frames = df[np.isfinite(frames)], frames[np.isfinite(frames)]
#     time = pd.to_numeric(df.iloc[:, 1], errors="coerce").to_numpy(float)

#     markers = {}
#     for k, name in enumerate(names):
#         if name:
#             xyz = np.array(df.iloc[:, 2 + 3 * k: 5 + 3 * k].apply(pd.to_numeric, errors="coerce"),
#                            dtype=float)
#             xyz[np.linalg.norm(np.nan_to_num(xyz), axis=1) < 1e-8] = np.nan
#             markers[name] = xyz[:, [2, 0, 1]] * scale   # TRC (X,Y,Z) -> board frame (Z,X,Y)
#     return frames, time, markers


# def fill_gaps(xyz):
#     """Linear interpolation over NaN gaps. If a marker has almost no valid data,
#     returns an all-NaN array instead of raising, so one bad marker doesn't abort the run."""
#     xyz = xyz.copy()
#     t = np.arange(len(xyz))
#     for k in range(3):
#         ok = np.isfinite(xyz[:, k])
#         if ok.sum() < 2:
#             return np.full_like(xyz, np.nan)
#         xyz[:, k] = np.interp(t, t[ok], xyz[ok, k])
#     return xyz


# def frozen_mask(xyz, win=FROZEN_WINDOW, tol=FROZEN_TOL_M):
#     """True where a marker is (nearly) not moving over a +/- win frame window,
#     i.e. a held / filled value rather than real motion."""
#     n = len(xyz)
#     mask = np.zeros(n, dtype=bool)
#     for i in range(n):
#         seg = xyz[max(0, i - win): min(n, i + win + 1)]
#         mask[i] = np.all(np.ptp(seg, axis=0) < tol)
#     return mask


# # ==============================================================================
# # BODY AXES AND JOINT ANGLES
# # ==============================================================================
# JOINT_COLUMNS = ["R_Hip_Flexion_deg", "L_Hip_Flexion_deg",
#                  "R_Knee_Flexion_deg", "L_Knee_Flexion_deg",
#                  "R_Ankle_Dorsiflexion_deg", "L_Ankle_Dorsiflexion_deg"]


# def _unit(v):
#     n = np.linalg.norm(v)
#     return v / n if n > 0 else v


# def body_axes(mk, fwd):
#     """Return (up, lat). up: from the ankles to the neck, made perpendicular to fwd.
#     lat: towards the subject's right (from the left hip to the right hip), perpendicular
#     to fwd and up. Either is None if the needed markers are unusable."""
#     try:
#         neck = fill_gaps(mk["Neck"])
#         ankles = fill_gaps(0.5 * (mk["RAnkle"] + mk["LAnkle"]))
#         up = np.nanmean(neck - ankles, axis=0)
#         if np.isnan(up).any():
#             return None, None
#         up = _unit(up - (up @ fwd) * fwd)
#     except KeyError:
#         return None, None
#     lat = np.nanmean(mk["RHip"] - mk["LHip"], axis=0)
#     if np.isnan(lat).any():
#         return up, None
#     lat = lat - (lat @ fwd) * fwd - (lat @ up) * up
#     return up, _unit(lat)


# def _sag(v, fwd, up):
#     """Components of vectors v (n,3) in the sagittal plane: (forward, up)."""
#     return v @ fwd, v @ up


# def joint_angles(mk, pelvis, fwd, up):
#     """Sagittal-plane joint angles in degrees, per frame.
#       Hip flexion        : + = thigh in front of the trunk
#       Knee flexion       : + = flexed (0 = straight leg)
#       Ankle dorsiflexion : + = toes up relative to the 90 deg neutral position
#       Trunk lean         : + = leaning forward
#     The vectors are projected on the plane spanned by the walking direction and up,
#     so angles are in the subject's sagittal plane whatever the camera positions."""
#     out = {}
#     neck = fill_gaps(mk["Neck"])
#     f, u = _sag(neck - pelvis, fwd, up)
#     trunk = np.degrees(np.arctan2(f, u))
#     out["Trunk_Lean_deg"] = trunk
#     for s in "RL":
#         hip, knee, ankle = (fill_gaps(mk[f"{s}{j}"]) for j in ("Hip", "Knee", "Ankle"))
#         heel, toe = fill_gaps(mk[f"{s}Heel"]), fill_gaps(mk[f"{s}BigToe"])
#         tf, tu = _sag(knee - hip, fwd, up)              # thigh (hip -> knee)
#         sf, su = _sag(ankle - knee, fwd, up)            # shank (knee -> ankle)
#         thigh_ang = np.arctan2(tf, -tu)                 # from straight down, + knee in front
#         shank_ang = np.arctan2(sf, -su)
#         out[f"{s}_Hip_Flexion_deg"] = np.degrees(thigh_ang) + trunk
#         out[f"{s}_Knee_Flexion_deg"] = np.degrees(thigh_ang - shank_ang)
#         # ankle: angle between the shank (ankle -> knee, pointing up) and the foot (heel -> toe)
#         ff, fu = _sag(toe - heel, fwd, up)
#         ks_f, ks_u = -sf, -su
#         phi = np.arctan2(ks_f * fu - ks_u * ff, ks_f * ff + ks_u * fu)   # signed, -90 deg = neutral
#         ankle_deg = (np.degrees(phi) + 90.0 + 180.0) % 360.0 - 180.0       # wrap to -180..180
#         # Foot markers are the noisiest: drop frames where the heel-toe vector collapses or
#         # stretches (marker glitch), judged against this foot's median length.
#         flen = np.hypot(ff, fu)
#         med = np.nanmedian(flen)
#         ankle_deg[(flen < 0.6 * med) | (flen > 1.5 * med)] = np.nan
#         # also drop isolated spikes (> 30 deg away from the local median)
#         loc = pd.Series(ankle_deg).rolling(7, center=True, min_periods=3).median().to_numpy()
#         ankle_deg[np.abs(ankle_deg - loc) > 30] = np.nan
#         out[f"{s}_Ankle_Dorsiflexion_deg"] = ankle_deg
#     return out


# def foot_rotation(mk, fwd, lat):
#     """Foot progression angle per frame, degrees: heel->toe vector projected on the walking
#     plane, angle from the walking direction. + = toes pointing outward (away from the midline)
#     for both feet. lat points to the subject's right."""
#     out = {}
#     for s, sign in (("R", 1.0), ("L", -1.0)):
#         v = fill_gaps(mk[f"{s}BigToe"]) - fill_gaps(mk[f"{s}Heel"])
#         f, l = v @ fwd, sign * (v @ lat)
#         ang = np.degrees(np.arctan2(l, f))
#         length = np.hypot(f, l)
#         with np.errstate(all="ignore"):
#             ang[length < 0.5 * np.nanmedian(length)] = np.nan     # foot pointing up / down: undefined
#         out[f"{s}_Foot_Rotation_deg"] = ang
#     return out


# # ==============================================================================
# # SCALE SANITY CHECK
# # ==============================================================================
# def scale_check(mk, up):
#     """Rough check of the metric scale: head-top-to-floor height from the TRC against the
#     subject's real height. If the ratio is far from ~0.95-1.0, SQUARE_LENGTH_M / MARKER_LENGTH_M
#     (the only source of metric scale) probably do not match the printed board."""
#     try:
#         head = fill_gaps(mk["Head"]) @ up
#         feet = np.concatenate([fill_gaps(mk[k]) @ up for k in ("RHeel", "LHeel", "RBigToe", "LBigToe")])
#         floor = np.nanpercentile(feet, 2)
#         h = float(np.nanmedian(head - floor))
#     except KeyError:
#         print("Scale check skipped: Head / foot markers missing.")
#         return
#     ratio = h / SUBJECT_HEIGHT_M
#     print(f"Scale check: head-top to floor in the 3D data = {h:.3f} m "
#           f"({100 * ratio:.1f} % of SUBJECT_HEIGHT_M = {SUBJECT_HEIGHT_M} m; "
#           f"expect about 93-100 % when walking, keypoints are not exact)")
#     if not 0.90 <= ratio <= 1.03:
#         print(f"  WARNING: ratio {ratio:.2f} is outside 0.90-1.03. Re-measure the ChArUco board "
#               f"(SQUARE_LENGTH_M={SQUARE_LENGTH_M}, MARKER_LENGTH_M={MARKER_LENGTH_M}); "
#               f"a wrong square size scales every length and the walking speed.")


# # ==============================================================================
# # GAIT CYCLES: toe-off, stance / swing, support phases, per-stride table, mean curves
# # ==============================================================================
# CURVE_JOINTS = [("Hip", "Hip_Flexion_deg"), ("Knee", "Knee_Flexion_deg"),
#                 ("Ankle", "Ankle_Dorsiflexion_deg")]


# def _nanfn(fn, v):
#     v = np.asarray(v, float)
#     return float(fn(v)) if np.isfinite(v).any() else np.nan


# def analyse_cycles(out, mk, time, events, steps, pelvis, fwd, fs, up=None):
#     """Fills the cycle columns of `out` and returns (strides DataFrame, curves DataFrame).
#     Heel strikes = `events` (as before). Toe-off = most backward toe position relative to the
#     pelvis inside the stride (the treadmill version of the Zeni et al. 2008 rule), moved back to
#     the start of the toe lift when TOE_OFF_METHOD == "toe_lift".
#     steps: (start frame, end frame, length, time, width) per step; step j lands at events[j+1].
#     Strides whose duration / length are far from the median are rejected (see STRIDE_*_TOL)."""
#     n = len(out)
#     toe_rel, toe_v = {}, {}
#     for s in "RL":
#         toe = fill_gaps(mk[f"{s}BigToe"])
#         if np.isnan(toe).any():
#             toe = fill_gaps(mk[f"{s}Ankle"])
#         toe_rel[s] = (toe - pelvis) @ fwd
#         toe_v[s] = np.gradient(toe @ up, 1.0 / fs) if up is not None else None

#     # one toe-off per stride (events k -> k+2 are the same foot)
#     ne = len(events)
#     to_of = {}
#     lift_shifts = []
#     for k in range(ne - 2):
#         (i0, s), (i1, _) = events[k], events[k + 2]
#         dur = i1 - i0
#         lo, hi = i0 + int(TOE_OFF_WINDOW[0] * dur), i0 + int(TOE_OFF_WINDOW[1] * dur)
#         seg = toe_rel[s][lo:hi + 1]
#         if len(seg) < 3 or not np.isfinite(seg).all():
#             continue
#         j = int(np.argmin(seg))
#         if 0 < j < len(seg) - 1:                    # a real trough, not the edge of the window
#             t_abs = lo + j
#             if TOE_OFF_METHOD == "toe_lift" and toe_v[s] is not None:
#                 a = max(i0 + 1, t_abs - TOE_LIFT_BACK_FRAMES)
#                 cand = [t for t in range(a, t_abs + 1)
#                         if np.isfinite(toe_v[s][t]) and toe_v[s][t] > TOE_LIFT_SPEED]
#                 if cand:
#                     lift_shifts.append(cand[0] - t_abs)
#                     t_abs = cand[0]
#             to_of[k] = t_abs
#     if lift_shifts:
#         _log(f"Toe-offs moved to the start of the toe lift (vs rearmost toe): "
#              f"{np.mean(lift_shifts):+.1f} +- {np.std(lift_shifts):.1f} frames "
#              f"({len(lift_shifts)} of {len(to_of)} strides)")
#     for k, i in to_of.items():
#         out.loc[i, "Toe_Off"] = events[k][1]

#     # reference values for the outlier rejection (median over ALL candidate strides)
#     durs = [time[events[k + 2][0]] - time[events[k][0]] for k in range(ne - 2)]
#     lens = [steps[k][2] + steps[k + 1][2] if k + 1 < len(steps) else np.nan for k in range(ne - 2)]
#     med_dur = float(np.nanmedian(durs)) if len(durs) else np.nan
#     med_len = float(np.nanmedian(lens)) if np.isfinite(lens).any() else np.nan
#     n_rejected = 0

#     rows, count = [], {"R": 0, "L": 0}
#     for k in range(ne - 2):
#         (i0, s), (ic, _), (i1, _) = events[k], events[k + 1], events[k + 2]
#         dur = time[i1] - time[i0]
#         if not (CYCLE_MIN_S <= dur <= CYCLE_MAX_S):
#             continue
#         if (abs(dur - med_dur) > STRIDE_TIME_TOL_S or
#                 (np.isfinite(lens[k]) and np.isfinite(med_len) and abs(lens[k] - med_len) > STRIDE_LEN_TOL_M)):
#             n_rejected += 1
#             _log(f"  stride rejected as outlier: {s} start frame {i0}, time {dur:.2f} s (median {med_dur:.2f}), "
#                  f"length {lens[k]:.2f} m (median {med_len:.2f})")
#             continue
#         count[s] += 1
#         out.loc[i0:i1 - 1, f"{s}_Stride_Number"] = count[s]
#         out.loc[i0:i1 - 1, f"{s}_Gait_Cycle_pct"] = 100.0 * (np.arange(i0, i1) - i0) / (i1 - i0)
#         r = dict(Side=s, Stride_Number=count[s], Start_Frame=i0, Start_Time_s=time[i0],
#                  Toe_Off_Frame=to_of.get(k, np.nan), End_Frame=i1, Stride_Time_s=dur)
#         if k + 1 < len(steps):                      # the step that lands at the end of this stride
#             r.update(Stride_Length_m=steps[k][2] + steps[k + 1][2],
#                      Step_Length_m=steps[k + 1][2], Step_Time_s=steps[k + 1][3],
#                      Step_Width_m=steps[k + 1][4])
#             r["Walking_Speed_m_s"] = r["Stride_Length_m"] / dur
#             r["Walking_Speed_km_h"] = r["Walking_Speed_m_s"] * 3.6
#         r["Cadence_steps_min"] = 120.0 / dur
#         if k in to_of:
#             t0 = to_of[k]
#             r["Stance_pct"] = 100.0 * (time[t0] - time[i0]) / dur
#             r["Swing_pct"] = 100.0 - r["Stance_pct"]
#             out.loc[i0:t0 - 1, f"{s}_Stance"] = 1
#             out.loc[t0:i1 - 1, f"{s}_Stance"] = 0
#             r["Terminal_DS_pct"] = 100.0 * (time[t0] - time[ic]) / dur       # other foot down -> this toe-off
#             if k - 1 in to_of:                                               # other foot's previous toe-off
#                 r["Initial_DS_pct"] = 100.0 * (time[to_of[k - 1]] - time[i0]) / dur
#                 r["Total_DS_pct"] = r["Initial_DS_pct"] + r["Terminal_DS_pct"]
#                 r["Single_Support_pct"] = r["Stance_pct"] - r["Total_DS_pct"]
#             # foot rotation: median in mid-stance
#             a, b = i0 + int(MIDSTANCE[0] * (t0 - i0)), i0 + int(MIDSTANCE[1] * (t0 - i0))
#             r["Foot_Rotation_deg"] = _nanfn(np.nanmedian, out[f"{s}_Foot_Rotation_deg"].to_numpy()[a:b + 1])
#         # peak joint angles over the stride (the report's range-of-motion rows)
#         seg = lambda c: out[f"{s}_{c}"].to_numpy(float)[i0:i1 + 1]
#         r["Hip_Max_Flexion_deg"] = _nanfn(np.nanmax, seg("Hip_Flexion_deg"))
#         r["Hip_Max_Extension_deg"] = -_nanfn(np.nanmin, seg("Hip_Flexion_deg"))
#         r["Knee_Max_Flexion_deg"] = _nanfn(np.nanmax, seg("Knee_Flexion_deg"))
#         r["Knee_Min_Flexion_deg"] = _nanfn(np.nanmin, seg("Knee_Flexion_deg"))
#         r["Ankle_Max_Dorsiflexion_deg"] = _nanfn(np.nanmax, seg("Ankle_Dorsiflexion_deg"))
#         r["Ankle_Max_Plantarflexion_deg"] = -_nanfn(np.nanmin, seg("Ankle_Dorsiflexion_deg"))
#         rows.append(r)
#     strides = pd.DataFrame(rows)
#     print(f"Strides kept: R {count['R']}, L {count['L']}; rejected as outliers: {n_rejected}")

#     # double support per frame
#     rs, ls = out["R_Stance"], out["L_Stance"]
#     both = rs.notna() & ls.notna()
#     out.loc[both, "Double_Support"] = ((rs[both] == 1) & (ls[both] == 1)).astype(int)

#     # joint angle curves, every valid stride resampled to 0..100 % of the cycle
#     grid = np.linspace(0, 100, 101)
#     curves = pd.DataFrame({"Cycle_pct": grid})
#     for s in "RL":
#         for jname, col in CURVE_JOINTS:
#             stack = []
#             for _, r in strides[strides.Side == s].iterrows():
#                 i0, i1 = int(r.Start_Frame), int(r.End_Frame)
#                 y = out[f"{s}_{col}"].to_numpy(float)[i0:i1 + 1]
#                 x = 100.0 * np.arange(len(y)) / (len(y) - 1)
#                 ok = np.isfinite(y)
#                 if ok.mean() >= 0.7 and ok.sum() >= 5:
#                     stack.append(np.interp(grid, x[ok], y[ok]))
#             if stack:
#                 st = np.array(stack)
#                 curves[f"{s}_{jname}_mean_deg"] = st.mean(axis=0)
#                 curves[f"{s}_{jname}_sd_deg"] = st.std(axis=0)
#                 curves[f"{s}_{jname}_n_strides"] = len(st)
#     return strides, curves


# # (report row, unit, column in the strides table)
# REPORT_ROWS = [
#     ("Cadence", "steps/min", "Cadence_steps_min"),
#     ("Step Time", "s", "Step_Time_s"),
#     ("Stride Time", "s", "Stride_Time_s"),
#     ("Stance Phase", "% of cycle", "Stance_pct"),
#     ("Swing Phase", "% of cycle", "Swing_pct"),
#     ("Initial Double Support", "% of cycle", "Initial_DS_pct"),
#     ("Terminal Double Support", "% of cycle", "Terminal_DS_pct"),
#     ("Single Support", "% of cycle", "Single_Support_pct"),
#     ("Step Length", "m", "Step_Length_m"),
#     ("Stride Length", "m", "Stride_Length_m"),
#     ("Step Width", "m", "Step_Width_m"),
#     ("Foot Rotation Angle (+ = outward)", "deg", "Foot_Rotation_deg"),
#     ("Walking Velocity", "km/h", "Walking_Speed_km_h"),
#     ("Hip Flexion (peak)", "deg", "Hip_Max_Flexion_deg"),
#     ("Hip Extension (peak)", "deg", "Hip_Max_Extension_deg"),
#     ("Knee Flexion (peak)", "deg", "Knee_Max_Flexion_deg"),
#     ("Knee Extension (min flexion; <0 = hyperextension)", "deg", "Knee_Min_Flexion_deg"),
#     ("Ankle Dorsiflexion (peak)", "deg", "Ankle_Max_Dorsiflexion_deg"),
#     ("Ankle Plantarflexion (peak)", "deg", "Ankle_Max_Plantarflexion_deg"),
# ]


# def report_summary(strides):
#     rows = []
#     for label, unit, col in REPORT_ROWS:
#         if col not in strides:
#             continue
#         d = {"Parameter": label, "Unit": unit}
#         for key, sub in (("Left", strides[strides.Side == "L"][col]),
#                          ("Right", strides[strides.Side == "R"][col]),
#                          ("Overall", strides[col])):
#             v = sub.dropna()
#             d[f"{key}_mean"] = v.mean() if len(v) else np.nan
#             d[f"{key}_sd"] = v.std() if len(v) > 1 else np.nan
#             d[f"{key}_n"] = len(v)
#         rows.append(d)
#     return pd.DataFrame(rows)


# def final_summary(kp_summ, os_summ):
#     """Report table to use: every row from the keypoint summary, except the hip / knee / ankle
#     rows that OpenSim also provides, which come from OpenSim. 'Source' says which."""
#     kp = kp_summ.copy()
#     kp["Source"] = "keypoints"
#     os_ = os_summ.copy()
#     os_["Source"] = "OpenSim"
#     fin = pd.concat([kp[~kp.Parameter.isin(os_.Parameter)], os_], ignore_index=True)
#     order = {lbl: i for i, (lbl, _, _) in enumerate(REPORT_ROWS)}
#     fin["_o"] = fin.Parameter.map(order)
#     return fin.sort_values("_o").drop(columns="_o").reset_index(drop=True)


# # ==============================================================================
# # HEEL STRIKE FROM THE HEEL MARKER
# # ==============================================================================
# def refine_heel_strikes(events, mk, up, fs, n):
#     """Move every heel strike (frame, side) to the frame of peak downward vertical velocity of that
#     foot's heel marker, searched in HEEL_STRIKE_SEARCH frames around the ankle-peak estimate.
#     If HEEL_CONTACT_REFINE, it is then moved on to the first frame where the heel has (almost)
#     stopped descending (= contact; the velocity peak itself is just before touch-down).
#     Events whose heel never descends fast enough keep their old frame."""
#     lo, hi = HEEL_STRIKE_SEARCH
#     heel_v = {s: np.gradient(fill_gaps(mk[f"{s}Heel"]) @ up, 1.0 / fs) for s in "RL"}
#     new, shifts, contact_shifts = [], {"R": [], "L": []}, []
#     for i, s in events:
#         a, b = max(1, i + lo), min(n - 2, i + hi)
#         seg = heel_v[s][a:b + 1]
#         if len(seg) < 3 or not np.isfinite(seg).all() or seg.min() > -HEEL_STRIKE_MIN_DOWN_SPEED:
#             new.append((i, s))
#             continue
#         j = int(a + np.argmin(seg))
#         if HEEL_CONTACT_REFINE:
#             j0 = j
#             for d in range(1, HEEL_CONTACT_MAX_FRAMES + 1):
#                 if j0 + d <= n - 2 and heel_v[s][j0 + d] > -HEEL_CONTACT_SPEED:
#                     j = j0 + d
#                     break
#             contact_shifts.append(j - j0)
#         shifts[s].append(j - i)
#         new.append((j, s))
#     new.sort()
#     alt = []                                   # strictly alternating R/L and at least 0.2 s apart
#     for e in new:
#         if alt and (alt[-1][1] == e[1] or e[0] - alt[-1][0] < int(0.2 * fs)):
#             continue
#         alt.append(e)
#     if VERBOSE:
#         msg = ", ".join(f"{s}: {np.mean(v):+.1f} +- {np.std(v):.1f} frames" for s, v in shifts.items() if v)
#         print(f"Heel strikes moved to the heel contact (vs ankle peak): {msg or 'none moved'}")
#         if contact_shifts:
#             print(f"  of which after the peak downward velocity: {np.mean(contact_shifts):+.1f} frames on average")
#     return alt


# # ==============================================================================
# # CONFIG.TOML CHECK (prints only problems unless VERBOSE; never edits your file)
# # ==============================================================================
# def check_config():
#     try:
#         import toml
#         cfg = toml.load("Config.toml")
#     except Exception as e:
#         print(f"NOTE: could not read Config.toml ({e}); settings not checked.")
#         return

#     def find(key):
#         for sec, d in cfg.items():
#             if isinstance(d, dict) and key in d:
#                 return sec, d[key]
#         return None, None

#     lines, problems = [], []
#     for key, want in (("mode", None), ("det_frequency", None), ("participant_height", None),
#                       ("participant_mass", None), ("use_augmentation", False)):
#         sec, val = find(key)
#         flag = ""
#         if want is not None and val != want:
#             flag = f"   <-- expected {want!r}"
#             problems.append(f"  [{sec}] {key} = {val!r}{flag}")
#         lines.append(f"  [{sec}] {key} = {val!r}{flag}")
#     _, h = find("participant_height")
#     if isinstance(h, (int, float)) and abs(h - SUBJECT_HEIGHT_M) > 0.005:
#         note = f"  NOTE: participant_height ({h}) differs from SUBJECT_HEIGHT_M ({SUBJECT_HEIGHT_M})."
#         lines.append(note)
#         problems.append(note)
#     # exports this script never reads: switching them off in Config.toml saves a little time
#     for key in ("make_bvh", "make_c3d"):
#         for sec, d in cfg.items():
#             if isinstance(d, dict) and d.get(key) is True:
#                 problems.append(f"  [{sec}] {key} = true   <-- not used by this script; set to false to save time")
#     shown = lines if VERBOSE else problems
#     if shown:
#         print("\n=== CONFIG.TOML CHECK ===")
#         print("\n".join(shown))


# # ==============================================================================
# # OPENSIM KINEMATICS (rigid segments -> constant heel-to-toe length)
# # ==============================================================================
# def _quiet_opensim():
#     """Lower OpenSim's own log level. OpenSim prints one '[info] Frame ...: total squared error
#     ...' line per frame during inverse kinematics; at 'Warn' only warnings / errors remain."""
#     try:
#         import opensim
#         opensim.Logger.setLevelString(OPENSIM_LOG_LEVEL)
#         # Pose2Sim may set its own level after this call, so the level is also re-applied
#         # right before every inverse-kinematics run (the per-frame lines come from that run).
#         if not getattr(opensim.InverseKinematicsTool, "_quiet_patched", False):
#             _orig_run = opensim.InverseKinematicsTool.run

#             def _run_quiet(self, *a, **k):
#                 opensim.Logger.setLevelString(OPENSIM_LOG_LEVEL)
#                 return _orig_run(self, *a, **k)

#             opensim.InverseKinematicsTool.run = _run_quiet
#             opensim.InverseKinematicsTool._quiet_patched = True
#     except Exception:
#         pass            # OpenSim missing (handled later) or an old API: just keep the default



# def level_trc(trc_file, fwd_board, up_board):
#     """Rewrite a TRC so that X = walking direction, Y = up, Z = the subject's right, the floor is
#     at Y = 0 and the pelvis starts near X = Z = 0 (the frame OpenSim expects). fwd_board / up_board
#     are in the calibration (board) frame used by read_trc(); the TRC's own axes are the board axes
#     permuted by [1, 2, 0]. Both frames are right-handed (checked: (fwd x up) points to the right hip)."""
#     text = Path(trc_file).read_text().splitlines()
#     hi = next(i for i, l in enumerate(text) if l.startswith("Frame#\tTime"))
#     header, names = text[:hi + 2], [x.strip() for x in text[hi].split("\t")[2:] if x.strip()]
#     df = pd.read_csv(trc_file, sep="\t", skiprows=hi + 2, header=None)
#     df = df[np.isfinite(pd.to_numeric(df[0], errors="coerce"))]
#     vals = df.iloc[:, 2:2 + 3 * len(names)].apply(pd.to_numeric, errors="coerce").to_numpy(float)
#     P = vals.reshape(len(vals), len(names), 3)

#     f = np.asarray(fwd_board, float)[[1, 2, 0]]
#     f = f / np.linalg.norm(f)
#     u = np.asarray(up_board, float)[[1, 2, 0]]
#     u = u - (u @ f) * f
#     u = u / np.linalg.norm(u)
#     r = np.cross(f, u)                                   # subject's right
#     Q = P @ np.column_stack([f, u, r])                   # components along (forward, up, right)

#     idx = {n: k for k, n in enumerate(names)}
#     pelvis = 0.5 * (Q[:, idx["RHip"]] + Q[:, idx["LHip"]])
#     floor = np.nanpercentile(np.concatenate([Q[:, idx[k], 1] for k in ("RHeel", "LHeel", "RBigToe", "LBigToe")]), 2)
#     Q[..., 0] -= np.nanmean(pelvis[:, 0])
#     Q[..., 2] -= np.nanmean(pelvis[:, 2])
#     Q[..., 1] -= floor

#     rows = []
#     for k in range(len(Q)):
#         cells = [str(int(float(df.iloc[k, 0]))), str(df.iloc[k, 1])]
#         cells += ["nan" if not np.isfinite(v) else f"{v:.6f}" for v in Q[k].reshape(-1)]
#         rows.append("\t".join(cells))
#     Path(trc_file).write_text("\n".join(header + rows) + "\n")


# def run_opensim_kinematics(Pose2Sim, fwd_board, up_board):
#     """Level every TRC in pose-3d, run Pose2Sim.kinematics, then restore the original TRC files."""
#     trcs = sorted(Path("pose-3d").glob("*.trc"))
#     if not trcs:
#         raise FileNotFoundError("No TRC files in pose-3d.")
#     bak = Path(LEVELED_BACKUP_DIR)
#     if bak.exists():
#         shutil.rmtree(bak)
#     bak.mkdir()
#     for t in trcs:
#         shutil.copy2(t, bak / t.name)
#     try:
#         for t in trcs:
#             level_trc(t, fwd_board, up_board)
#         print("\n=== OPENSIM KINEMATICS (scaling + inverse kinematics) ===")
#         _quiet_opensim()
#         Pose2Sim.kinematics(".")
#     finally:
#         for t in trcs:
#             shutil.copy2(bak / t.name, t)


# def read_mot(mot_file):
#     lines = Path(mot_file).read_text().splitlines()
#     k = next(i for i, l in enumerate(lines) if l.strip().lower() == "endheader")
#     cols = lines[k + 1].split()
#     data = np.array([[float(x) for x in l.split()] for l in lines[k + 2:] if l.strip()])
#     df = pd.DataFrame(data, columns=cols)
#     if any("indegrees=no" in l.lower().replace(" ", "") for l in lines[:k]):
#         for c in cols:
#             if c.lower() != "time" and not c.lower().endswith(("_tx", "_ty", "_tz")):
#                 df[c] = np.degrees(df[c])
#     return df


# def pick_mot():
#     mots = sorted(Path(KINEMATICS_DIR).glob("*.mot"), key=lambda p: p.stat().st_mtime, reverse=True)
#     if not mots:
#         raise FileNotFoundError(f"No .mot file found in '{KINEMATICS_DIR}'.")
#     filt = [m for m in mots if "filt" in m.name.lower()]
#     return (filt or mots)[0]


# def add_opensim_angles(out, mot):
#     """Interpolate the OpenSim hip / knee / ankle angles onto the per-frame table (columns OS_*)."""
#     t = mot["time"].to_numpy(float)
#     low = {c.lower(): c for c in mot.columns}
#     ok = True
#     for s in "RL":
#         for key, name in (("hip_flexion_" + s.lower(), "Hip_Flexion"), ("knee_angle_" + s.lower(), "Knee_Flexion"),
#                           ("ankle_angle_" + s.lower(), "Ankle_Dorsiflexion")):
#             if key not in low:
#                 ok = False
#                 continue
#             y = np.interp(out["Time_s"].to_numpy(float), t, mot[low[key]].to_numpy(float))
#             if name == "Knee_Flexion" and abs(np.nanmin(y)) > abs(np.nanmax(y)):
#                 y = -y                                   # some OpenSim models use negative knee flexion
#             out[f"OS_{s}_{name}_deg"] = y
#     if not ok:
#         print("WARNING: some hip/knee/ankle columns were not found in the .mot file. Columns present:")
#         print("  " + ", ".join(mot.columns))
#     return ok


# def opensim_tables(out, strides):
#     """Per-stride peaks, left/right summary and mean curves from the OpenSim angles, using the same
#     strides (heel strike to heel strike) as the keypoint-based tables."""
#     rows = []
#     for _, r in strides.iterrows():
#         s, i0, i1 = r.Side, int(r.Start_Frame), int(r.End_Frame)
#         seg = lambda c: out[f"OS_{s}_{c}"].to_numpy(float)[i0:i1 + 1]
#         rows.append(dict(
#             Side=s,
#             Hip_Max_Flexion_deg=_nanfn(np.nanmax, seg("Hip_Flexion_deg")),
#             Hip_Max_Extension_deg=-_nanfn(np.nanmin, seg("Hip_Flexion_deg")),
#             Knee_Max_Flexion_deg=_nanfn(np.nanmax, seg("Knee_Flexion_deg")),
#             Knee_Min_Flexion_deg=_nanfn(np.nanmin, seg("Knee_Flexion_deg")),
#             Ankle_Max_Dorsiflexion_deg=_nanfn(np.nanmax, seg("Ankle_Dorsiflexion_deg")),
#             Ankle_Max_Plantarflexion_deg=-_nanfn(np.nanmin, seg("Ankle_Dorsiflexion_deg"))))
#     st = pd.DataFrame(rows)
#     grid = np.linspace(0, 100, 101)
#     curves = pd.DataFrame({"Cycle_pct": grid})
#     for s in "RL":
#         for jname, col in CURVE_JOINTS:
#             stack = []
#             for _, r in strides[strides.Side == s].iterrows():
#                 y = out[f"OS_{s}_{col}"].to_numpy(float)[int(r.Start_Frame):int(r.End_Frame) + 1]
#                 x = 100.0 * np.arange(len(y)) / (len(y) - 1)
#                 good = np.isfinite(y)
#                 if good.mean() >= 0.7 and good.sum() >= 5:
#                     stack.append(np.interp(grid, x[good], y[good]))
#             if stack:
#                 a = np.array(stack)
#                 curves[f"{s}_{jname}_mean_deg"] = a.mean(axis=0)
#                 curves[f"{s}_{jname}_sd_deg"] = a.std(axis=0)
#                 curves[f"{s}_{jname}_n_strides"] = len(a)
#     return report_summary(st), curves


# def run_opensim_pipeline(Pose2Sim, out, strides, fwd_up):
#     if fwd_up is None or not len(strides):
#         print("OpenSim step skipped: no walking axes / strides from the keypoint analysis.")
#         return out
#     try:
#         run_opensim_kinematics(Pose2Sim, *fwd_up)
#         mot_file = pick_mot()
#         _log(f"OpenSim joint angles read from: {mot_file}")
#         if not add_opensim_angles(out, read_mot(mot_file)):
#             return out
#     except ImportError as e:
#         print(f"\nOpenSim step skipped: {e}\n  OpenSim is not installed in this Python environment, so Pose2Sim.kinematics "
#               "cannot run. Install it (see the notes in the reply) and run again.")
#         return out
#     except Exception as e:                                   # keep the keypoint results if OpenSim fails
#         import traceback
#         traceback.print_exc()
#         print(f"\nOpenSim step failed: {e}\n  The keypoint-based results above are unaffected.")
#         return out

#     summ, curves = opensim_tables(out, strides)
#     summ.round(4).to_csv(OS_SUMMARY_CSV, index=False)
#     curves.round(3).to_csv(OS_CURVES_CSV, index=False)
#     out.round(4).to_csv(OUTPUT_CSV, index=False)

#     # The final report = keypoint spatio-temporal rows + OpenSim joint-angle rows
#     kp_summ = report_summary(strides)
#     final = final_summary(kp_summ, summ)
#     final.round(4).to_csv(FINAL_SUMMARY_CSV, index=False)
#     curves.round(3).to_csv(FINAL_CURVES_CSV, index=False)

#     if VERBOSE:
#         kp = kp_summ.set_index("Parameter")
#         print("\n================================================")
#         print("JOINT ANGLES: keypoint geometry vs OpenSim (mean over strides, deg)")
#         print("================================================")
#         print(f"{'parameter':<52s}{'KP L':>8s}{'KP R':>8s}{'OS L':>8s}{'OS R':>8s}")
#         for _, r in summ.iterrows():
#             k = kp.loc[r.Parameter]
#             print(f"{r.Parameter + ' [' + r.Unit + ']':<52s}{k.Left_mean:8.1f}{k.Right_mean:8.1f}{r.Left_mean:8.1f}{r.Right_mean:8.1f}")
#         print(f"OpenSim tables: {Path(OS_SUMMARY_CSV).resolve()}\n                {Path(OS_CURVES_CSV).resolve()}")

#     print("\n================================================")
#     print("FINAL REPORT (spatio-temporal: keypoints; hip / knee / ankle: OpenSim)")
#     print("================================================")
#     print(f"{'parameter':<52s}{'Left':>9s}{'Right':>9s}{'Overall':>9s}  source")
#     for _, r in final.iterrows():
#         print(f"{r.Parameter + ' [' + r.Unit + ']':<52s}{r.Left_mean:9.2f}{r.Right_mean:9.2f}{r.Overall_mean:9.2f}  {r.Source}")
#     print(f"Final tables: {Path(FINAL_SUMMARY_CSV).resolve()}\n              {Path(FINAL_CURVES_CSV).resolve()}")
#     return out


# # ==============================================================================
# # BUILD THE PER-FRAME CSV
# # ==============================================================================
# def build_csv(trc_file, C1, C2, out_csv, belt_speed_ms, height_m):
#     frames, time, mk = read_trc(trc_file)
#     n = len(frames)
#     fs = 1.0 / np.median(np.diff(time))
#     out = pd.DataFrame({"Frame": frames.astype(int), "Time_s": time})

#     # --- hip / knee distances from each camera (markers reordered into the
#     #     calibration frame, the same frame as the camera centres) ------------
#     for label, name in (("R_Hip", "RHip"), ("L_Hip", "LHip"), ("R_Knee", "RKnee"), ("L_Knee", "LKnee")):
#         P = mk[name]
#         out[f"{label}_Cam1_m"] = np.linalg.norm(P - C1, axis=1)
#         out[f"{label}_Cam2_m"] = np.linalg.norm(P - C2, axis=1)

#     for col in JOINT_COLUMNS + ["Trunk_Lean_deg",
#                                 "Step_Length_m", "Step_Time_s", "Step_Speed_m_s", "Cadence_steps_min",
#                                 "Step_Width_m", "Stride_Length_m", "Stride_Time_s", "Stride_Speed_m_s",
#                                 "R_Foot_Rotation_deg", "L_Foot_Rotation_deg",
#                                 "R_Gait_Cycle_pct", "L_Gait_Cycle_pct"]:
#         out[col] = np.nan
#     for col in ("R_Stride_Number", "L_Stride_Number", "R_Stance", "L_Stance", "Double_Support", "Step_Number"):
#         out[col] = pd.array([pd.NA] * n, dtype="Int64")
#     out["Heel_Strike"] = ""
#     out["Toe_Off"] = ""
#     out["Step_Side"] = ""
#     strides, curves = pd.DataFrame(), pd.DataFrame()
#     fwd_up = None

#     # --- gait events -------------------------------------------------------
#     pelvis = fill_gaps(0.5 * (mk["RHip"] + mk["LHip"]))
#     ank = {"R": fill_gaps(mk["RAnkle"]), "L": fill_gaps(mk["LAnkle"])}

#     events = []
#     if np.isnan(pelvis).any() or any(np.isnan(a).any() for a in ank.values()):
#         print("WARNING: hip or ankle marker has no usable data; skipping gait parameters.")
#     else:
#         rel = np.vstack([(a - pelvis) - (a - pelvis).mean(axis=0) for a in ank.values()])
#         fwd = np.linalg.svd(rel, full_matrices=False)[2][0]

#         # Orient the forward axis with toe-minus-heel (skip the check if toes/heels are unusable)
#         toes_heels = []
#         for s in "RL":
#             toe = fill_gaps(mk[f"{s}BigToe"])
#             heel = fill_gaps(mk[f"{s}Heel"])
#             if not (np.isnan(toe).any() or np.isnan(heel).any()):
#                 toes_heels.append(toe - heel)
#         if toes_heels:
#             toe_minus_heel = np.mean(toes_heels, axis=(0, 1))
#             if fwd @ toe_minus_heel < 0:
#                 fwd = -fwd
#         else:
#             print("WARNING: toe/heel markers unusable; forward-axis sign not verified.")

#         # vertical and lateral axes first: the heel-strike refinement below needs "up"
#         up, lat = body_axes(mk, fwd)
#         if up is not None:
#             fwd_up = (fwd.copy(), up.copy())
#             scale_check(mk, up)

#         for s in "RL":
#             r = (ank[s] - pelvis) @ fwd
#             idx, _ = find_peaks(r, distance=max(1, int(0.4 * fs)), prominence=0.2 * np.ptp(r))
#             frozen = frozen_mask(ank[s])
#             for i in idx:
#                 i = int(i)
#                 if i < EDGE_TRIM_FRAMES or i > n - 1 - EDGE_TRIM_FRAMES:
#                     continue                       # too close to the clip edges
#                 if frozen[i]:
#                     continue                       # held / filled marker value
#                 events.append((i, s))
#         events.sort()

#         # keep strictly alternating R/L events
#         alt = []
#         for e in events:
#             if not alt or alt[-1][1] != e[1]:
#                 alt.append(e)
#         events = alt

#         if HEEL_STRIKE_METHOD == "heel_velocity" and up is not None:
#             events = refine_heel_strikes(events, mk, up, fs, n)

#         for i, s in events:
#             out.loc[i, "Heel_Strike"] = s

#         # --- joint angles (sagittal plane), every frame --------------------------------
#         if up is not None:
#             for k, v in joint_angles(mk, pelvis, fwd, up).items():
#                 out[k] = v
#             if lat is not None:
#                 for k, v in foot_rotation(mk, fwd, lat).items():
#                     out[k] = v

#         # --- step / stride parameters ----------------------------------------------
#         heel = {s_: fill_gaps(mk[f"{s_}Heel"]) for s_ in "RL"}
#         use_heel = not any(np.isnan(h).any() for h in heel.values())
#         foot = heel if use_heel else ank          # heel markers for step width if usable
#         step_len_list = []
#         for (i0, _), (i1, s1) in zip(events[:-1], events[1:]):
#             s0 = "L" if s1 == "R" else "R"
#             step_time = time[i1] - time[i0]
#             step_len = float((ank[s1][i1] - ank[s0][i1]) @ fwd)
#             step_wid = float(abs((foot[s1][i1] - foot[s0][i1]) @ lat)) if lat is not None else np.nan
#             out.loc[i0:i1 - 1, "Step_Time_s"] = step_time
#             out.loc[i0:i1 - 1, "Step_Length_m"] = step_len
#             out.loc[i0:i1 - 1, "Step_Speed_m_s"] = step_len / step_time
#             out.loc[i0:i1 - 1, "Cadence_steps_min"] = 60.0 / step_time
#             out.loc[i0:i1 - 1, "Step_Width_m"] = step_wid
#             out.loc[i0:i1 - 1, "Step_Side"] = s1          # foot that lands at the end of this step
#             out.loc[i0:i1 - 1, "Step_Number"] = len(step_len_list) + 1
#             step_len_list.append((i0, i1, step_len, step_time, step_wid))

#         # stride = two consecutive steps (same foot heel strike to the next one)
#         for (a0, a1, la, ta, _), (b0, b1, lb, tb, _) in zip(step_len_list[:-1], step_len_list[1:]):
#             stride_len, stride_time = la + lb, ta + tb
#             out.loc[a0:b1 - 1, "Stride_Length_m"] = stride_len
#             out.loc[a0:b1 - 1, "Stride_Time_s"] = stride_time
#             out.loc[a0:b1 - 1, "Stride_Speed_m_s"] = stride_len / stride_time

#         # --- toe-offs, stance / swing, support phases, per-stride table, joint-angle curves
#         if up is not None:
#             strides, curves = analyse_cycles(out, mk, time, events, step_len_list, pelvis, fwd, fs, up)

#     out.round(4).to_csv(out_csv, index=False)
#     summ = pd.DataFrame()
#     if len(strides):
#         strides.round(4).to_csv(CYCLES_CSV, index=False)
#         curves.round(3).to_csv(CURVES_CSV, index=False)
#         summ = report_summary(strides)
#         summ.round(4).to_csv(SUMMARY_CSV, index=False)

#     print("\n================================================")
#     print("RESULT")
#     print("================================================")
#     print(f"Per-frame CSV: {Path(out_csv).resolve()}  ({len(out)} frames)")
#     print(f"Heel strikes used: {len(events)}  ->  {max(len(events) - 1, 0)} steps")

#     if VERBOSE:
#         # Sanity check on the distances (should be a plausible camera-to-subject range)
#         for cam in ("Cam1", "Cam2"):
#             d = out[f"R_Hip_{cam}_m"]
#             print(f"R_Hip distance to {cam}: mean {d.mean():.2f} m  (min {d.min():.2f}, max {d.max():.2f})")
#         for col in JOINT_COLUMNS:
#             v = out[col].dropna()
#             if len(v):
#                 print(f"{col:26s} mean {v.mean():6.1f}  min {v.min():6.1f}  max {v.max():6.1f}  (range {np.ptp(v):.1f})")
#         if out["Step_Width_m"].notna().any():
#             w = out.dropna(subset=["Step_Width_m"]).drop_duplicates("Step_Time_s")["Step_Width_m"]
#             print(f"Mean step width:  {w.mean():.3f} m")
#         if out["Stride_Length_m"].notna().any():
#             st_ = out.dropna(subset=["Stride_Length_m"]).drop_duplicates("Stride_Time_s")
#             print(f"Mean stride length: {st_['Stride_Length_m'].mean():.3f} m   stride time {st_['Stride_Time_s'].mean():.3f} s")
#         steps = out.dropna(subset=["Step_Speed_m_s"]).drop_duplicates("Step_Time_s")
#         if len(steps):
#             print(f"Mean cadence:     {steps['Cadence_steps_min'].mean():.1f} steps/min")
#             print(f"Mean step length: {steps['Step_Length_m'].mean():.3f} m")
#             print(f"Mean step speed:  {steps['Step_Speed_m_s'].mean():.3f} m/s   "
#                   f"(treadmill belt: {belt_speed_ms:.3f} m/s)")

#     if len(strides):
#         print(f"Valid strides: R {int((strides.Side == 'R').sum())}, L {int((strides.Side == 'L').sum())}")
#         # The keypoint-only table is shown here only when OpenSim will not print the final report
#         if VERBOSE or not RUN_OPENSIM:
#             print(f"Report tables: {Path(CYCLES_CSV).resolve()}\n               {Path(CURVES_CSV).resolve()}\n"
#                   f"               {Path(SUMMARY_CSV).resolve()}")
#             print(f"{'parameter':<52s}{'Left':>9s}{'Right':>9s}{'Overall':>9s}")
#             for _, r in summ.iterrows():
#                 print(f"{r.Parameter + ' [' + r.Unit + ']':<52s}{r.Left_mean:9.2f}{r.Right_mean:9.2f}{r.Overall_mean:9.2f}")
#     return out, strides, fwd_up


# # ==============================================================================
# # ANNOTATED VIDEOS (stickman + labelled hips / knees / ankles of one person)
# # ==============================================================================
# # Keypoint index in the pose json (COCO / Halpe-26 body order, the Pose2Sim default).
# # Joints that get a marker AND a text label.
# ANNOTATE_JOINTS = {"L_Hip": 11, "R_Hip": 12, "L_Knee": 13, "R_Knee": 14, "L_Ankle": 15, "R_Ankle": 16}
# # Other points below the neck: small marker only, no text. (Heel / big toe exist only in the
# # Halpe-26 model, the Pose2Sim default; they are skipped automatically otherwise.)
# # The head (nose, eyes, ears, head top = indices 0-4 and 17) and the neck are never drawn.
# ANNOTATE_MARKER_ONLY = {"L_Shoulder": 5, "R_Shoulder": 6, "L_Elbow": 7, "R_Elbow": 8,
#                         "L_Wrist": 9, "R_Wrist": 10,
#                         "L_BigToe": 20, "R_BigToe": 21, "L_Heel": 24, "R_Heel": 25}
# _ALL_POINTS = {**ANNOTATE_JOINTS, **ANNOTATE_MARKER_ONLY}
# # Stickman: bones between the points above (nothing above the shoulders).
# _SKELETON = [("L_Shoulder", "R_Shoulder"), ("L_Hip", "R_Hip"),
#              ("L_Shoulder", "L_Hip"), ("R_Shoulder", "R_Hip"),
#              ("L_Shoulder", "L_Elbow"), ("L_Elbow", "L_Wrist"),
#              ("R_Shoulder", "R_Elbow"), ("R_Elbow", "R_Wrist"),
#              ("L_Hip", "L_Knee"), ("L_Knee", "L_Ankle"),
#              ("R_Hip", "R_Knee"), ("R_Knee", "R_Ankle"),
#              ("L_Ankle", "L_Heel"), ("L_Ankle", "L_BigToe"), ("L_Heel", "L_BigToe"),
#              ("R_Ankle", "R_Heel"), ("R_Ankle", "R_BigToe"), ("R_Heel", "R_BigToe")]
# _COLOR_R = (60, 60, 255)       # BGR: red-ish for the subject's right side
# _COLOR_L = (255, 160, 0)       # BGR: blue-ish for the left side
# _COLOR_C = (0, 200, 0)         # BGR: green for shoulder line / hip line


# def _load_person_keypoints(cam_name, person_index):
#     """{video frame number: (n_keypoints, 3) array of x, y, confidence} for ONE person."""
#     import re
#     cam_dir = next((p for p in sorted(Path("pose").iterdir())
#                     if p.is_dir() and cam_name in p.name and "json" in p.name), None)
#     if cam_dir is None:
#         raise FileNotFoundError(f"No pose json folder for {cam_name} in 'pose'")
#     out = {}
#     for jf in cam_dir.glob("*.json"):
#         nums = re.findall(r"(\d+)", jf.stem)
#         if not nums:
#             continue
#         with open(jf) as f:
#             people = json.load(f).get("people", [])
#         if person_index < len(people):                       # only this person, nobody else
#             out[int(nums[-1])] = np.array(people[person_index]["pose_keypoints_2d"],
#                                           dtype=float).reshape(-1, 3)
#     return out


# def _smooth_tracks(kp, n_frames, fps):
#     """{point name: (n_frames, 2) array of x, y} for display. The pose model detects every frame
#     on its own, so raw keypoints jitter by a few pixels. Per point: drop low-confidence frames,
#     fill short gaps, remove single-frame spikes (median of 5), then a zero-phase Butterworth
#     low-pass. Frames that stay unusable are NaN (not drawn). Display only: the CSV is unaffected."""
#     from scipy.ndimage import median_filter
#     from scipy.signal import butter, filtfilt
#     use_lp = 0 < ANNOTATE_SMOOTH_CUTOFF_HZ < fps / 2.0
#     if use_lp:
#         b, a = butter(4, ANNOTATE_SMOOTH_CUTOFF_HZ / (fps / 2.0))
#         padlen = 3 * max(len(a), len(b))
#     t = np.arange(n_frames)
#     tracks = {}
#     for name, k in _ALL_POINTS.items():
#         xy = np.full((n_frames, 2), np.nan)
#         for i in range(n_frames):
#             pts = kp.get(i)
#             if pts is None or k >= len(pts):
#                 continue
#             x, y, c = pts[k]
#             if c >= ANNOTATE_MIN_CONF and not (x == 0 and y == 0):
#                 xy[i] = (x, y)
#         idx = np.flatnonzero(np.isfinite(xy[:, 0]))
#         for g0, g1 in zip(idx[:-1], idx[1:]):                 # fill short gaps between valid frames
#             if 0 < g1 - g0 - 1 <= ANNOTATE_MAX_GAP_FRAMES:
#                 for d in range(2):
#                     xy[g0 + 1:g1, d] = np.interp(t[g0 + 1:g1], [g0, g1], [xy[g0, d], xy[g1, d]])
#         ok = np.isfinite(xy[:, 0])
#         bounds = np.flatnonzero(np.diff(np.r_[0, ok.astype(int), 0]))
#         for r0, r1 in zip(bounds[::2], bounds[1::2]):         # each uninterrupted run of valid frames
#             if r1 - r0 < 5:
#                 continue
#             for d in range(2):
#                 seg = median_filter(xy[r0:r1, d], size=5, mode="nearest")
#                 if use_lp and len(seg) > padlen:
#                     seg = filtfilt(b, a, seg)
#                 xy[r0:r1, d] = seg
#         tracks[name] = xy
#     return tracks


# def _put_label(img, text, org, color, font_scale, thick, align_right=False):
#     (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, font_scale, thick)
#     x, y = org
#     if align_right:
#         x -= tw
#     cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, font_scale, (0, 0, 0), thick + 2, cv2.LINE_AA)
#     cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, font_scale, color, thick, cv2.LINE_AA)


# def _sp(p):
#     """Sub-pixel point for OpenCV drawing with shift=4 (avoids rounding jitter)."""
#     return int(round(float(p[0]) * 16)), int(round(float(p[1]) * 16))


# def annotate_video(cam_name, person_index, video_path, out_path):
#     kp = _load_person_keypoints(cam_name, person_index)
#     cap = cv2.VideoCapture(str(video_path))
#     if not cap.isOpened():
#         raise FileNotFoundError(f"Cannot open {video_path}")
#     w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
#     fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
#     n_total = max(int(cap.get(cv2.CAP_PROP_FRAME_COUNT)), (max(kp) + 1) if kp else 0)
#     tracks = _smooth_tracks(kp, n_total, fps)
#     Path(out_path).parent.mkdir(parents=True, exist_ok=True)
#     writer = cv2.VideoWriter(str(out_path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))

#     sc = max(h / 1080.0, 0.5)
#     font, thick, rad = 0.8 * sc, max(2, int(round(2 * sc))), max(3, int(round(6 * sc)))
#     line_w = max(2, int(round(3 * sc)))
#     gap = rad + int(round(8 * sc))                           # text distance from the marker
#     draw_list = [(n, k, True) for n, k in ANNOTATE_JOINTS.items()] + \
#                 [(n, k, False) for n, k in ANNOTATE_MARKER_ONLY.items()]
#     n_frames = n_drawn = 0
#     while True:
#         ok, frame = cap.read()
#         if not ok:
#             break
#         i = n_frames
#         pt = {nm: tr[i] for nm, tr in tracks.items()} if i < n_total else {}
#         valid = {nm: np.isfinite(p).all() for nm, p in pt.items()}
#         drawn_any = False
#         if ANNOTATE_SKELETON:                                # bones first, markers on top
#             for a_, b_ in _SKELETON:
#                 if valid.get(a_) and valid.get(b_):
#                     col = _COLOR_R if a_.startswith("R_") and b_.startswith("R_") else \
#                           _COLOR_L if a_.startswith("L_") and b_.startswith("L_") else _COLOR_C
#                     cv2.line(frame, _sp(pt[a_]), _sp(pt[b_]), col, line_w, cv2.LINE_AA, 4)
#                     drawn_any = True
#         for label, k, labeled in draw_list:
#             if not valid.get(label):
#                 continue
#             x, y = pt[label]
#             color = _COLOR_R if label.startswith("R_") else _COLOR_L
#             if not labeled:                                  # marker only
#                 cv2.circle(frame, _sp((x, y)), max(2, rad * 2 // 3) * 16, color, -1, cv2.LINE_AA, 4)
#                 drawn_any = True
#                 continue
#             cv2.circle(frame, _sp((x, y)), rad * 16, color, -1, cv2.LINE_AA, 4)
#             cv2.circle(frame, _sp((x, y)), (rad + 2) * 16, (255, 255, 255), 1, cv2.LINE_AA, 4)
#             # put the text on the side away from the same joint on the other leg, so the
#             # left/right labels do not overlap (front view); stack vertically if they coincide
#             other = label.replace("R_", "L_") if label.startswith("R_") else label.replace("L_", "R_")
#             ox = pt[other][0] if valid.get(other) else None
#             dy = 0
#             if ox is None or abs(x - ox) < 25 * sc:
#                 left_side = False
#                 dy = gap if label.startswith("R_") else -gap
#             else:
#                 left_side = x < ox
#             _put_label(frame, label, (int(round(x)) + (-gap if left_side else gap),
#                                       int(round(y)) + dy + gap // 2),
#                        color, font, thick, align_right=left_side)
#             drawn_any = True
#         n_drawn += drawn_any
#         writer.write(frame)
#         n_frames += 1
#     cap.release()
#     writer.release()
#     print(f"  {cam_name}: annotated person {person_index} in {n_drawn}/{n_frames} frames -> {out_path}")
#     return out_path


# def annotate_all():
#     print("\n=== ANNOTATED VIDEOS (stickman + labelled hips / knees / ankles, one person) ===")
#     for cam in CAMERA_NAMES:
#         # The pose jsons of both cameras were already reduced to the subject by
#         # keep_only_person(), so the subject is index 0 in every camera.
#         annotate_video(cam, 0, f"videos/{cam}.mp4", Path(ANNOTATED_DIR) / f"{cam}_annotated.mp4")


# # ==============================================================================
# # MAIN
# # ==============================================================================
# def _latest_trc():
#     trc_files = sorted(Path("pose-3d").glob("*_filt_butterworth.trc"),
#                        key=lambda p: p.stat().st_mtime, reverse=True) \
#         or sorted(Path("pose-3d").glob("*.trc"), key=lambda p: p.stat().st_mtime, reverse=True)
#     if not trc_files:
#         raise FileNotFoundError("No Pose2Sim TRC output found in pose-3d.")
#     return trc_files[0]


# def _place_video(src, dst):
#     """Put the video at `dst` without copying it every run: skipped if `dst` is already the same
#     file (same size and modification time; copy2 keeps the time), otherwise a hard link (instant,
#     no extra disk space; works when both are on the same drive), otherwise a normal copy."""
#     src, dst = Path(src), Path(dst)
#     if not src.exists():
#         raise FileNotFoundError(f"Video not found: {src}")
#     if dst.exists():
#         a, b = src.stat(), dst.stat()
#         if a.st_size == b.st_size and abs(a.st_mtime - b.st_mtime) < 2:
#             return
#         dst.unlink()
#     try:
#         os.link(src, dst)
#     except OSError:
#         shutil.copy2(src, dst)


# def _select_box(src, cam):
#     """Let the user drag the box on the first frame (shown scaled down to fit the screen)."""
#     cap = cv2.VideoCapture(str(src))
#     ok, frame = cap.read()
#     cap.release()
#     if not ok:
#         raise RuntimeError(f"{src}: cannot read the first frame")
#     h, w = frame.shape[:2]
#     s = min(1.0, 1000.0 / max(h, w))
#     small = cv2.resize(frame, (int(w * s), int(h * s)))
#     title = f"{cam}: drag a box around the subject + treadmill (generous), ENTER = ok, C = no mask"
#     x, y, bw, bh = cv2.selectROI(title, small, showCrosshair=False)
#     cv2.destroyAllWindows()
#     if bw == 0 or bh == 0:
#         print(f"  {cam}: no box selected, video used unmasked")
#         return None
#     box = (int(x / s), int(y / s), int(min(w, (x + bw) / s)), int(min(h, (y + bh) / s)))
#     print(f"  {cam}: box {box}  -> paste into MASK_BOX to skip this window next time: "
#           f'MASK_BOX["{cam}"] = {box}')
#     return box


# import threading
# _CACHE_LOCK = threading.Lock()


# def _load_video_cache():
#     cache = Path(VIDEO_CACHE_FILE)
#     try:
#         return json.loads(cache.read_text()) if cache.exists() else {}
#     except Exception:
#         return {}


# def _save_video_cache(db):
#     try:
#         Path(VIDEO_CACHE_FILE).write_text(json.dumps(db, indent=1))
#     except OSError:
#         pass


# def _src_key(src):
#     p = Path(src)
#     return {"src": str(p.resolve()), "bytes": p.stat().st_size, "mtime": p.stat().st_mtime}


# def mask_video(src, dst, box, cam, subject_boxes=()):
#     """Copy `src` to `dst` with everything outside `box` filled with MASK_FILL. Same frames, same
#     fps, same size. Skipped if `dst` was already made from the same source with the same box.
#     `subject_boxes` are only drawn (blue) in the preview image."""
#     src_p, dst_p = Path(src), Path(dst)
#     key = {**_src_key(src), "box": [int(v) for v in box], "fill": list(MASK_FILL), "version": 1}
#     db = _load_video_cache()
#     if dst_p.exists() and db.get(dst_p.name) == key:
#         print(f"  {cam}: reusing the masked copy (box {tuple(key['box'])})")
#         return

#     cap = cv2.VideoCapture(str(src_p))
#     fps = cap.get(cv2.CAP_PROP_FPS)
#     ok, frame = cap.read()
#     if not ok or not fps:
#         cap.release()
#         raise RuntimeError(f"Cannot read {src}")
#     h, w = frame.shape[:2]
#     x0, y0, x1, y1 = (int(v) for v in box)
#     x0, x1 = max(0, min(x0, x1)), min(w, max(x0, x1))
#     y0, y1 = max(0, min(y0, y1)), min(h, max(y0, y1))
#     if x1 - x0 < 10 or y1 - y0 < 10:
#         cap.release()
#         raise ValueError(f"{cam}: mask box {box} is empty for a {w}x{h} video")

#     if dst_p.exists() and dst_p.stat().st_nlink > 1:
#         dst_p.unlink()                        # a hard link to the original: never write into it
#     tmp = dst_p.with_name(dst_p.stem + "_tmp" + dst_p.suffix)
#     writer = cv2.VideoWriter(str(tmp), cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
#     if not writer.isOpened():
#         cap.release()
#         raise RuntimeError(f"Cannot write {tmp}")
#     bg = np.empty_like(frame)
#     bg[:] = MASK_FILL
#     n = 0
#     while ok:
#         out = bg.copy()
#         out[y0:y1, x0:x1] = frame[y0:y1, x0:x1]
#         if n == 0:
#             prev = out.copy()
#             for b in subject_boxes:
#                 cv2.rectangle(prev, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (255, 0, 0), 1)
#             cv2.rectangle(prev, (x0, y0), (x1 - 1, y1 - 1), (0, 255, 0), 2)
#             cv2.imwrite(f"mask_preview_{cam}.jpg", prev)
#         writer.write(out)
#         n += 1
#         ok, frame = cap.read()
#     cap.release()
#     writer.release()
#     os.replace(tmp, dst_p)
#     with _CACHE_LOCK:
#         db = _load_video_cache()
#         db[dst_p.name] = key
#         _save_video_cache(db)
#     print(f"  {cam}: masked {n} frames ({w}x{h}), kept x={x0}..{x1}, y={y0}..{y1} "
#           f"(preview: mask_preview_{cam}.jpg)")


# # ---------- automatic subject box ---------------------------------------------------------------
# def _person_detector():
#     """The person detector of the rtmlib model Pose2Sim uses (same mode / device as Config.toml).
#     Returns f(BGR image) -> (n, 4) array of x0, y0, x1, y1."""
#     try:
#         import torch  # noqa: F401  (loads the CUDA / cuDNN DLLs onnxruntime-gpu needs, as in Pose2Sim)
#     except Exception:
#         pass
#     import onnxruntime as ort
#     try:
#         from rtmlib import BodyWithFeet as _Solution     # HALPE_26 (Pose2Sim default)
#     except ImportError:
#         from rtmlib import Body as _Solution
#     mode, dev = "lightweight", "auto"
#     try:
#         import toml
#         pose = toml.load("Config.toml").get("pose", {})
#         if pose.get("mode") in ("lightweight", "balanced", "performance"):
#             mode = pose["mode"]
#         dev = str(pose.get("device", "auto")).lower()
#     except Exception:
#         pass
#     cuda = "CUDAExecutionProvider" in ort.get_available_providers()
#     device = "cuda" if dev in ("auto", "cuda") and cuda else "cpu"
#     det = _Solution(mode=mode, backend="onnxruntime", device=device).det_model

#     def detect(img):
#         a = np.asarray(det(img), dtype=float)
#         if a.size == 0:
#             return np.zeros((0, 4))
#         return a.reshape(len(a), -1)[:, :4]
#     return detect


# def _iou(a, b):
#     ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
#     iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
#     inter = ix * iy
#     ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
#     return inter / ua if ua > 0 else 0.0


# def _pick_subject(dets, w, h):
#     """dets: one (n, 4) array per sampled frame. Returns the subject's box in every frame where it
#     was found (list) and the number of other people whose centre falls inside the subject's area.
#     Subject = the box with the best (frames in which a box overlaps it) x sqrt(area) x centrality."""
#     cands = [b for bs in dets for b in bs]
#     if not cands:
#         return []
#     half_diag = 0.5 * np.hypot(w, h)
#     best, best_score = None, -1.0
#     for b in cands:
#         support = sum(1 for bs in dets if any(_iou(b, c) > 0.3 for c in bs))
#         area = max(1.0, (b[2] - b[0]) * (b[3] - b[1]))
#         cx, cy = 0.5 * (b[0] + b[2]), 0.5 * (b[1] + b[3])
#         central = 1.0 - 0.5 * np.hypot(cx - w / 2, cy - h / 2) / half_diag
#         score = support * np.sqrt(area) * central
#         if score > best_score:
#             best, best_score = b, score
#     # follow the subject through the samples (2 passes: re-seed with the median box)
#     seed = best
#     for _ in range(2):
#         track = []
#         for bs in dets:
#             if len(bs):
#                 ious = [_iou(seed, c) for c in bs]
#                 k = int(np.argmax(ious))
#                 if ious[k] > 0.2:
#                     track.append(bs[k])
#         if track:
#             seed = np.median(np.array(track), axis=0)
#     return track


# def _auto_box(src, cam, detector=None):
#     """Find the subject automatically. Returns (box, subject_boxes) or (None, [])."""
#     cap = cv2.VideoCapture(str(src))
#     n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
#     ok, frame = cap.read()
#     if not ok:
#         cap.release()
#         raise RuntimeError(f"{src}: cannot read the first frame")
#     h, w = frame.shape[:2]
#     idx = np.unique(np.linspace(0.03 * n, 0.97 * n, AUTO_MASK_SAMPLES).astype(int)) if n > 0 else [0]
#     if detector is None:
#         detector = _person_detector()
#     dets = []
#     for i in idx:
#         cap.set(cv2.CAP_PROP_POS_FRAMES, int(i))
#         ok, frame = cap.read()
#         if ok:
#             dets.append(detector(frame))
#     cap.release()

#     track = _pick_subject(dets, w, h)
#     if not track:
#         print(f"  {cam}: automatic mask found nobody in {len(dets)} sampled frames")
#         return None, []
#     t = np.array(track)
#     x0, y0 = t[:, 0].min(), t[:, 1].min()
#     x1, y1 = t[:, 2].max(), t[:, 3].max()
#     bw, bh = np.median(t[:, 2] - t[:, 0]), np.median(t[:, 3] - t[:, 1])
#     mx, my = AUTO_MASK_MARGIN
#     box = (int(max(0, x0 - mx * bw)), int(max(0, y0 - my * bh)),
#            int(min(w, x1 + mx * bw)), int(min(h, y1 + my * bh)))

#     if len(track) < 0.6 * len(dets):
#         print(f"  WARNING {cam}: subject found in only {len(track)} of {len(dets)} sampled frames; "
#               f"check mask_preview_{cam}.jpg")
#     # other people whose centre is inside the kept area will still be detected
#     tracked = {tuple(np.round(b, 3)) for b in track}
#     inside = sum(1 for bs in dets if any(tuple(np.round(b, 3)) not in tracked
#                  and box[0] < 0.5 * (b[0] + b[2]) < box[2] and box[1] < 0.5 * (b[1] + b[3]) < box[3]
#                  for b in bs))
#     # someone just walking past costs only a few frames; warn only if they stay in the area
#     if inside > 0.5 * len(dets):
#         print(f"  WARNING {cam}: another person is inside the kept area in {inside} sampled frame(s); "
#               f"they will still be detected. Check mask_preview_{cam}.jpg; if needed set MASK_BOX['{cam}'] by hand.")
#     print(f"  {cam}: subject found automatically in {len(track)}/{len(dets)} sampled frames, "
#           f"kept area x={box[0]}..{box[2]}, y={box[1]}..{box[3]}")
#     return box, [list(map(float, b)) for b in track]


# def _decide_box(cam, src, dst):
#     """-> (box or None, subject boxes for the preview), following MASK_BOX[cam]."""
#     setting = MASK_BOX.get(cam, "auto")
#     subject_boxes = []
#     if setting == "auto":
#         db = _load_video_cache()
#         ck = f"auto_box:{Path(dst).name}"
#         params = [AUTO_MASK_SAMPLES, list(AUTO_MASK_MARGIN), 1]
#         hit = db.get(ck)
#         if hit and hit.get("key") == _src_key(src) and hit.get("params") == params:
#             return tuple(hit["box"]), hit.get("track", [])
#         try:
#             box, subject_boxes = _auto_box(src, cam)
#         except Exception as e:
#             print(f"  {cam}: automatic mask failed ({e})")
#             box = None
#         if box is not None:
#             with _CACHE_LOCK:
#                 db = _load_video_cache()
#                 db[ck] = {"key": _src_key(src), "params": params, "box": list(box), "track": subject_boxes}
#                 _save_video_cache(db)
#             return box, subject_boxes
#         return (_select_box(src, cam) if AUTO_MASK_FALLBACK == "select" else None), []
#     if setting == "select":
#         return _select_box(src, cam), []
#     return setting, []


# def _write_video(cam, src, dst, box, subject_boxes):
#     if box is None:
#         with _CACHE_LOCK:
#             db = _load_video_cache()
#             if db.pop(Path(dst).name, None) is not None:   # forget a masked copy from an earlier run
#                 _save_video_cache(db)
#                 if Path(dst).exists():
#                     Path(dst).unlink()
#         _place_video(src, dst)
#     else:
#         mask_video(src, dst, box, cam, subject_boxes)


# def prepare_videos(items):
#     """items: [(cam, src, dst), ...]. The boxes are found one camera after the other (a selection
#     window may open); the masked videos are then written for all cameras AT THE SAME TIME."""
#     from concurrent.futures import ThreadPoolExecutor
#     boxes = [_decide_box(cam, src, dst) for cam, src, dst in items]
#     with ThreadPoolExecutor(max_workers=len(items)) as ex:
#         futs = [ex.submit(_write_video, cam, src, dst, box, sb)
#                 for (cam, src, dst), (box, sb) in zip(items, boxes)]
#         for f in futs:
#             f.result()                                     # re-raise any error


# def main():
#     from Pose2Sim import Pose2Sim

#     try:
#         _main(Pose2Sim)
#     finally:
#         print_timings()


# def _main(Pose2Sim):
#     check_config()

#     if REUSE_EXISTING_3D:
#         # Analysis-only run: start from the 3D data of the last full run.
#         print("\n=== REUSING 3D DATA FROM THE LAST FULL RUN (calibration, pose estimation, "
#               "triangulation, filtering skipped) ===")
#         calib_toml = Path(CALIB_DIR) / "Calib.toml"
#         if not calib_toml.exists():
#             raise FileNotFoundError(f"{calib_toml} not found: do one full run (REUSE_EXISTING_3D = False) first.")
#         C1, C2 = _centres_from_toml(calib_toml)
#         trc_file = _latest_trc()
#         print(f"  3D data: {trc_file}")
#     else:
#         with _stage("Setup (videos)"):
#             os.makedirs("videos", exist_ok=True)
#             os.makedirs("pose-3d", exist_ok=True)
#             prepare_videos([("Cam1", VID_CAM1_PATH, "videos/Cam1.mp4"),
#                             ("Cam2", VID_CAM2_PATH, "videos/Cam2.mp4")])

#         print("\n=== CALIBRATION (JSON intrinsics + ChArUco solvePnP) ===")
#         with _stage("Calibration"):
#             C1, C2 = get_calibration()

#         # An old 'pose-sync' would be preferred by triangulation, so it must not survive.
#         for stale in ("pose-sync", "pose-associated"):
#             if Path(stale).exists():
#                 shutil.rmtree(stale)

#         print("\n=== POSE2SIM PIPELINE ===")
#         with _stage("2D pose estimation (both videos)"):
#             Pose2Sim.poseEstimation(".")

#         # Keep ONLY the subject (person 0) in BOTH cameras, so sync, triangulation, filtering,
#         # the CSVs and the annotated videos all see a single person.
#         with _stage("Keep only the subject"):
#             for cam in CAMERA_NAMES:
#                 keep_only_person(cam, _subject_index(cam))

#         if APPLY_SYNC_TO_TRIANGULATION:
#             with _stage("Synchronization"):
#                 Pose2Sim.synchronization(CALIB_SYNC_CONFIG)
#                 if not Path("pose-sync").exists():
#                     raise RuntimeError("Synchronization did not create 'pose-sync'. Check the Pose2Sim log.")
#         else:
#             _log("Synchronization skipped: triangulation uses the unshifted keypoints in 'pose'.")
#         with _stage("Triangulation"):
#             Pose2Sim.triangulation(".")
#         with _stage("Filtering"):
#             Pose2Sim.filtering(".")

#         trc_file = _latest_trc()

#     with _stage("Gait analysis (build_csv)"):
#         out, strides, fwd_up = build_csv(trc_file, C1, C2, OUTPUT_CSV,
#                                          belt_speed_ms=TREADMILL_SPEED_KMH / 3.6, height_m=SUBJECT_HEIGHT_M)

#     if RUN_OPENSIM:
#         with _stage("OpenSim (scaling + IK + tables)"):
#             run_opensim_pipeline(Pose2Sim, out, strides, fwd_up)

#     if ANNOTATE_VIDEOS:
#         with _stage("Annotated videos"):
#             annotate_all()


# if __name__ == "__main__":
#     main()



##################################################################################################################################
# Code: Gait pattern extraction
# Subject: Young male adult with normal BMI and 173cm height, with normal gait and hand swings, walking on treadmill at 3kmph speed

import os

# Must be set BEFORE importing NumPy / OpenCV / Pose2Sim
os.environ["KMP_DUPLICATE_LIB_OK"] = "TRUE"
os.chdir(os.path.dirname(os.path.abspath(__file__)))

import contextlib
import hashlib
import json
import shutil
import time
from pathlib import Path

import cv2
import numpy as np
import pandas as pd
from scipy.signal import find_peaks

from multiset_extrinsics import calibrate_multiset

SUBJECT_HEIGHT_M = 1.73
TREADMILL_SPEED_KMH = 3.0

# NEW: console output control.
#   False -> only warnings, errors, stage headers and the final report are printed.
#   True  -> also prints the diagnostics (calibration details, event-shift statistics, rejected
#            strides, keypoint-vs-OpenSim comparison table, Config.toml check, ...).
VERBOSE = False
# NEW: OpenSim's own logger is what printed the "[info] Frame ... total squared error ..." lines
# during inverse kinematics. Levels: "Off", "Critical", "Error", "Warn", "Info", "Debug", "Trace".
OPENSIM_LOG_LEVEL = "Warn"

# NEW: time-saving switches (none of them changes the results).
#   REUSE_EXISTING_3D = True   -> analysis-only run. Skips calibration, pose estimation, triangulation
#       and filtering and starts from the 3D data (TRC in 'pose-3d') and 'Calibration/Calib.toml' of
#       the last FULL run. Use it when you only changed gait / report settings. Needs a full run first.
#       (OpenSim and the annotated videos still run if RUN_OPENSIM / ANNOTATE_VIDEOS are on.)
#   REUSE_CALIBRATION_IF_UNCHANGED = True -> a full run reuses Calibration/Calib.toml when the
#       intrinsics JSONs, the ChArUco photos, the board size and multiset_extrinsics.py are exactly
#       the same as when it was built (checked with a hash stored in CALIB_CACHE_FILE). If you change
#       the board detection settings in THIS file, bump CALIB_CACHE_VERSION or delete CALIB_CACHE_FILE.
REUSE_EXISTING_3D = False
REUSE_CALIBRATION_IF_UNCHANGED = True
CALIB_CACHE_FILE = "calib_cache.json"
CALIB_CACHE_VERSION = 1


def _log(*args, **kwargs):
    """print() that only shows up when VERBOSE is True."""
    if VERBOSE:
        print(*args, **kwargs)


# NEW: stage timer. Every major stage of main() is timed and a summary is printed at the end
# (also if the run stops with an error), so you can see which stage is worth optimising.
_TIMINGS = []


@contextlib.contextmanager
def _stage(label):
    t0 = time.perf_counter()
    try:
        yield
    finally:
        _TIMINGS.append((label, time.perf_counter() - t0))


def print_timings():
    if not _TIMINGS:
        return
    total = sum(t for _, t in _TIMINGS)
    print("\n=== TIME PER STAGE ===")
    for label, t in _TIMINGS:
        print(f"  {label:<38s}{t:8.1f} s  {100 * t / max(total, 1e-9):5.1f} %")
    print(f"  {'total of the stages above':<38s}{total:8.1f} s")


CALIB_CAM1_JSON = "abhi_fullhd_charuco_better.json"
CALIB_CAM2_JSON = "lek_fullhd_charuco_better.json"

# ------------------------------------------------------------------------------
# MULTIPLE CHARUCO IMAGE SETS FOR EXTRINSICS
# ------------------------------------------------------------------------------
IMG_CAM1_PATHS = [
    r"c:\Users\Genrobotics\Downloads\snap_1_front.jpg",
    r"c:\Users\Genrobotics\Downloads\snap_2_front.jpg",
    r"c:\Users\Genrobotics\Downloads\snap_3_front.jpg"
]
IMG_CAM2_PATHS = [
    r"c:\Users\Genrobotics\Downloads\snap_1_side.jpg",
    r"c:\Users\Genrobotics\Downloads\snap_2_side.jpg",
    r"c:\Users\Genrobotics\Downloads\snap_3_side.jpg"
]

assert len(IMG_CAM1_PATHS) == len(IMG_CAM2_PATHS), \
    "need one Cam1 and one Cam2 image per board position"
EXTRINSIC_SETS = [{"Cam1": a, "Cam2": b} for a, b in zip(IMG_CAM1_PATHS, IMG_CAM2_PATHS)]

VID_CAM1_PATH = r"c:\Users\Genrobotics\Downloads\abhay_front_20s.mp4"
VID_CAM2_PATH = r"c:\Users\Genrobotics\Downloads\abhay_side_20s.mp4"

# NEW: MASK EVERYTHING OUTSIDE THE SUBJECT. The pose model runs once per detected person, so other
# people in view make pose estimation several times slower (and the wrong person can be picked).
# Each video is copied to 'videos/' with everything outside its box filled with solid grey. The
# frame is NOT cropped, so pixel coordinates and the calibration stay valid.
#   "auto"          : find the subject automatically (default). The person detector Pose2Sim uses
#                     runs on AUTO_MASK_SAMPLES frames spread over the clip; the subject is the
#                     person found at the same place in (almost) all of them, preferring large and
#                     central people (on a treadmill: present all the time, stays in place, closest
#                     to the camera). The box covers all those detections plus AUTO_MASK_MARGIN.
#   (x0, y0, x1, y1): keep this box (video pixels), e.g. if "auto" picks the wrong person.
#   "select"        : drag the box by hand on the first frame (ENTER = ok, C = no mask).
#   None            : no mask.
# ALWAYS check 'mask_preview_Cam1.jpg' / 'mask_preview_Cam2.jpg': green = the kept area, the blue
# boxes = the subject as detected in the sampled frames.
# The box and the masked copy are reused on the next run if the source video is unchanged.
MASK_BOX = {"Cam1": "auto", "Cam2": "auto"}
AUTO_MASK_SAMPLES = 20                # frames sampled for the automatic box
AUTO_MASK_MARGIN = (0.25, 0.10)       # extra width / height added on EACH side, as a fraction of
                                      # the subject's box (arm swing, step length, detector error)
AUTO_MASK_FALLBACK = "select"         # if "auto" finds nobody: "select" (window) or None (no mask)
MASK_FILL = (128, 128, 128)           # BGR colour outside the box
VIDEO_CACHE_FILE = "video_cache.json"

# !! MEASURE THESE ON THE PRINTED BOARD WITH A RULER. The metric scale of the whole 3D
# !! reconstruction (step length, speed, ...) comes from these two numbers: a 3 % error here is a
# !! 3 % error in every length and in walking speed. See also scale_check() below.
SQUARES_X = 8   # columns
SQUARES_Y = 6   # rows
SQUARE_LENGTH_M = 0.0435  # 4.35 cm
MARKER_LENGTH_M = 0.0290  # 2.9 cm

# Only this person (index in each camera's Pose2Sim pose output) is kept, triangulated and
# analysed. Both cameras are reduced to this person right after pose estimation by
# keep_only_person(); afterwards the subject is index 0 in every camera's json files.
# Index 0 is whoever Pose2Sim lists first in each json; if the two cameras list the subject
# at different positions, use a per-camera dict here, e.g. {"Cam1": 0, "Cam2": 1}.
SUBJECT_PERSON_INDEX = 0
CAMERA_NAMES = ("Cam1", "Cam2")


def _subject_index(cam_name):
    if isinstance(SUBJECT_PERSON_INDEX, dict):
        return SUBJECT_PERSON_INDEX[cam_name]
    return SUBJECT_PERSON_INDEX


# Heel strike detection
#   "heel_velocity": the heel strike is the frame of PEAK DOWNWARD VERTICAL VELOCITY of the heel marker,
#                    searched in a small window around the old estimate. On your data this lands about
#                    2-3 frames after the ankle's forward peak and is consistent from stride to stride.
#   "ankle_peak"   : the previous method (frame where the ankle is furthest forward of the pelvis).
HEEL_STRIKE_METHOD = "heel_velocity"
HEEL_STRIKE_SEARCH = (-8, 15)            # frames around the ankle-peak estimate that are searched
HEEL_STRIKE_MIN_DOWN_SPEED = 0.05        # m/s; if the heel never descends this fast, keep the ankle-peak frame

# The peak downward velocity happens just BEFORE the heel touches down, which made heel strikes
# slightly early (stance and double support too long). With this on, the heel strike is moved to the
# first frame after that peak where the heel has (almost) stopped descending = contact.
HEEL_CONTACT_REFINE = True
HEEL_CONTACT_SPEED = 0.05                # m/s; "stopped descending" threshold
HEEL_CONTACT_MAX_FRAMES = 6              # look at most this many frames after the velocity peak

# Toe-off detection
#   "toe_lift": start from the toe's most backward position (Zeni rule), then move back to the first
#               frame (within TOE_LIFT_BACK_FRAMES) where the toe starts rising faster than
#               TOE_LIFT_SPEED. The rearmost toe position comes after the real toe-off, so the
#               plain rule made stance too long.
#   "toe_back": the previous behaviour (most backward toe position only).
TOE_OFF_METHOD = "toe_lift"
TOE_LIFT_SPEED = 0.15                    # m/s upward toe velocity that counts as "lifting"
TOE_LIFT_BACK_FRAMES = 8                 # at most this many frames before the rearmost position

# OpenSim kinematics (Pose2Sim.kinematics): rigid segments, so the heel-to-toe length is constant.
#   Needs OpenSim installed in the same Python environment (see the notes next to the code).
#   Pose2Sim expects X forward, Y up; your calibration frame is not floor-aligned (the board was
#   upright), so the TRC is rotated into that frame before the call and restored afterwards.
RUN_OPENSIM = True
KINEMATICS_DIR = "kinematics"                       # folder Pose2Sim writes the .osim / .mot files to
LEVELED_BACKUP_DIR = "pose-3d_before_leveling"      # originals of the TRC files, restored after the call
OS_CURVES_CSV = "pose-3d/gait_cycle_curves_opensim.csv"
OS_SUMMARY_CSV = "pose-3d/gait_report_summary_opensim.csv"
# The report you should use: spatio-temporal rows from the keypoints, hip / knee / ankle
# rows from OpenSim (the keypoint knee/ankle angles show artefacts: false left/right asymmetry,
# knee hyperextension). A 'Source' column says where each row comes from.
FINAL_SUMMARY_CSV = "pose-3d/gait_report_summary_final.csv"
FINAL_CURVES_CSV = "pose-3d/gait_cycle_curves_final.csv"      # joint-angle curves from OpenSim

# Gait-event filtering
# 60 frames (1 s at 60 Hz) instead of 10: the first heel strike of your clip (frame 45)
# was a false / start-up event and produced a 0.80 m "stride".
EDGE_TRIM_FRAMES = 60        # ignore heel strikes this close to the clip start/end
FROZEN_WINDOW = 2            # frames on each side used to detect a frozen marker
FROZEN_TOL_M = 1e-4          # marker moving less than this over the window = frozen

# Stride outlier rejection. A stride is dropped when its duration or length differs from the
# median of all strides by more than these tolerances (start-up transients, missed / false events).
STRIDE_TIME_TOL_S = 0.10
STRIDE_LEN_TOL_M = 0.15

# Pose2Sim configuration for Native Calibration and Synchronization
CALIB_SYNC_CONFIG = {
    "project": {"project_dir": "."},
    "synchronization": {
        "synchronization_gui": False,
        "display_sync_plots": False,
        "save_sync_plots": True,
        "keypoints_to_consider": ["RWrist", "LWrist", "RAnkle", "LAnkle"],
        "approx_time_maxspeed": "auto",
        "time_range_around_maxspeed": 2.0,
        "likelihood_threshold_synchronization": 0.4,
        "filter_cutoff": 6,
        "filter_order": 4,
    },
}

# Synchronization: Pose2Sim estimates the camera offset from the 2D keypoints (it never touches
# the video files) and writes time-shifted copies of the keypoint JSONs to 'pose-sync'.
# Triangulation prefers 'pose-sync' over 'pose'. For steady treadmill walking the correlation
# has near-equal peaks one step/stride apart, so the offset it picks can be wrong.
#   False -> synchronization is NOT run at all (its result was never used in this mode), and
#            triangulation reads the UNshifted keypoints ('pose'). Use this when the videos are
#            already started together. No sync plots / offset are produced.
#   True  -> run it and triangulate the shifted keypoints from 'pose-sync'.
APPLY_SYNC_TO_TRIANGULATION = False

# Annotated videos of ONE person: a stickman plus labelled hips / knees / ankles (R_Knee, L_Knee, ...)
# and small markers on the other points below the neck. Nothing is drawn on the head or neck.
# Drawn from that person's 2D keypoints in the original 'pose' json files (independent of the
# synchronization above). Both cameras' json files were already reduced to the subject by
# keep_only_person(), so in both cameras the subject is always index 0 and nobody else is drawn.
ANNOTATE_VIDEOS = False   # NEW: off by default (re-reads and re-encodes both videos); set True when needed
ANNOTATED_DIR = "annotated_videos"       # not 'videos/': Pose2Sim would treat extra files there as cameras
ANNOTATE_MIN_CONF = 0.3                   # skip keypoints the pose model is unsure about
ANNOTATE_SKELETON = True                   # draw the stickman (bones) below the neck
ANNOTATE_SMOOTH_CUTOFF_HZ = 6.0           # low-pass for the drawn points (0 = off); same as the 3D filter
ANNOTATE_MAX_GAP_FRAMES = 6               # interpolate gaps up to this long; longer gaps are not drawn

OUTPUT_CSV = "pose-3d/gait_per_frame.csv"

# Extra tables written next to OUTPUT_CSV, everything the patient report needs:
#   gait_cycles.csv        one row per stride (per foot): times, lengths, stance/swing, support
#                          phases, foot rotation, peak joint angles
#   gait_cycle_curves.csv  hip / knee / ankle angle over 0-100 % of the gait cycle (mean, SD per foot)
#   gait_report_summary.csv  the report parameters, left / right / overall mean +- SD
CYCLES_CSV = "pose-3d/gait_cycles.csv"
CURVES_CSV = "pose-3d/gait_cycle_curves.csv"
SUMMARY_CSV = "pose-3d/gait_report_summary.csv"
CYCLE_MIN_S, CYCLE_MAX_S = 0.6, 2.5      # a stride outside this duration is not used
TOE_OFF_WINDOW = (0.40, 0.90)            # toe-off is searched in this part of the stride
MIDSTANCE = (0.25, 0.75)                 # part of stance used for the foot rotation angle


# ==============================================================================
# CALIBRATION WITHOUT POSE2SIM'S calibration() STEP
#   intrinsics  : read from your two JSON files
#   extrinsics  : cv2.solvePnP on the ChArUco board photo of each camera
#   output      : Calibration/Calib.toml  (Pose2Sim format, read by triangulation)
# The two photos must show the board in the SAME place (not moved between shots),
# otherwise the two cameras end up in different world frames.
# ==============================================================================
CALIB_DIR = "Calibration"
# Optional: if automatic board detection fails, give the board region by hand,
# in PHOTO pixels: (x0, y0, x1, y1). Example: BOARD_ROI = {"Cam1": (1700, 1250, 2300, 1700)}
BOARD_ROI = {}


def _load_intrinsics(json_path, img_w, img_h):
    with open(json_path) as f:
        d = json.load(f)
    K = np.array(d["camera_matrix"], dtype=np.float64).reshape(3, 3)
    dist = np.array(d["dist_coefficients"], dtype=np.float64).flatten()
    dist = np.concatenate([dist, np.zeros(max(0, 5 - len(dist)))])[:5]
    res = d.get("image_resolution", {})
    jw, jh = res.get("width", img_w), res.get("height", img_h)
    if (jw, jh) != (img_w, img_h):
        # photo has a different resolution than the calibration: rescale K
        sx, sy = img_w / jw, img_h / jh
        print(f"  WARNING: {json_path} is for {jw}x{jh} but photo is {img_w}x{img_h}; rescaling K")
        K[0, :] *= sx
        K[1, :] *= sy
    if abs(dist[4]) > 1e-9:
        _log(f"  NOTE: k3={dist[4]:.4f} in {json_path} is dropped (Pose2Sim stores 4 coefficients).")
    return K, dist[:4]


DICT_NAMES = ["DICT_4X4_50", "DICT_4X4_100", "DICT_4X4_250", "DICT_4X4_1000",
              "DICT_5X5_50", "DICT_5X5_100", "DICT_5X5_250", "DICT_5X5_1000",
              "DICT_6X6_50", "DICT_6X6_100", "DICT_6X6_250", "DICT_6X6_1000",
              "DICT_7X7_250", "DICT_ARUCO_ORIGINAL"]


def _marker_detector(dic):
    ar = cv2.aruco
    if hasattr(ar, "ArucoDetector"):
        det = ar.ArucoDetector(dic, ar.DetectorParameters())
        return lambda g: det.detectMarkers(g)
    return lambda g: ar.detectMarkers(g, dic)


def _make_board(dict_name, legacy=False):
    ar = cv2.aruco
    dic = ar.getPredefinedDictionary(getattr(ar, dict_name))
    if hasattr(ar, "CharucoBoard_create"):
        board = ar.CharucoBoard_create(SQUARES_X, SQUARES_Y, SQUARE_LENGTH_M, MARKER_LENGTH_M, dic)
    else:
        board = ar.CharucoBoard((SQUARES_X, SQUARES_Y), SQUARE_LENGTH_M, MARKER_LENGTH_M, dic)
        if hasattr(board, "setLegacyPattern"):
            board.setLegacyPattern(legacy)
    return board, dic


def _charuco_corners(gray, board, dic, K, dist4):
    ar = cv2.aruco
    if hasattr(ar, "CharucoDetector"):
        c, i, _, _ = ar.CharucoDetector(board).detectBoard(gray)
        return (None, None) if i is None else (i.flatten(), c.reshape(-1, 2))
    mc, mi, _ = _marker_detector(dic)(gray)
    if mi is None or len(mi) == 0:
        return None, None
    _, c, i = ar.interpolateCornersCharuco(mc, mi, gray, board, K, dist4)
    return (None, None) if i is None else (i.flatten(), c.reshape(-1, 2))


def _det_params():
    """Detector settings for SMALL markers (the board is only ~300 px wide in a 4K frame)."""
    ar = cv2.aruco
    p = ar.DetectorParameters()
    p.adaptiveThreshWinSizeMax = 63
    p.minMarkerPerimeterRate = 0.005
    p.cornerRefinementMethod = ar.CORNER_REFINE_SUBPIX
    return p


def _detect_markers_tuned(g, dic):
    ar = cv2.aruco
    prm = _det_params()
    if hasattr(ar, "ArucoDetector"):
        c, i, _ = ar.ArucoDetector(dic, prm).detectMarkers(g)
    else:
        c, i, _ = ar.detectMarkers(g, dic, parameters=prm)
    return c, i


def _seed_roi(g, dic):
    """Find the board region: detect the few markers visible at full size / 2x, keep the
    biggest cluster, return (x0, y0, x1, y1, marker_side_px) in photo pixels, or None."""
    for sc in (1, 2):
        im = cv2.resize(g, None, fx=sc, fy=sc, interpolation=cv2.INTER_CUBIC) if sc > 1 else g
        c, i = _detect_markers_tuned(im, dic)
        if i is None or len(i) < 3:
            continue
        pts = np.array([m.reshape(4, 2) for m in c]) / sc          # (n,4,2)
        ctr = pts.mean(1)
        side = float(np.median(np.linalg.norm(pts[:, 0] - pts[:, 1], axis=1)))
        med = np.median(ctr, axis=0)
        keep = np.linalg.norm(ctr - med, axis=1) < 15 * side
        if keep.sum() < 3:
            continue
        P = pts[keep].reshape(-1, 2)
        x0, y0 = P.min(0)
        x1, y1 = P.max(0)
        pad = 0.6 * max(x1 - x0, y1 - y0)
        h, w = g.shape
        return (int(max(0, x0 - pad)), int(max(0, y0 - pad)),
                int(min(w, x1 + pad)), int(min(h, y1 + pad)), side)
    return None


def _charuco_in_roi(g, roi, side, board, dic, K, dist4):
    """Detect the ChArUco corners inside an upscaled crop; return corners in photo pixels."""
    x0, y0, x1, y1 = roi[:4]
    crop = g[y0:y1, x0:x1]
    scale = float(np.clip(70.0 / max(side, 1.0), 1.0, 6.0)) if side else 4.0
    big = cv2.resize(crop, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
    ar = cv2.aruco
    if hasattr(ar, "CharucoDetector"):
        cd = ar.CharucoDetector(board, ar.CharucoParameters(), _det_params())
        c, i, _, _ = cd.detectBoard(big)
        if i is None:
            return None, None
        ids, c2d = i.flatten(), c.reshape(-1, 2)
    else:
        mc, mi = _detect_markers_tuned(big, dic)
        if mi is None or len(mi) == 0:
            return None, None
        _, c, i = ar.interpolateCornersCharuco(mc, mi, big, board)
        if i is None:
            return None, None
        ids, c2d = i.flatten(), c.reshape(-1, 2)
    return ids, c2d / scale + np.array([x0, y0], dtype=np.float64)


def _find_board(gray, K, dist4, name, manual_roi=None):
    """Locate the ChArUco board in a photo where it is small, then detect its corners
    in an upscaled crop. Falls back to other dictionaries / the legacy pattern."""
    names = ["DICT_4X4_250"] + [n for n in DICT_NAMES if n != "DICT_4X4_250"]
    seen = {}
    for dn in names:
        if not hasattr(cv2.aruco, dn):
            continue
        for legacy in (False, True):
            if legacy and hasattr(cv2.aruco, "CharucoBoard_create"):
                continue
            board, dic = _make_board(dn, legacy)
            roi = (tuple(manual_roi) + (0,)) if manual_roi else _seed_roi(gray, dic)
            if roi is None:
                seen[dn] = 0
                continue
            seen[dn] = 1
            ids, c2d = _charuco_in_roi(gray, roi, roi[4], board, dic, K, dist4)
            if ids is not None and len(ids) >= 6:
                if dn != "DICT_4X4_250" or legacy:
                    print(f"  {name}: board found with {dn}, legacy_pattern={legacy} "
                          f"(not your configured setting)")
                _log(f"  {name}: board region x={roi[0]}..{roi[2]}, y={roi[1]}..{roi[3]}")
                return board, ids, c2d, gray
        if manual_roi is not None:
            break
    print(f"  {name}: dictionaries where a marker cluster was found: "
          f"{[k for k, v in seen.items() if v]}")
    return None, None, None, None


def _pose_from_photo(img_path, json_path, name):
    img = cv2.imread(img_path)
    if img is None:
        raise FileNotFoundError(f"Cannot read ChArUco photo for {name}: {img_path}")
    h, w = img.shape[:2]
    _log(f"  {name}: photo is {w}x{h}")
    K, dist4 = _load_intrinsics(json_path, w, h)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    board, ids, c2d, _ = _find_board(gray, K, dist4, name, BOARD_ROI.get(name))
    dbg = f"calib_debug_{name}.jpg"
    if ids is None:
        cv2.imwrite(dbg, cv2.resize(img, (w // 3, h // 3)))
        raise RuntimeError(
            f"{name}: ChArUco board not found in {img_path}.\n"
            f"  Look at {dbg}: is the whole board sharp, flat, un-glared and large enough "
            f"(each marker >= ~25 px)? Also check SQUARES_X/Y={SQUARES_X}x{SQUARES_Y} "
            f"and that those are SQUARES (not markers) across x down.")
    obj = _board_corner_xyz(board)[ids]
    ok, rvec, tvec = cv2.solvePnP(obj, c2d.reshape(-1, 1, 2), K, dist4, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RuntimeError(f"{name}: solvePnP failed")
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, dist4)
    err = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - c2d) ** 2, axis=1))))
    C = (-cv2.Rodrigues(rvec)[0].T @ tvec).flatten()
    vis = img.copy()
    for p in c2d:
        cv2.circle(vis, (int(p[0]), int(p[1])), 5, (0, 255, 0), -1)
    cv2.imwrite(dbg, cv2.resize(vis, (w // 3, h // 3)))
    _log(f"  {name}: {len(ids)} corners, reprojection RMS = {err:.2f} px, "
         f"camera-to-board distance = {np.linalg.norm(C):.2f} m  (debug image: {dbg})")
    if err > 3:
        print(f"  WARNING: {name} reprojection error is high; the pose may be unreliable.")
    return dict(K=K, dist=dist4, rvec=rvec.flatten(), tvec=tvec.flatten(), size=[w, h], err=err, C=C)


def _board_corner_xyz(board):
    pts = board.getChessboardCorners() if hasattr(board, "getChessboardCorners") else board.chessboardCorners
    return np.asarray(pts, dtype=np.float64).reshape(-1, 3)


def calibrate_native():
    """Build Calibration/Calib.toml from the JSON intrinsics + ChArUco photos and
    return the two camera centres (same world frame as the Pose2Sim TRC)."""
    _log(f"  Board dimensions used for the metric scale: squares {SQUARES_X}x{SQUARES_Y}, "
         f"square {SQUARE_LENGTH_M * 1000:.1f} mm, marker {MARKER_LENGTH_M * 1000:.1f} mm "
         f"-> measure the printed board and confirm these numbers.")
    # Intrinsics + image size per camera (size taken from the first board photo)
    cams = {}
    for name, jpath in (("Cam1", CALIB_CAM1_JSON), ("Cam2", CALIB_CAM2_JSON)):
        img0 = cv2.imread(EXTRINSIC_SETS[0][name])
        if img0 is None:
            raise FileNotFoundError(f"Cannot read ChArUco photo for {name}: {EXTRINSIC_SETS[0][name]}")
        h, w = img0.shape[:2]
        _log(f"  {name}: photo is {w}x{h}, {len(EXTRINSIC_SETS)} board position(s)")
        K, dist4 = _load_intrinsics(jpath, w, h)
        cams[name] = dict(K=K, dist=dist4, size=[w, h])

    # Board + detector (tuned for small markers), then joint multi-set extrinsics
    board, _ = _make_board("DICT_4X4_250")
    detector = cv2.aruco.CharucoDetector(board, cv2.aruco.CharucoParameters(), _det_params())
    calib = calibrate_multiset(
        EXTRINSIC_SETS,
        {n: (c["K"], c["dist"]) for n, c in cams.items()},
        board, detector,
    )
    for name in cams:
        rvec, tvec, _C = calib[name]
        cams[name]["rvec"] = np.asarray(rvec, dtype=np.float64).flatten()
        cams[name]["tvec"] = np.asarray(tvec, dtype=np.float64).flatten()

    def fl(a):
        return "[" + ", ".join(repr(float(x)) for x in a) + "]"

    lines = []
    for name, c in cams.items():
        K = c["K"]
        lines += [
            f"[{name}]",
            f'name = "{name}"',
            f"size = [ {float(c['size'][0])}, {float(c['size'][1])},]",
            "matrix = [ " + ", ".join(fl(r) for r in K) + ",]",
            "distortions = " + fl(c["dist"]),
            "rotation = " + fl(c["rvec"]),
            "translation = " + fl(c["tvec"]),
            "fisheye = false",
            "",
        ]
    lines += ["[metadata]", "adjusted = false", "error = 0.0", ""]

    # Remove calib-2d left over from the previous attempt (an empty/odd 'calib*' folder
    # could be picked up by Pose2Sim instead of 'Calibration').
    if Path("calib-2d").exists():
        shutil.rmtree("calib-2d")
    os.makedirs(CALIB_DIR, exist_ok=True)
    for old in Path(CALIB_DIR).glob("*.toml"):
        old.unlink()
    toml_path = Path(CALIB_DIR) / "Calib.toml"
    toml_path.write_text("\n".join(lines))

    # read back to make sure the file parses and the centres match
    C1, C2 = _centres_from_toml(toml_path)
    sep = np.linalg.norm(C1 - C2)
    print(f"  wrote {toml_path}; distance between the two cameras = {sep:.2f} m")
    return C1, C2


def _centres_from_toml(toml_path):
    """Camera centres (board frame) from a Pose2Sim Calib.toml."""
    import toml
    data = toml.load(toml_path)
    out = []
    for name in ("Cam1", "Cam2"):
        R, _ = cv2.Rodrigues(np.array(data[name]["rotation"], dtype=np.float64))
        out.append((-R.T @ np.array(data[name]["translation"], dtype=np.float64)).flatten())
    return out[0], out[1]


def _file_sha1(path):
    h = hashlib.sha1()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _calib_fingerprint():
    """Hash of everything the calibration depends on, or None if a file cannot be read
    (then calibrate_native() runs and reports the problem itself)."""
    try:
        import multiset_extrinsics
        parts = {
            "version": CALIB_CACHE_VERSION,
            "board": [SQUARES_X, SQUARES_Y, SQUARE_LENGTH_M, MARKER_LENGTH_M],
            "intrinsics": [_file_sha1(CALIB_CAM1_JSON), _file_sha1(CALIB_CAM2_JSON)],
            "images": [[_file_sha1(s_["Cam1"]), _file_sha1(s_["Cam2"])] for s_ in EXTRINSIC_SETS],
            "solver": _file_sha1(multiset_extrinsics.__file__),
        }
        return hashlib.sha1(json.dumps(parts, sort_keys=True).encode()).hexdigest()
    except Exception:
        return None


def get_calibration():
    """calibrate_native(), unless Calib.toml was already built from exactly the same inputs."""
    fp = _calib_fingerprint() if REUSE_CALIBRATION_IF_UNCHANGED else None
    toml_path = Path(CALIB_DIR) / "Calib.toml"
    cache = Path(CALIB_CACHE_FILE)
    if fp and toml_path.exists() and cache.exists():
        try:
            if json.loads(cache.read_text()).get("fingerprint") == fp:
                if Path("calib-2d").exists():          # same cleanup as calibrate_native()
                    shutil.rmtree("calib-2d")
                C1, C2 = _centres_from_toml(toml_path)
                print(f"  inputs unchanged since the last run: reusing {toml_path} "
                      f"(distance between the two cameras = {np.linalg.norm(C1 - C2):.2f} m)")
                return C1, C2
        except Exception:
            pass                                        # unreadable cache: just recalibrate
    C1, C2 = calibrate_native()
    if fp:
        try:
            cache.write_text(json.dumps({"fingerprint": fp}))
        except OSError:
            pass
    return C1, C2


# ==============================================================================
# KEEP ONLY THE SUBJECT (PERSON 0) IN EACH CAMERA
# ==============================================================================
# NEW: the backup copy of every pose json (thousands of small files) is only useful when you want
# to look at the other people the pose model found. Off by default.
KEEP_POSE_BACKUP = False


def keep_only_person(cam_name, person_index, backup_root="pose_all_people_backup"):
    """Rewrite the pose jsons of `cam_name` so that only people[person_index] remains.
    Files that already hold just that person (or nobody) are left untouched, so with one person
    in view nothing is rewritten. With KEEP_POSE_BACKUP the originals are copied to `backup_root`."""
    cam_dir = next((p for p in sorted(Path("pose").iterdir())
                    if p.is_dir() and cam_name in p.name and "json" in p.name), None)
    if cam_dir is None:
        raise FileNotFoundError(f"No pose json folder for {cam_name}")
    if KEEP_POSE_BACKUP:
        backup_dir = Path(backup_root) / cam_dir.name
        if backup_dir.exists():
            shutil.rmtree(backup_dir)
        backup_dir.parent.mkdir(exist_ok=True)
        shutil.copytree(cam_dir, backup_dir)

    def _one(jf):
        """-> (kept, missing, rewritten) for one file. Files with 0 or 1 person are only counted
        (a quick text search, no json parsing) and never rewritten."""
        raw = jf.read_bytes()
        n_people = raw.count(b'"pose_keypoints_2d"')
        if n_people <= 1 and person_index == 0:
            return (1, 0, 0) if n_people == 1 else (0, 1, 0)
        data = json.loads(raw)
        people = data.get("people", [])
        if person_index < len(people):
            res = (1, 0, 1)
            if len(people) == 1:
                return (1, 0, 0)
            data["people"] = [people[person_index]]
        else:
            if not people:
                return (0, 1, 0)
            res = (0, 1, 1)
            data["people"] = []
        jf.write_text(json.dumps(data))
        return res

    # NEW: files are handled in parallel threads; on Windows the time is mostly file-open overhead
    # (antivirus scanning), not CPU, so threads help a lot.
    from concurrent.futures import ThreadPoolExecutor
    with ThreadPoolExecutor(max_workers=16) as ex:
        res = list(ex.map(_one, sorted(cam_dir.glob("*.json"))))
    kept, missing, rewritten = (sum(r[i] for r in res) for i in range(3))
    _log(f"{cam_name}: {rewritten} pose json files rewritten")
    # Only worth a line when the subject was lost in some frames
    if missing or VERBOSE:
        print(f"{cam_name}: kept person {person_index} in {kept} frames, not found in {missing} frames")


# ==============================================================================
# READ THE FILTERED TRC
# ==============================================================================
def read_trc(trc_file):
    """Returns frames, time, markers. Marker positions are reordered with [2, 0, 1] from the
    TRC's own axis order into the calibration (board) frame, i.e. the same frame as the
    camera centres from Calib.toml. Units are whatever the TRC header says (metres here)."""
    with open(trc_file) as f:
        lines = f.read().splitlines()

    hi = next(i for i, l in enumerate(lines) if l.startswith("Frame#\tTime"))

    # Check units from the header (line 3 holds the values, line 2 the names)
    units = "m"
    try:
        names_line = lines[hi - 2].split("\t")
        values_line = lines[hi - 1].split("\t")
        units = values_line[names_line.index("Units")].strip()
    except (ValueError, IndexError):
        pass
    scale = 0.001 if units.lower() == "mm" else 1.0
    if units.lower() not in ("m", "mm"):
        print(f"WARNING: unexpected TRC units '{units}', assuming metres.")

    header = lines[hi].split("\t")[2:]
    names = [header[i].strip() for i in range(0, len(header), 3)]
    df = pd.read_csv(trc_file, sep="\t", skiprows=hi + 2, header=None)
    frames = pd.to_numeric(df.iloc[:, 0], errors="coerce").to_numpy(float)
    df, frames = df[np.isfinite(frames)], frames[np.isfinite(frames)]
    time = pd.to_numeric(df.iloc[:, 1], errors="coerce").to_numpy(float)

    markers = {}
    for k, name in enumerate(names):
        if name:
            xyz = np.array(df.iloc[:, 2 + 3 * k: 5 + 3 * k].apply(pd.to_numeric, errors="coerce"),
                           dtype=float)
            xyz[np.linalg.norm(np.nan_to_num(xyz), axis=1) < 1e-8] = np.nan
            markers[name] = xyz[:, [2, 0, 1]] * scale   # TRC (X,Y,Z) -> board frame (Z,X,Y)
    return frames, time, markers


def fill_gaps(xyz):
    """Linear interpolation over NaN gaps. If a marker has almost no valid data,
    returns an all-NaN array instead of raising, so one bad marker doesn't abort the run."""
    xyz = xyz.copy()
    t = np.arange(len(xyz))
    for k in range(3):
        ok = np.isfinite(xyz[:, k])
        if ok.sum() < 2:
            return np.full_like(xyz, np.nan)
        xyz[:, k] = np.interp(t, t[ok], xyz[ok, k])
    return xyz


def frozen_mask(xyz, win=FROZEN_WINDOW, tol=FROZEN_TOL_M):
    """True where a marker is (nearly) not moving over a +/- win frame window,
    i.e. a held / filled value rather than real motion."""
    n = len(xyz)
    mask = np.zeros(n, dtype=bool)
    for i in range(n):
        seg = xyz[max(0, i - win): min(n, i + win + 1)]
        mask[i] = np.all(np.ptp(seg, axis=0) < tol)
    return mask


# ==============================================================================
# BODY AXES AND JOINT ANGLES
# ==============================================================================
JOINT_COLUMNS = ["R_Hip_Flexion_deg", "L_Hip_Flexion_deg",
                 "R_Knee_Flexion_deg", "L_Knee_Flexion_deg",
                 "R_Ankle_Dorsiflexion_deg", "L_Ankle_Dorsiflexion_deg"]


def _unit(v):
    n = np.linalg.norm(v)
    return v / n if n > 0 else v


def body_axes(mk, fwd):
    """Return (up, lat). up: from the ankles to the neck, made perpendicular to fwd.
    lat: towards the subject's right (from the left hip to the right hip), perpendicular
    to fwd and up. Either is None if the needed markers are unusable."""
    try:
        neck = fill_gaps(mk["Neck"])
        ankles = fill_gaps(0.5 * (mk["RAnkle"] + mk["LAnkle"]))
        up = np.nanmean(neck - ankles, axis=0)
        if np.isnan(up).any():
            return None, None
        up = _unit(up - (up @ fwd) * fwd)
    except KeyError:
        return None, None
    lat = np.nanmean(mk["RHip"] - mk["LHip"], axis=0)
    if np.isnan(lat).any():
        return up, None
    lat = lat - (lat @ fwd) * fwd - (lat @ up) * up
    return up, _unit(lat)


def _sag(v, fwd, up):
    """Components of vectors v (n,3) in the sagittal plane: (forward, up)."""
    return v @ fwd, v @ up


def joint_angles(mk, pelvis, fwd, up):
    """Sagittal-plane joint angles in degrees, per frame.
      Hip flexion        : + = thigh in front of the trunk
      Knee flexion       : + = flexed (0 = straight leg)
      Ankle dorsiflexion : + = toes up relative to the 90 deg neutral position
      Trunk lean         : + = leaning forward
    The vectors are projected on the plane spanned by the walking direction and up,
    so angles are in the subject's sagittal plane whatever the camera positions."""
    out = {}
    neck = fill_gaps(mk["Neck"])
    f, u = _sag(neck - pelvis, fwd, up)
    trunk = np.degrees(np.arctan2(f, u))
    out["Trunk_Lean_deg"] = trunk
    for s in "RL":
        hip, knee, ankle = (fill_gaps(mk[f"{s}{j}"]) for j in ("Hip", "Knee", "Ankle"))
        heel, toe = fill_gaps(mk[f"{s}Heel"]), fill_gaps(mk[f"{s}BigToe"])
        tf, tu = _sag(knee - hip, fwd, up)              # thigh (hip -> knee)
        sf, su = _sag(ankle - knee, fwd, up)            # shank (knee -> ankle)
        thigh_ang = np.arctan2(tf, -tu)                 # from straight down, + knee in front
        shank_ang = np.arctan2(sf, -su)
        out[f"{s}_Hip_Flexion_deg"] = np.degrees(thigh_ang) + trunk
        out[f"{s}_Knee_Flexion_deg"] = np.degrees(thigh_ang - shank_ang)
        # ankle: angle between the shank (ankle -> knee, pointing up) and the foot (heel -> toe)
        ff, fu = _sag(toe - heel, fwd, up)
        ks_f, ks_u = -sf, -su
        phi = np.arctan2(ks_f * fu - ks_u * ff, ks_f * ff + ks_u * fu)   # signed, -90 deg = neutral
        ankle_deg = (np.degrees(phi) + 90.0 + 180.0) % 360.0 - 180.0       # wrap to -180..180
        # Foot markers are the noisiest: drop frames where the heel-toe vector collapses or
        # stretches (marker glitch), judged against this foot's median length.
        flen = np.hypot(ff, fu)
        med = np.nanmedian(flen)
        ankle_deg[(flen < 0.6 * med) | (flen > 1.5 * med)] = np.nan
        # also drop isolated spikes (> 30 deg away from the local median)
        loc = pd.Series(ankle_deg).rolling(7, center=True, min_periods=3).median().to_numpy()
        ankle_deg[np.abs(ankle_deg - loc) > 30] = np.nan
        out[f"{s}_Ankle_Dorsiflexion_deg"] = ankle_deg
    return out


def foot_rotation(mk, fwd, lat):
    """Foot progression angle per frame, degrees: heel->toe vector projected on the walking
    plane, angle from the walking direction. + = toes pointing outward (away from the midline)
    for both feet. lat points to the subject's right."""
    out = {}
    for s, sign in (("R", 1.0), ("L", -1.0)):
        v = fill_gaps(mk[f"{s}BigToe"]) - fill_gaps(mk[f"{s}Heel"])
        f, l = v @ fwd, sign * (v @ lat)
        ang = np.degrees(np.arctan2(l, f))
        length = np.hypot(f, l)
        with np.errstate(all="ignore"):
            ang[length < 0.5 * np.nanmedian(length)] = np.nan     # foot pointing up / down: undefined
        out[f"{s}_Foot_Rotation_deg"] = ang
    return out


# ==============================================================================
# SCALE SANITY CHECK
# ==============================================================================
def scale_check(mk, up):
    """Rough check of the metric scale: head-top-to-floor height from the TRC against the
    subject's real height. If the ratio is far from ~0.95-1.0, SQUARE_LENGTH_M / MARKER_LENGTH_M
    (the only source of metric scale) probably do not match the printed board."""
    try:
        head = fill_gaps(mk["Head"]) @ up
        feet = np.concatenate([fill_gaps(mk[k]) @ up for k in ("RHeel", "LHeel", "RBigToe", "LBigToe")])
        floor = np.nanpercentile(feet, 2)
        h = float(np.nanmedian(head - floor))
    except KeyError:
        print("Scale check skipped: Head / foot markers missing.")
        return
    ratio = h / SUBJECT_HEIGHT_M
    print(f"Scale check: head-top to floor in the 3D data = {h:.3f} m "
          f"({100 * ratio:.1f} % of SUBJECT_HEIGHT_M = {SUBJECT_HEIGHT_M} m; "
          f"expect about 93-100 % when walking, keypoints are not exact)")
    if not 0.90 <= ratio <= 1.03:
        print(f"  WARNING: ratio {ratio:.2f} is outside 0.90-1.03. Re-measure the ChArUco board "
              f"(SQUARE_LENGTH_M={SQUARE_LENGTH_M}, MARKER_LENGTH_M={MARKER_LENGTH_M}); "
              f"a wrong square size scales every length and the walking speed.")


# ==============================================================================
# GAIT CYCLES: toe-off, stance / swing, support phases, per-stride table, mean curves
# ==============================================================================
CURVE_JOINTS = [("Hip", "Hip_Flexion_deg"), ("Knee", "Knee_Flexion_deg"),
                ("Ankle", "Ankle_Dorsiflexion_deg")]


def _nanfn(fn, v):
    v = np.asarray(v, float)
    return float(fn(v)) if np.isfinite(v).any() else np.nan


def analyse_cycles(out, mk, time, events, steps, pelvis, fwd, fs, up=None):
    """Fills the cycle columns of `out` and returns (strides DataFrame, curves DataFrame).
    Heel strikes = `events` (as before). Toe-off = most backward toe position relative to the
    pelvis inside the stride (the treadmill version of the Zeni et al. 2008 rule), moved back to
    the start of the toe lift when TOE_OFF_METHOD == "toe_lift".
    steps: (start frame, end frame, length, time, width) per step; step j lands at events[j+1].
    Strides whose duration / length are far from the median are rejected (see STRIDE_*_TOL)."""
    n = len(out)
    toe_rel, toe_v = {}, {}
    for s in "RL":
        toe = fill_gaps(mk[f"{s}BigToe"])
        if np.isnan(toe).any():
            toe = fill_gaps(mk[f"{s}Ankle"])
        toe_rel[s] = (toe - pelvis) @ fwd
        toe_v[s] = np.gradient(toe @ up, 1.0 / fs) if up is not None else None

    # one toe-off per stride (events k -> k+2 are the same foot)
    ne = len(events)
    to_of = {}
    lift_shifts = []
    for k in range(ne - 2):
        (i0, s), (i1, _) = events[k], events[k + 2]
        dur = i1 - i0
        lo, hi = i0 + int(TOE_OFF_WINDOW[0] * dur), i0 + int(TOE_OFF_WINDOW[1] * dur)
        seg = toe_rel[s][lo:hi + 1]
        if len(seg) < 3 or not np.isfinite(seg).all():
            continue
        j = int(np.argmin(seg))
        if 0 < j < len(seg) - 1:                    # a real trough, not the edge of the window
            t_abs = lo + j
            if TOE_OFF_METHOD == "toe_lift" and toe_v[s] is not None:
                a = max(i0 + 1, t_abs - TOE_LIFT_BACK_FRAMES)
                cand = [t for t in range(a, t_abs + 1)
                        if np.isfinite(toe_v[s][t]) and toe_v[s][t] > TOE_LIFT_SPEED]
                if cand:
                    lift_shifts.append(cand[0] - t_abs)
                    t_abs = cand[0]
            to_of[k] = t_abs
    if lift_shifts:
        _log(f"Toe-offs moved to the start of the toe lift (vs rearmost toe): "
             f"{np.mean(lift_shifts):+.1f} +- {np.std(lift_shifts):.1f} frames "
             f"({len(lift_shifts)} of {len(to_of)} strides)")
    for k, i in to_of.items():
        out.loc[i, "Toe_Off"] = events[k][1]

    # reference values for the outlier rejection (median over ALL candidate strides)
    durs = [time[events[k + 2][0]] - time[events[k][0]] for k in range(ne - 2)]
    lens = [steps[k][2] + steps[k + 1][2] if k + 1 < len(steps) else np.nan for k in range(ne - 2)]
    med_dur = float(np.nanmedian(durs)) if len(durs) else np.nan
    med_len = float(np.nanmedian(lens)) if np.isfinite(lens).any() else np.nan
    n_rejected = 0

    rows, count = [], {"R": 0, "L": 0}
    for k in range(ne - 2):
        (i0, s), (ic, _), (i1, _) = events[k], events[k + 1], events[k + 2]
        dur = time[i1] - time[i0]
        if not (CYCLE_MIN_S <= dur <= CYCLE_MAX_S):
            continue
        if (abs(dur - med_dur) > STRIDE_TIME_TOL_S or
                (np.isfinite(lens[k]) and np.isfinite(med_len) and abs(lens[k] - med_len) > STRIDE_LEN_TOL_M)):
            n_rejected += 1
            _log(f"  stride rejected as outlier: {s} start frame {i0}, time {dur:.2f} s (median {med_dur:.2f}), "
                 f"length {lens[k]:.2f} m (median {med_len:.2f})")
            continue
        count[s] += 1
        out.loc[i0:i1 - 1, f"{s}_Stride_Number"] = count[s]
        out.loc[i0:i1 - 1, f"{s}_Gait_Cycle_pct"] = 100.0 * (np.arange(i0, i1) - i0) / (i1 - i0)
        r = dict(Side=s, Stride_Number=count[s], Start_Frame=i0, Start_Time_s=time[i0],
                 Toe_Off_Frame=to_of.get(k, np.nan), End_Frame=i1, Stride_Time_s=dur)
        if k + 1 < len(steps):                      # the step that lands at the end of this stride
            r.update(Stride_Length_m=steps[k][2] + steps[k + 1][2],
                     Step_Length_m=steps[k + 1][2], Step_Time_s=steps[k + 1][3],
                     Step_Width_m=steps[k + 1][4])
            r["Walking_Speed_m_s"] = r["Stride_Length_m"] / dur
            r["Walking_Speed_km_h"] = r["Walking_Speed_m_s"] * 3.6
        r["Cadence_steps_min"] = 120.0 / dur
        if k in to_of:
            t0 = to_of[k]
            r["Stance_pct"] = 100.0 * (time[t0] - time[i0]) / dur
            r["Swing_pct"] = 100.0 - r["Stance_pct"]
            out.loc[i0:t0 - 1, f"{s}_Stance"] = 1
            out.loc[t0:i1 - 1, f"{s}_Stance"] = 0
            r["Terminal_DS_pct"] = 100.0 * (time[t0] - time[ic]) / dur       # other foot down -> this toe-off
            if k - 1 in to_of:                                               # other foot's previous toe-off
                r["Initial_DS_pct"] = 100.0 * (time[to_of[k - 1]] - time[i0]) / dur
                r["Total_DS_pct"] = r["Initial_DS_pct"] + r["Terminal_DS_pct"]
                r["Single_Support_pct"] = r["Stance_pct"] - r["Total_DS_pct"]
            # foot rotation: median in mid-stance
            a, b = i0 + int(MIDSTANCE[0] * (t0 - i0)), i0 + int(MIDSTANCE[1] * (t0 - i0))
            r["Foot_Rotation_deg"] = _nanfn(np.nanmedian, out[f"{s}_Foot_Rotation_deg"].to_numpy()[a:b + 1])
        # peak joint angles over the stride (the report's range-of-motion rows)
        seg = lambda c: out[f"{s}_{c}"].to_numpy(float)[i0:i1 + 1]
        r["Hip_Max_Flexion_deg"] = _nanfn(np.nanmax, seg("Hip_Flexion_deg"))
        r["Hip_Max_Extension_deg"] = -_nanfn(np.nanmin, seg("Hip_Flexion_deg"))
        r["Knee_Max_Flexion_deg"] = _nanfn(np.nanmax, seg("Knee_Flexion_deg"))
        r["Knee_Min_Flexion_deg"] = _nanfn(np.nanmin, seg("Knee_Flexion_deg"))
        r["Ankle_Max_Dorsiflexion_deg"] = _nanfn(np.nanmax, seg("Ankle_Dorsiflexion_deg"))
        r["Ankle_Max_Plantarflexion_deg"] = -_nanfn(np.nanmin, seg("Ankle_Dorsiflexion_deg"))
        rows.append(r)
    strides = pd.DataFrame(rows)
    print(f"Strides kept: R {count['R']}, L {count['L']}; rejected as outliers: {n_rejected}")

    # double support per frame
    rs, ls = out["R_Stance"], out["L_Stance"]
    both = rs.notna() & ls.notna()
    out.loc[both, "Double_Support"] = ((rs[both] == 1) & (ls[both] == 1)).astype(int)

    # joint angle curves, every valid stride resampled to 0..100 % of the cycle
    grid = np.linspace(0, 100, 101)
    curves = pd.DataFrame({"Cycle_pct": grid})
    for s in "RL":
        for jname, col in CURVE_JOINTS:
            stack = []
            for _, r in strides[strides.Side == s].iterrows():
                i0, i1 = int(r.Start_Frame), int(r.End_Frame)
                y = out[f"{s}_{col}"].to_numpy(float)[i0:i1 + 1]
                x = 100.0 * np.arange(len(y)) / (len(y) - 1)
                ok = np.isfinite(y)
                if ok.mean() >= 0.7 and ok.sum() >= 5:
                    stack.append(np.interp(grid, x[ok], y[ok]))
            if stack:
                st = np.array(stack)
                curves[f"{s}_{jname}_mean_deg"] = st.mean(axis=0)
                curves[f"{s}_{jname}_sd_deg"] = st.std(axis=0)
                curves[f"{s}_{jname}_n_strides"] = len(st)
    return strides, curves


# (report row, unit, column in the strides table)
REPORT_ROWS = [
    ("Cadence", "steps/min", "Cadence_steps_min"),
    ("Step Time", "s", "Step_Time_s"),
    ("Stride Time", "s", "Stride_Time_s"),
    ("Stance Phase", "% of cycle", "Stance_pct"),
    ("Swing Phase", "% of cycle", "Swing_pct"),
    ("Initial Double Support", "% of cycle", "Initial_DS_pct"),
    ("Terminal Double Support", "% of cycle", "Terminal_DS_pct"),
    ("Single Support", "% of cycle", "Single_Support_pct"),
    ("Step Length", "m", "Step_Length_m"),
    ("Stride Length", "m", "Stride_Length_m"),
    ("Step Width", "m", "Step_Width_m"),
    ("Foot Rotation Angle (+ = outward)", "deg", "Foot_Rotation_deg"),
    ("Walking Velocity", "km/h", "Walking_Speed_km_h"),
    ("Hip Flexion (peak)", "deg", "Hip_Max_Flexion_deg"),
    ("Hip Extension (peak)", "deg", "Hip_Max_Extension_deg"),
    ("Knee Flexion (peak)", "deg", "Knee_Max_Flexion_deg"),
    ("Knee Extension (min flexion; <0 = hyperextension)", "deg", "Knee_Min_Flexion_deg"),
    ("Ankle Dorsiflexion (peak)", "deg", "Ankle_Max_Dorsiflexion_deg"),
    ("Ankle Plantarflexion (peak)", "deg", "Ankle_Max_Plantarflexion_deg"),
]


def report_summary(strides):
    rows = []
    for label, unit, col in REPORT_ROWS:
        if col not in strides:
            continue
        d = {"Parameter": label, "Unit": unit}
        for key, sub in (("Left", strides[strides.Side == "L"][col]),
                         ("Right", strides[strides.Side == "R"][col]),
                         ("Overall", strides[col])):
            v = sub.dropna()
            d[f"{key}_mean"] = v.mean() if len(v) else np.nan
            d[f"{key}_sd"] = v.std() if len(v) > 1 else np.nan
            d[f"{key}_n"] = len(v)
        rows.append(d)
    return pd.DataFrame(rows)


def final_summary(kp_summ, os_summ):
    """Report table to use: every row from the keypoint summary, except the hip / knee / ankle
    rows that OpenSim also provides, which come from OpenSim. 'Source' says which."""
    kp = kp_summ.copy()
    kp["Source"] = "keypoints"
    os_ = os_summ.copy()
    os_["Source"] = "OpenSim"
    fin = pd.concat([kp[~kp.Parameter.isin(os_.Parameter)], os_], ignore_index=True)
    order = {lbl: i for i, (lbl, _, _) in enumerate(REPORT_ROWS)}
    fin["_o"] = fin.Parameter.map(order)
    return fin.sort_values("_o").drop(columns="_o").reset_index(drop=True)


# ==============================================================================
# HEEL STRIKE FROM THE HEEL MARKER
# ==============================================================================
def refine_heel_strikes(events, mk, up, fs, n):
    """Move every heel strike (frame, side) to the frame of peak downward vertical velocity of that
    foot's heel marker, searched in HEEL_STRIKE_SEARCH frames around the ankle-peak estimate.
    If HEEL_CONTACT_REFINE, it is then moved on to the first frame where the heel has (almost)
    stopped descending (= contact; the velocity peak itself is just before touch-down).
    Events whose heel never descends fast enough keep their old frame."""
    lo, hi = HEEL_STRIKE_SEARCH
    heel_v = {s: np.gradient(fill_gaps(mk[f"{s}Heel"]) @ up, 1.0 / fs) for s in "RL"}
    new, shifts, contact_shifts = [], {"R": [], "L": []}, []
    for i, s in events:
        a, b = max(1, i + lo), min(n - 2, i + hi)
        seg = heel_v[s][a:b + 1]
        if len(seg) < 3 or not np.isfinite(seg).all() or seg.min() > -HEEL_STRIKE_MIN_DOWN_SPEED:
            new.append((i, s))
            continue
        j = int(a + np.argmin(seg))
        if HEEL_CONTACT_REFINE:
            j0 = j
            for d in range(1, HEEL_CONTACT_MAX_FRAMES + 1):
                if j0 + d <= n - 2 and heel_v[s][j0 + d] > -HEEL_CONTACT_SPEED:
                    j = j0 + d
                    break
            contact_shifts.append(j - j0)
        shifts[s].append(j - i)
        new.append((j, s))
    new.sort()
    alt = []                                   # strictly alternating R/L and at least 0.2 s apart
    for e in new:
        if alt and (alt[-1][1] == e[1] or e[0] - alt[-1][0] < int(0.2 * fs)):
            continue
        alt.append(e)
    if VERBOSE:
        msg = ", ".join(f"{s}: {np.mean(v):+.1f} +- {np.std(v):.1f} frames" for s, v in shifts.items() if v)
        print(f"Heel strikes moved to the heel contact (vs ankle peak): {msg or 'none moved'}")
        if contact_shifts:
            print(f"  of which after the peak downward velocity: {np.mean(contact_shifts):+.1f} frames on average")
    return alt


# ==============================================================================
# CONFIG.TOML CHECK (prints only problems unless VERBOSE; never edits your file)
# ==============================================================================
def check_config():
    try:
        import toml
        cfg = toml.load("Config.toml")
    except Exception as e:
        print(f"NOTE: could not read Config.toml ({e}); settings not checked.")
        return

    def find(key):
        for sec, d in cfg.items():
            if isinstance(d, dict) and key in d:
                return sec, d[key]
        return None, None

    lines, problems = [], []
    for key, want in (("mode", None), ("det_frequency", None), ("participant_height", None),
                      ("participant_mass", None), ("use_augmentation", False)):
        sec, val = find(key)
        flag = ""
        if want is not None and val != want:
            flag = f"   <-- expected {want!r}"
            problems.append(f"  [{sec}] {key} = {val!r}{flag}")
        lines.append(f"  [{sec}] {key} = {val!r}{flag}")
    _, h = find("participant_height")
    if isinstance(h, (int, float)) and abs(h - SUBJECT_HEIGHT_M) > 0.005:
        note = f"  NOTE: participant_height ({h}) differs from SUBJECT_HEIGHT_M ({SUBJECT_HEIGHT_M})."
        lines.append(note)
        problems.append(note)
    # exports this script never reads: switching them off in Config.toml saves a little time
    for key in ("make_bvh", "make_c3d"):
        for sec, d in cfg.items():
            if isinstance(d, dict) and d.get(key) is True:
                problems.append(f"  [{sec}] {key} = true   <-- not used by this script; set to false to save time")
    shown = lines if VERBOSE else problems
    if shown:
        print("\n=== CONFIG.TOML CHECK ===")
        print("\n".join(shown))


# ==============================================================================
# OPENSIM KINEMATICS (rigid segments -> constant heel-to-toe length)
# ==============================================================================
def _quiet_opensim():
    """Lower OpenSim's own log level. OpenSim prints one '[info] Frame ...: total squared error
    ...' line per frame during inverse kinematics; at 'Warn' only warnings / errors remain."""
    try:
        import opensim
        opensim.Logger.setLevelString(OPENSIM_LOG_LEVEL)
        # Pose2Sim may set its own level after this call, so the level is also re-applied
        # right before every inverse-kinematics run (the per-frame lines come from that run).
        if not getattr(opensim.InverseKinematicsTool, "_quiet_patched", False):
            _orig_run = opensim.InverseKinematicsTool.run

            def _run_quiet(self, *a, **k):
                opensim.Logger.setLevelString(OPENSIM_LOG_LEVEL)
                return _orig_run(self, *a, **k)

            opensim.InverseKinematicsTool.run = _run_quiet
            opensim.InverseKinematicsTool._quiet_patched = True
    except Exception:
        pass            # OpenSim missing (handled later) or an old API: just keep the default



def level_trc(trc_file, fwd_board, up_board):
    """Rewrite a TRC so that X = walking direction, Y = up, Z = the subject's right, the floor is
    at Y = 0 and the pelvis starts near X = Z = 0 (the frame OpenSim expects). fwd_board / up_board
    are in the calibration (board) frame used by read_trc(); the TRC's own axes are the board axes
    permuted by [1, 2, 0]. Both frames are right-handed (checked: (fwd x up) points to the right hip)."""
    text = Path(trc_file).read_text().splitlines()
    hi = next(i for i, l in enumerate(text) if l.startswith("Frame#\tTime"))
    header, names = text[:hi + 2], [x.strip() for x in text[hi].split("\t")[2:] if x.strip()]
    df = pd.read_csv(trc_file, sep="\t", skiprows=hi + 2, header=None)
    df = df[np.isfinite(pd.to_numeric(df[0], errors="coerce"))]
    vals = df.iloc[:, 2:2 + 3 * len(names)].apply(pd.to_numeric, errors="coerce").to_numpy(float)
    P = vals.reshape(len(vals), len(names), 3)

    f = np.asarray(fwd_board, float)[[1, 2, 0]]
    f = f / np.linalg.norm(f)
    u = np.asarray(up_board, float)[[1, 2, 0]]
    u = u - (u @ f) * f
    u = u / np.linalg.norm(u)
    r = np.cross(f, u)                                   # subject's right
    Q = P @ np.column_stack([f, u, r])                   # components along (forward, up, right)

    idx = {n: k for k, n in enumerate(names)}
    pelvis = 0.5 * (Q[:, idx["RHip"]] + Q[:, idx["LHip"]])
    floor = np.nanpercentile(np.concatenate([Q[:, idx[k], 1] for k in ("RHeel", "LHeel", "RBigToe", "LBigToe")]), 2)
    Q[..., 0] -= np.nanmean(pelvis[:, 0])
    Q[..., 2] -= np.nanmean(pelvis[:, 2])
    Q[..., 1] -= floor

    rows = []
    for k in range(len(Q)):
        cells = [str(int(float(df.iloc[k, 0]))), str(df.iloc[k, 1])]
        cells += ["nan" if not np.isfinite(v) else f"{v:.6f}" for v in Q[k].reshape(-1)]
        rows.append("\t".join(cells))
    Path(trc_file).write_text("\n".join(header + rows) + "\n")


def run_opensim_kinematics(Pose2Sim, fwd_board, up_board):
    """Level every TRC in pose-3d, run Pose2Sim.kinematics, then restore the original TRC files."""
    trcs = sorted(Path("pose-3d").glob("*.trc"))
    if not trcs:
        raise FileNotFoundError("No TRC files in pose-3d.")
    bak = Path(LEVELED_BACKUP_DIR)
    if bak.exists():
        shutil.rmtree(bak)
    bak.mkdir()
    for t in trcs:
        shutil.copy2(t, bak / t.name)
    try:
        for t in trcs:
            level_trc(t, fwd_board, up_board)
        print("\n=== OPENSIM KINEMATICS (scaling + inverse kinematics) ===")
        _quiet_opensim()
        Pose2Sim.kinematics(".")
    finally:
        for t in trcs:
            shutil.copy2(bak / t.name, t)


def read_mot(mot_file):
    lines = Path(mot_file).read_text().splitlines()
    k = next(i for i, l in enumerate(lines) if l.strip().lower() == "endheader")
    cols = lines[k + 1].split()
    data = np.array([[float(x) for x in l.split()] for l in lines[k + 2:] if l.strip()])
    df = pd.DataFrame(data, columns=cols)
    if any("indegrees=no" in l.lower().replace(" ", "") for l in lines[:k]):
        for c in cols:
            if c.lower() != "time" and not c.lower().endswith(("_tx", "_ty", "_tz")):
                df[c] = np.degrees(df[c])
    return df


def pick_mot():
    mots = sorted(Path(KINEMATICS_DIR).glob("*.mot"), key=lambda p: p.stat().st_mtime, reverse=True)
    if not mots:
        raise FileNotFoundError(f"No .mot file found in '{KINEMATICS_DIR}'.")
    filt = [m for m in mots if "filt" in m.name.lower()]
    return (filt or mots)[0]


def add_opensim_angles(out, mot):
    """Interpolate the OpenSim hip / knee / ankle angles onto the per-frame table (columns OS_*)."""
    t = mot["time"].to_numpy(float)
    low = {c.lower(): c for c in mot.columns}
    ok = True
    for s in "RL":
        for key, name in (("hip_flexion_" + s.lower(), "Hip_Flexion"), ("knee_angle_" + s.lower(), "Knee_Flexion"),
                          ("ankle_angle_" + s.lower(), "Ankle_Dorsiflexion")):
            if key not in low:
                ok = False
                continue
            y = np.interp(out["Time_s"].to_numpy(float), t, mot[low[key]].to_numpy(float))
            if name == "Knee_Flexion" and abs(np.nanmin(y)) > abs(np.nanmax(y)):
                y = -y                                   # some OpenSim models use negative knee flexion
            out[f"OS_{s}_{name}_deg"] = y
    if not ok:
        print("WARNING: some hip/knee/ankle columns were not found in the .mot file. Columns present:")
        print("  " + ", ".join(mot.columns))
    return ok


def opensim_tables(out, strides):
    """Per-stride peaks, left/right summary and mean curves from the OpenSim angles, using the same
    strides (heel strike to heel strike) as the keypoint-based tables."""
    rows = []
    for _, r in strides.iterrows():
        s, i0, i1 = r.Side, int(r.Start_Frame), int(r.End_Frame)
        seg = lambda c: out[f"OS_{s}_{c}"].to_numpy(float)[i0:i1 + 1]
        rows.append(dict(
            Side=s,
            Hip_Max_Flexion_deg=_nanfn(np.nanmax, seg("Hip_Flexion_deg")),
            Hip_Max_Extension_deg=-_nanfn(np.nanmin, seg("Hip_Flexion_deg")),
            Knee_Max_Flexion_deg=_nanfn(np.nanmax, seg("Knee_Flexion_deg")),
            Knee_Min_Flexion_deg=_nanfn(np.nanmin, seg("Knee_Flexion_deg")),
            Ankle_Max_Dorsiflexion_deg=_nanfn(np.nanmax, seg("Ankle_Dorsiflexion_deg")),
            Ankle_Max_Plantarflexion_deg=-_nanfn(np.nanmin, seg("Ankle_Dorsiflexion_deg"))))
    st = pd.DataFrame(rows)
    grid = np.linspace(0, 100, 101)
    curves = pd.DataFrame({"Cycle_pct": grid})
    for s in "RL":
        for jname, col in CURVE_JOINTS:
            stack = []
            for _, r in strides[strides.Side == s].iterrows():
                y = out[f"OS_{s}_{col}"].to_numpy(float)[int(r.Start_Frame):int(r.End_Frame) + 1]
                x = 100.0 * np.arange(len(y)) / (len(y) - 1)
                good = np.isfinite(y)
                if good.mean() >= 0.7 and good.sum() >= 5:
                    stack.append(np.interp(grid, x[good], y[good]))
            if stack:
                a = np.array(stack)
                curves[f"{s}_{jname}_mean_deg"] = a.mean(axis=0)
                curves[f"{s}_{jname}_sd_deg"] = a.std(axis=0)
                curves[f"{s}_{jname}_n_strides"] = len(a)
    return report_summary(st), curves


def run_opensim_pipeline(Pose2Sim, out, strides, fwd_up):
    if fwd_up is None or not len(strides):
        print("OpenSim step skipped: no walking axes / strides from the keypoint analysis.")
        return out
    try:
        run_opensim_kinematics(Pose2Sim, *fwd_up)
        mot_file = pick_mot()
        _log(f"OpenSim joint angles read from: {mot_file}")
        if not add_opensim_angles(out, read_mot(mot_file)):
            return out
    except ImportError as e:
        print(f"\nOpenSim step skipped: {e}\n  OpenSim is not installed in this Python environment, so Pose2Sim.kinematics "
              "cannot run. Install it (see the notes in the reply) and run again.")
        return out
    except Exception as e:                                   # keep the keypoint results if OpenSim fails
        import traceback
        traceback.print_exc()
        print(f"\nOpenSim step failed: {e}\n  The keypoint-based results above are unaffected.")
        return out

    summ, curves = opensim_tables(out, strides)
    summ.round(4).to_csv(OS_SUMMARY_CSV, index=False)
    curves.round(3).to_csv(OS_CURVES_CSV, index=False)
    out.round(4).to_csv(OUTPUT_CSV, index=False)

    # The final report = keypoint spatio-temporal rows + OpenSim joint-angle rows
    kp_summ = report_summary(strides)
    final = final_summary(kp_summ, summ)
    final.round(4).to_csv(FINAL_SUMMARY_CSV, index=False)
    curves.round(3).to_csv(FINAL_CURVES_CSV, index=False)

    if VERBOSE:
        kp = kp_summ.set_index("Parameter")
        print("\n================================================")
        print("JOINT ANGLES: keypoint geometry vs OpenSim (mean over strides, deg)")
        print("================================================")
        print(f"{'parameter':<52s}{'KP L':>8s}{'KP R':>8s}{'OS L':>8s}{'OS R':>8s}")
        for _, r in summ.iterrows():
            k = kp.loc[r.Parameter]
            print(f"{r.Parameter + ' [' + r.Unit + ']':<52s}{k.Left_mean:8.1f}{k.Right_mean:8.1f}{r.Left_mean:8.1f}{r.Right_mean:8.1f}")
        print(f"OpenSim tables: {Path(OS_SUMMARY_CSV).resolve()}\n                {Path(OS_CURVES_CSV).resolve()}")

    print("\n================================================")
    print("FINAL REPORT (spatio-temporal: keypoints; hip / knee / ankle: OpenSim)")
    print("================================================")
    print(f"{'parameter':<52s}{'Left':>9s}{'Right':>9s}{'Overall':>9s}  source")
    for _, r in final.iterrows():
        print(f"{r.Parameter + ' [' + r.Unit + ']':<52s}{r.Left_mean:9.2f}{r.Right_mean:9.2f}{r.Overall_mean:9.2f}  {r.Source}")
    print(f"Final tables: {Path(FINAL_SUMMARY_CSV).resolve()}\n              {Path(FINAL_CURVES_CSV).resolve()}")
    return out


# ==============================================================================
# BUILD THE PER-FRAME CSV
# ==============================================================================
def build_csv(trc_file, C1, C2, out_csv, belt_speed_ms, height_m):
    frames, time, mk = read_trc(trc_file)
    n = len(frames)
    fs = 1.0 / np.median(np.diff(time))
    out = pd.DataFrame({"Frame": frames.astype(int), "Time_s": time})

    # --- hip / knee distances from each camera (markers reordered into the
    #     calibration frame, the same frame as the camera centres) ------------
    for label, name in (("R_Hip", "RHip"), ("L_Hip", "LHip"), ("R_Knee", "RKnee"), ("L_Knee", "LKnee")):
        P = mk[name]
        out[f"{label}_Cam1_m"] = np.linalg.norm(P - C1, axis=1)
        out[f"{label}_Cam2_m"] = np.linalg.norm(P - C2, axis=1)

    for col in JOINT_COLUMNS + ["Trunk_Lean_deg",
                                "Step_Length_m", "Step_Time_s", "Step_Speed_m_s", "Cadence_steps_min",
                                "Step_Width_m", "Stride_Length_m", "Stride_Time_s", "Stride_Speed_m_s",
                                "R_Foot_Rotation_deg", "L_Foot_Rotation_deg",
                                "R_Gait_Cycle_pct", "L_Gait_Cycle_pct"]:
        out[col] = np.nan
    for col in ("R_Stride_Number", "L_Stride_Number", "R_Stance", "L_Stance", "Double_Support", "Step_Number"):
        out[col] = pd.array([pd.NA] * n, dtype="Int64")
    out["Heel_Strike"] = ""
    out["Toe_Off"] = ""
    out["Step_Side"] = ""
    strides, curves = pd.DataFrame(), pd.DataFrame()
    fwd_up = None

    # --- gait events -------------------------------------------------------
    pelvis = fill_gaps(0.5 * (mk["RHip"] + mk["LHip"]))
    ank = {"R": fill_gaps(mk["RAnkle"]), "L": fill_gaps(mk["LAnkle"])}

    events = []
    if np.isnan(pelvis).any() or any(np.isnan(a).any() for a in ank.values()):
        print("WARNING: hip or ankle marker has no usable data; skipping gait parameters.")
    else:
        rel = np.vstack([(a - pelvis) - (a - pelvis).mean(axis=0) for a in ank.values()])
        fwd = np.linalg.svd(rel, full_matrices=False)[2][0]

        # Orient the forward axis with toe-minus-heel (skip the check if toes/heels are unusable)
        toes_heels = []
        for s in "RL":
            toe = fill_gaps(mk[f"{s}BigToe"])
            heel = fill_gaps(mk[f"{s}Heel"])
            if not (np.isnan(toe).any() or np.isnan(heel).any()):
                toes_heels.append(toe - heel)
        if toes_heels:
            toe_minus_heel = np.mean(toes_heels, axis=(0, 1))
            if fwd @ toe_minus_heel < 0:
                fwd = -fwd
        else:
            print("WARNING: toe/heel markers unusable; forward-axis sign not verified.")

        # vertical and lateral axes first: the heel-strike refinement below needs "up"
        up, lat = body_axes(mk, fwd)
        if up is not None:
            fwd_up = (fwd.copy(), up.copy())
            scale_check(mk, up)

        for s in "RL":
            r = (ank[s] - pelvis) @ fwd
            idx, _ = find_peaks(r, distance=max(1, int(0.4 * fs)), prominence=0.2 * np.ptp(r))
            frozen = frozen_mask(ank[s])
            for i in idx:
                i = int(i)
                if i < EDGE_TRIM_FRAMES or i > n - 1 - EDGE_TRIM_FRAMES:
                    continue                       # too close to the clip edges
                if frozen[i]:
                    continue                       # held / filled marker value
                events.append((i, s))
        events.sort()

        # keep strictly alternating R/L events
        alt = []
        for e in events:
            if not alt or alt[-1][1] != e[1]:
                alt.append(e)
        events = alt

        if HEEL_STRIKE_METHOD == "ankle_peak" and up is not None:
            events = refine_heel_strikes(events, mk, up, fs, n)

        for i, s in events:
            out.loc[i, "Heel_Strike"] = s

        # --- joint angles (sagittal plane), every frame --------------------------------
        if up is not None:
            for k, v in joint_angles(mk, pelvis, fwd, up).items():
                out[k] = v
            if lat is not None:
                for k, v in foot_rotation(mk, fwd, lat).items():
                    out[k] = v

        # --- step / stride parameters ----------------------------------------------
        heel = {s_: fill_gaps(mk[f"{s_}Heel"]) for s_ in "RL"}
        use_heel = not any(np.isnan(h).any() for h in heel.values())
        foot = heel if use_heel else ank          # heel markers for step width if usable
        step_len_list = []
        for (i0, _), (i1, s1) in zip(events[:-1], events[1:]):
            s0 = "L" if s1 == "R" else "R"
            step_time = time[i1] - time[i0]
            step_len = float((ank[s1][i1] - ank[s0][i1]) @ fwd)
            step_wid = float(abs((foot[s1][i1] - foot[s0][i1]) @ lat)) if lat is not None else np.nan
            out.loc[i0:i1 - 1, "Step_Time_s"] = step_time
            out.loc[i0:i1 - 1, "Step_Length_m"] = step_len
            out.loc[i0:i1 - 1, "Step_Speed_m_s"] = step_len / step_time
            out.loc[i0:i1 - 1, "Cadence_steps_min"] = 60.0 / step_time
            out.loc[i0:i1 - 1, "Step_Width_m"] = step_wid
            out.loc[i0:i1 - 1, "Step_Side"] = s1          # foot that lands at the end of this step
            out.loc[i0:i1 - 1, "Step_Number"] = len(step_len_list) + 1
            step_len_list.append((i0, i1, step_len, step_time, step_wid))

        # stride = two consecutive steps (same foot heel strike to the next one)
        for (a0, a1, la, ta, _), (b0, b1, lb, tb, _) in zip(step_len_list[:-1], step_len_list[1:]):
            stride_len, stride_time = la + lb, ta + tb
            out.loc[a0:b1 - 1, "Stride_Length_m"] = stride_len
            out.loc[a0:b1 - 1, "Stride_Time_s"] = stride_time
            out.loc[a0:b1 - 1, "Stride_Speed_m_s"] = stride_len / stride_time

        # --- toe-offs, stance / swing, support phases, per-stride table, joint-angle curves
        if up is not None:
            strides, curves = analyse_cycles(out, mk, time, events, step_len_list, pelvis, fwd, fs, up)

    out.round(4).to_csv(out_csv, index=False)
    summ = pd.DataFrame()
    if len(strides):
        strides.round(4).to_csv(CYCLES_CSV, index=False)
        curves.round(3).to_csv(CURVES_CSV, index=False)
        summ = report_summary(strides)
        summ.round(4).to_csv(SUMMARY_CSV, index=False)

    print("\n================================================")
    print("RESULT")
    print("================================================")
    print(f"Per-frame CSV: {Path(out_csv).resolve()}  ({len(out)} frames)")
    print(f"Heel strikes used: {len(events)}  ->  {max(len(events) - 1, 0)} steps")

    if VERBOSE:
        # Sanity check on the distances (should be a plausible camera-to-subject range)
        for cam in ("Cam1", "Cam2"):
            d = out[f"R_Hip_{cam}_m"]
            print(f"R_Hip distance to {cam}: mean {d.mean():.2f} m  (min {d.min():.2f}, max {d.max():.2f})")
        for col in JOINT_COLUMNS:
            v = out[col].dropna()
            if len(v):
                print(f"{col:26s} mean {v.mean():6.1f}  min {v.min():6.1f}  max {v.max():6.1f}  (range {np.ptp(v):.1f})")
        if out["Step_Width_m"].notna().any():
            w = out.dropna(subset=["Step_Width_m"]).drop_duplicates("Step_Time_s")["Step_Width_m"]
            print(f"Mean step width:  {w.mean():.3f} m")
        if out["Stride_Length_m"].notna().any():
            st_ = out.dropna(subset=["Stride_Length_m"]).drop_duplicates("Stride_Time_s")
            print(f"Mean stride length: {st_['Stride_Length_m'].mean():.3f} m   stride time {st_['Stride_Time_s'].mean():.3f} s")
        steps = out.dropna(subset=["Step_Speed_m_s"]).drop_duplicates("Step_Time_s")
        if len(steps):
            print(f"Mean cadence:     {steps['Cadence_steps_min'].mean():.1f} steps/min")
            print(f"Mean step length: {steps['Step_Length_m'].mean():.3f} m")
            print(f"Mean step speed:  {steps['Step_Speed_m_s'].mean():.3f} m/s   "
                  f"(treadmill belt: {belt_speed_ms:.3f} m/s)")

    if len(strides):
        print(f"Valid strides: R {int((strides.Side == 'R').sum())}, L {int((strides.Side == 'L').sum())}")
        # The keypoint-only table is shown here only when OpenSim will not print the final report
        if VERBOSE or not RUN_OPENSIM:
            print(f"Report tables: {Path(CYCLES_CSV).resolve()}\n               {Path(CURVES_CSV).resolve()}\n"
                  f"               {Path(SUMMARY_CSV).resolve()}")
            print(f"{'parameter':<52s}{'Left':>9s}{'Right':>9s}{'Overall':>9s}")
            for _, r in summ.iterrows():
                print(f"{r.Parameter + ' [' + r.Unit + ']':<52s}{r.Left_mean:9.2f}{r.Right_mean:9.2f}{r.Overall_mean:9.2f}")
    return out, strides, fwd_up


# ==============================================================================
# ANNOTATED VIDEOS (stickman + labelled hips / knees / ankles of one person)
# ==============================================================================
# Keypoint index in the pose json (COCO / Halpe-26 body order, the Pose2Sim default).
# Joints that get a marker AND a text label.
ANNOTATE_JOINTS = {"L_Hip": 11, "R_Hip": 12, "L_Knee": 13, "R_Knee": 14, "L_Ankle": 15, "R_Ankle": 16}
# Other points below the neck: small marker only, no text. (Heel / big toe exist only in the
# Halpe-26 model, the Pose2Sim default; they are skipped automatically otherwise.)
# The head (nose, eyes, ears, head top = indices 0-4 and 17) and the neck are never drawn.
ANNOTATE_MARKER_ONLY = {"L_Shoulder": 5, "R_Shoulder": 6, "L_Elbow": 7, "R_Elbow": 8,
                        "L_Wrist": 9, "R_Wrist": 10,
                        "L_BigToe": 20, "R_BigToe": 21, "L_Heel": 24, "R_Heel": 25}
_ALL_POINTS = {**ANNOTATE_JOINTS, **ANNOTATE_MARKER_ONLY}
# Stickman: bones between the points above (nothing above the shoulders).
_SKELETON = [("L_Shoulder", "R_Shoulder"), ("L_Hip", "R_Hip"),
             ("L_Shoulder", "L_Hip"), ("R_Shoulder", "R_Hip"),
             ("L_Shoulder", "L_Elbow"), ("L_Elbow", "L_Wrist"),
             ("R_Shoulder", "R_Elbow"), ("R_Elbow", "R_Wrist"),
             ("L_Hip", "L_Knee"), ("L_Knee", "L_Ankle"),
             ("R_Hip", "R_Knee"), ("R_Knee", "R_Ankle"),
             ("L_Ankle", "L_Heel"), ("L_Ankle", "L_BigToe"), ("L_Heel", "L_BigToe"),
             ("R_Ankle", "R_Heel"), ("R_Ankle", "R_BigToe"), ("R_Heel", "R_BigToe")]
_COLOR_R = (60, 60, 255)       # BGR: red-ish for the subject's right side
_COLOR_L = (255, 160, 0)       # BGR: blue-ish for the left side
_COLOR_C = (0, 200, 0)         # BGR: green for shoulder line / hip line


def _load_person_keypoints(cam_name, person_index):
    """{video frame number: (n_keypoints, 3) array of x, y, confidence} for ONE person."""
    import re
    cam_dir = next((p for p in sorted(Path("pose").iterdir())
                    if p.is_dir() and cam_name in p.name and "json" in p.name), None)
    if cam_dir is None:
        raise FileNotFoundError(f"No pose json folder for {cam_name} in 'pose'")
    out = {}
    for jf in cam_dir.glob("*.json"):
        nums = re.findall(r"(\d+)", jf.stem)
        if not nums:
            continue
        with open(jf) as f:
            people = json.load(f).get("people", [])
        if person_index < len(people):                       # only this person, nobody else
            out[int(nums[-1])] = np.array(people[person_index]["pose_keypoints_2d"],
                                          dtype=float).reshape(-1, 3)
    return out


def _smooth_tracks(kp, n_frames, fps):
    """{point name: (n_frames, 2) array of x, y} for display. The pose model detects every frame
    on its own, so raw keypoints jitter by a few pixels. Per point: drop low-confidence frames,
    fill short gaps, remove single-frame spikes (median of 5), then a zero-phase Butterworth
    low-pass. Frames that stay unusable are NaN (not drawn). Display only: the CSV is unaffected."""
    from scipy.ndimage import median_filter
    from scipy.signal import butter, filtfilt
    use_lp = 0 < ANNOTATE_SMOOTH_CUTOFF_HZ < fps / 2.0
    if use_lp:
        b, a = butter(4, ANNOTATE_SMOOTH_CUTOFF_HZ / (fps / 2.0))
        padlen = 3 * max(len(a), len(b))
    t = np.arange(n_frames)
    tracks = {}
    for name, k in _ALL_POINTS.items():
        xy = np.full((n_frames, 2), np.nan)
        for i in range(n_frames):
            pts = kp.get(i)
            if pts is None or k >= len(pts):
                continue
            x, y, c = pts[k]
            if c >= ANNOTATE_MIN_CONF and not (x == 0 and y == 0):
                xy[i] = (x, y)
        idx = np.flatnonzero(np.isfinite(xy[:, 0]))
        for g0, g1 in zip(idx[:-1], idx[1:]):                 # fill short gaps between valid frames
            if 0 < g1 - g0 - 1 <= ANNOTATE_MAX_GAP_FRAMES:
                for d in range(2):
                    xy[g0 + 1:g1, d] = np.interp(t[g0 + 1:g1], [g0, g1], [xy[g0, d], xy[g1, d]])
        ok = np.isfinite(xy[:, 0])
        bounds = np.flatnonzero(np.diff(np.r_[0, ok.astype(int), 0]))
        for r0, r1 in zip(bounds[::2], bounds[1::2]):         # each uninterrupted run of valid frames
            if r1 - r0 < 5:
                continue
            for d in range(2):
                seg = median_filter(xy[r0:r1, d], size=5, mode="nearest")
                if use_lp and len(seg) > padlen:
                    seg = filtfilt(b, a, seg)
                xy[r0:r1, d] = seg
        tracks[name] = xy
    return tracks


def _put_label(img, text, org, color, font_scale, thick, align_right=False):
    (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, font_scale, thick)
    x, y = org
    if align_right:
        x -= tw
    cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, font_scale, (0, 0, 0), thick + 2, cv2.LINE_AA)
    cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, font_scale, color, thick, cv2.LINE_AA)


def _sp(p):
    """Sub-pixel point for OpenCV drawing with shift=4 (avoids rounding jitter)."""
    return int(round(float(p[0]) * 16)), int(round(float(p[1]) * 16))


def annotate_video(cam_name, person_index, video_path, out_path):
    kp = _load_person_keypoints(cam_name, person_index)
    cap = cv2.VideoCapture(str(video_path))
    if not cap.isOpened():
        raise FileNotFoundError(f"Cannot open {video_path}")
    w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    n_total = max(int(cap.get(cv2.CAP_PROP_FRAME_COUNT)), (max(kp) + 1) if kp else 0)
    tracks = _smooth_tracks(kp, n_total, fps)
    Path(out_path).parent.mkdir(parents=True, exist_ok=True)
    writer = cv2.VideoWriter(str(out_path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))

    sc = max(h / 1080.0, 0.5)
    font, thick, rad = 0.8 * sc, max(2, int(round(2 * sc))), max(3, int(round(6 * sc)))
    line_w = max(2, int(round(3 * sc)))
    gap = rad + int(round(8 * sc))                           # text distance from the marker
    draw_list = [(n, k, True) for n, k in ANNOTATE_JOINTS.items()] + \
                [(n, k, False) for n, k in ANNOTATE_MARKER_ONLY.items()]
    n_frames = n_drawn = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        i = n_frames
        pt = {nm: tr[i] for nm, tr in tracks.items()} if i < n_total else {}
        valid = {nm: np.isfinite(p).all() for nm, p in pt.items()}
        drawn_any = False
        if ANNOTATE_SKELETON:                                # bones first, markers on top
            for a_, b_ in _SKELETON:
                if valid.get(a_) and valid.get(b_):
                    col = _COLOR_R if a_.startswith("R_") and b_.startswith("R_") else \
                          _COLOR_L if a_.startswith("L_") and b_.startswith("L_") else _COLOR_C
                    cv2.line(frame, _sp(pt[a_]), _sp(pt[b_]), col, line_w, cv2.LINE_AA, 4)
                    drawn_any = True
        for label, k, labeled in draw_list:
            if not valid.get(label):
                continue
            x, y = pt[label]
            color = _COLOR_R if label.startswith("R_") else _COLOR_L
            if not labeled:                                  # marker only
                cv2.circle(frame, _sp((x, y)), max(2, rad * 2 // 3) * 16, color, -1, cv2.LINE_AA, 4)
                drawn_any = True
                continue
            cv2.circle(frame, _sp((x, y)), rad * 16, color, -1, cv2.LINE_AA, 4)
            cv2.circle(frame, _sp((x, y)), (rad + 2) * 16, (255, 255, 255), 1, cv2.LINE_AA, 4)
            # put the text on the side away from the same joint on the other leg, so the
            # left/right labels do not overlap (front view); stack vertically if they coincide
            other = label.replace("R_", "L_") if label.startswith("R_") else label.replace("L_", "R_")
            ox = pt[other][0] if valid.get(other) else None
            dy = 0
            if ox is None or abs(x - ox) < 25 * sc:
                left_side = False
                dy = gap if label.startswith("R_") else -gap
            else:
                left_side = x < ox
            _put_label(frame, label, (int(round(x)) + (-gap if left_side else gap),
                                      int(round(y)) + dy + gap // 2),
                       color, font, thick, align_right=left_side)
            drawn_any = True
        n_drawn += drawn_any
        writer.write(frame)
        n_frames += 1
    cap.release()
    writer.release()
    print(f"  {cam_name}: annotated person {person_index} in {n_drawn}/{n_frames} frames -> {out_path}")
    return out_path


def annotate_all():
    print("\n=== ANNOTATED VIDEOS (stickman + labelled hips / knees / ankles, one person) ===")
    for cam in CAMERA_NAMES:
        # The pose jsons of both cameras were already reduced to the subject by
        # keep_only_person(), so the subject is index 0 in every camera.
        annotate_video(cam, 0, f"videos/{cam}.mp4", Path(ANNOTATED_DIR) / f"{cam}_annotated.mp4")


# ==============================================================================
# MAIN
# ==============================================================================
def _latest_trc():
    trc_files = sorted(Path("pose-3d").glob("*_filt_butterworth.trc"),
                       key=lambda p: p.stat().st_mtime, reverse=True) \
        or sorted(Path("pose-3d").glob("*.trc"), key=lambda p: p.stat().st_mtime, reverse=True)
    if not trc_files:
        raise FileNotFoundError("No Pose2Sim TRC output found in pose-3d.")
    return trc_files[0]


def _place_video(src, dst):
    """Put the video at `dst` without copying it every run: skipped if `dst` is already the same
    file (same size and modification time; copy2 keeps the time), otherwise a hard link (instant,
    no extra disk space; works when both are on the same drive), otherwise a normal copy."""
    src, dst = Path(src), Path(dst)
    if not src.exists():
        raise FileNotFoundError(f"Video not found: {src}")
    if dst.exists():
        a, b = src.stat(), dst.stat()
        if a.st_size == b.st_size and abs(a.st_mtime - b.st_mtime) < 2:
            return
        dst.unlink()
    try:
        os.link(src, dst)
    except OSError:
        shutil.copy2(src, dst)


def _select_box(src, cam):
    """Let the user drag the box on the first frame (shown scaled down to fit the screen)."""
    cap = cv2.VideoCapture(str(src))
    ok, frame = cap.read()
    cap.release()
    if not ok:
        raise RuntimeError(f"{src}: cannot read the first frame")
    h, w = frame.shape[:2]
    s = min(1.0, 1000.0 / max(h, w))
    small = cv2.resize(frame, (int(w * s), int(h * s)))
    title = f"{cam}: drag a box around the subject + treadmill (generous), ENTER = ok, C = no mask"
    x, y, bw, bh = cv2.selectROI(title, small, showCrosshair=False)
    cv2.destroyAllWindows()
    if bw == 0 or bh == 0:
        print(f"  {cam}: no box selected, video used unmasked")
        return None
    box = (int(x / s), int(y / s), int(min(w, (x + bw) / s)), int(min(h, (y + bh) / s)))
    print(f"  {cam}: box {box}  -> paste into MASK_BOX to skip this window next time: "
          f'MASK_BOX["{cam}"] = {box}')
    return box


import threading
_CACHE_LOCK = threading.Lock()


def _load_video_cache():
    cache = Path(VIDEO_CACHE_FILE)
    try:
        return json.loads(cache.read_text()) if cache.exists() else {}
    except Exception:
        return {}


def _save_video_cache(db):
    try:
        Path(VIDEO_CACHE_FILE).write_text(json.dumps(db, indent=1))
    except OSError:
        pass


def _src_key(src):
    p = Path(src)
    return {"src": str(p.resolve()), "bytes": p.stat().st_size, "mtime": p.stat().st_mtime}


def mask_video(src, dst, box, cam, subject_boxes=()):
    """Copy `src` to `dst` with everything outside `box` filled with MASK_FILL. Same frames, same
    fps, same size. Skipped if `dst` was already made from the same source with the same box.
    `subject_boxes` are only drawn (blue) in the preview image."""
    src_p, dst_p = Path(src), Path(dst)
    key = {**_src_key(src), "box": [int(v) for v in box], "fill": list(MASK_FILL), "version": 1}
    db = _load_video_cache()
    if dst_p.exists() and db.get(dst_p.name) == key:
        print(f"  {cam}: reusing the masked copy (box {tuple(key['box'])})")
        return

    cap = cv2.VideoCapture(str(src_p))
    fps = cap.get(cv2.CAP_PROP_FPS)
    ok, frame = cap.read()
    if not ok or not fps:
        cap.release()
        raise RuntimeError(f"Cannot read {src}")
    h, w = frame.shape[:2]
    x0, y0, x1, y1 = (int(v) for v in box)
    x0, x1 = max(0, min(x0, x1)), min(w, max(x0, x1))
    y0, y1 = max(0, min(y0, y1)), min(h, max(y0, y1))
    if x1 - x0 < 10 or y1 - y0 < 10:
        cap.release()
        raise ValueError(f"{cam}: mask box {box} is empty for a {w}x{h} video")

    # preview of the first frame: green = kept area, blue = the subject as detected in the samples
    prev = np.empty_like(frame)
    prev[:] = MASK_FILL
    prev[y0:y1, x0:x1] = frame[y0:y1, x0:x1]
    for b in subject_boxes:
        cv2.rectangle(prev, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (255, 0, 0), 1)
    cv2.rectangle(prev, (x0, y0), (x1 - 1, y1 - 1), (0, 255, 0), 2)
    cv2.imwrite(f"mask_preview_{cam}.jpg", prev)
    n_src = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    cap.release()

    if dst_p.exists() and dst_p.stat().st_nlink > 1:
        dst_p.unlink()                        # a hard link to the original: never write into it
    tmp = dst_p.with_name(dst_p.stem + "_tmp" + dst_p.suffix)
    t0 = time.perf_counter()
    how = _mask_with_ffmpeg(src_p, tmp, (x0, y0, x1, y1), w, h, fps, n_src, cam)
    if how is None:
        how = "OpenCV (CPU)"
        _mask_with_opencv(src_p, tmp, (x0, y0, x1, y1), fps, w, h)
    os.replace(tmp, dst_p)
    with _CACHE_LOCK:
        db = _load_video_cache()
        db[dst_p.name] = key
        _save_video_cache(db)
    print(f"  {cam}: masked {w}x{h} video with {how} in {time.perf_counter() - t0:.1f} s, "
          f"kept x={x0}..{x1}, y={y0}..{y1} (preview: mask_preview_{cam}.jpg)")


def _mask_with_opencv(src, out_path, box, fps, w, h):
    x0, y0, x1, y1 = box
    cap = cv2.VideoCapture(str(src))
    writer = cv2.VideoWriter(str(out_path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
    if not writer.isOpened():
        cap.release()
        raise RuntimeError(f"Cannot write {out_path}")
    ok, frame = cap.read()
    bg = np.empty_like(frame)
    bg[:] = MASK_FILL
    while ok:
        out = bg.copy()
        out[y0:y1, x0:x1] = frame[y0:y1, x0:x1]
        writer.write(out)
        ok, frame = cap.read()
    cap.release()
    writer.release()


# NEW: masking with ffmpeg on the NVIDIA GPU. Tried in this order, the first one that works is used:
#   GPU decode + GPU encode (fastest) -> CPU decode + GPU encode -> OpenCV (the old CPU method).
#   Every frame is kept as it is (no frames dropped or added, same fps), which is checked afterwards.
#   (ffmpeg's CPU encoder was tested too: it was not faster than OpenCV, so it is not used.)
USE_FFMPEG_FOR_MASK = True
# Path to the ffmpeg.exe to use, or None = the 'ffmpeg' found on PATH. Use this when the ffmpeg on
# PATH is too new for your NVIDIA driver ("Driver does not support the required nvenc API version"),
# e.g. FFMPEG_EXE = r"C:\ffmpeg-7.1\bin\ffmpeg.exe"
FFMPEG_EXE = r"c:\Users\Genrobotics\Downloads\ffmpeg-7.1.1-essentials_build\ffmpeg-7.1.1-essentials_build\bin\ffmpeg.exe"


def _mask_with_ffmpeg(src, out_path, box, w, h, fps, n_src, cam):
    """Returns a description of the method used, or None if ffmpeg could not do it."""
    import subprocess
    if not USE_FFMPEG_FOR_MASK:
        return None
    ffmpeg = FFMPEG_EXE if FFMPEG_EXE and Path(FFMPEG_EXE).exists() else shutil.which("ffmpeg")
    if FFMPEG_EXE and not Path(FFMPEG_EXE).exists():
        print(f"  WARNING: FFMPEG_EXE {FFMPEG_EXE} not found, using {ffmpeg or 'OpenCV'} instead")
    if not ffmpeg:
        return None
    x0, y0, x1, y1 = box
    color = "0x{:02X}{:02X}{:02X}".format(MASK_FILL[2], MASK_FILL[1], MASK_FILL[0])   # BGR -> RGB
    # four filled rectangles around the kept area (a rectangle with width or height 0 would mean
    # "whole frame" for drawbox, so empty ones are left out)
    rects = [(0, 0, w, y0), (0, y1, w, h - y1), (0, y0, x0, y1 - y0), (x1, y0, w - x1, y1 - y0)]
    vf = ",".join(f"drawbox=x={rx}:y={ry}:w={rw}:h={rh}:color={color}:t=fill"
                  for rx, ry, rw, rh in rects if rw > 0 and rh > 0) or "null"
    common_out = ["-vf", vf, "-an", "-fps_mode", "passthrough", "-pix_fmt", "yuv420p",
                  "-movflags", "+faststart"]
    attempts = [
        ("ffmpeg, NVIDIA GPU decode + encode",
         ["-hwaccel", "cuda"], ["-c:v", "h264_nvenc", "-preset", "p1", "-rc", "vbr", "-cq", "19", "-b:v", "0"]),
        ("ffmpeg, NVIDIA GPU encode",
         [], ["-c:v", "h264_nvenc", "-preset", "p1", "-rc", "vbr", "-cq", "19", "-b:v", "0"]),
    ]
    for label, pre, enc in attempts:
        cmd = [ffmpeg, "-y", "-hide_banner", "-loglevel", "error", *pre, "-i", str(src),
               *common_out, *enc, str(out_path)]
        try:
            r = subprocess.run(cmd, capture_output=True, text=True)
        except OSError:
            return None
        if r.returncode != 0 or not Path(out_path).exists():
            _log(f"  {cam}: {label} failed: {r.stderr.strip()[-300:]}")
            continue
        # check: same size, same frame rate, same number of frames as the source
        cap = cv2.VideoCapture(str(out_path))
        ok_size = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))) == (w, h)
        n_out, fps_out = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)), cap.get(cv2.CAP_PROP_FPS)
        cap.release()
        if ok_size and abs(n_out - n_src) <= 1 and abs(fps_out - fps) < 0.05 * fps:
            return label
        print(f"  {cam}: {label} gave {n_out} frames at {fps_out:.2f} fps (source {n_src} at "
              f"{fps:.2f}); trying the next method")
    return None


# ---------- automatic subject box ---------------------------------------------------------------
def _person_detector():
    """The person detector of the rtmlib model Pose2Sim uses (same mode / device as Config.toml).
    Returns f(BGR image) -> (n, 4) array of x0, y0, x1, y1."""
    try:
        import torch  # noqa: F401  (loads the CUDA / cuDNN DLLs onnxruntime-gpu needs, as in Pose2Sim)
    except Exception:
        pass
    import onnxruntime as ort
    try:
        from rtmlib import BodyWithFeet as _Solution     # HALPE_26 (Pose2Sim default)
    except ImportError:
        from rtmlib import Body as _Solution
    mode, dev = "lightweight", "auto"
    try:
        import toml
        pose = toml.load("Config.toml").get("pose", {})
        if pose.get("mode") in ("lightweight", "balanced", "performance"):
            mode = pose["mode"]
        dev = str(pose.get("device", "auto")).lower()
    except Exception:
        pass
    cuda = "CUDAExecutionProvider" in ort.get_available_providers()
    device = "cuda" if dev in ("auto", "cuda") and cuda else "cpu"
    det = _Solution(mode=mode, backend="onnxruntime", device=device).det_model

    def detect(img):
        a = np.asarray(det(img), dtype=float)
        if a.size == 0:
            return np.zeros((0, 4))
        return a.reshape(len(a), -1)[:, :4]
    return detect


def _iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


def _pick_subject(dets, w, h):
    """dets: one (n, 4) array per sampled frame. Returns the subject's box in every frame where it
    was found (list) and the number of other people whose centre falls inside the subject's area.
    Subject = the box with the best (frames in which a box overlaps it) x sqrt(area) x centrality."""
    cands = [b for bs in dets for b in bs]
    if not cands:
        return []
    half_diag = 0.5 * np.hypot(w, h)
    best, best_score = None, -1.0
    for b in cands:
        support = sum(1 for bs in dets if any(_iou(b, c) > 0.3 for c in bs))
        area = max(1.0, (b[2] - b[0]) * (b[3] - b[1]))
        cx, cy = 0.5 * (b[0] + b[2]), 0.5 * (b[1] + b[3])
        central = 1.0 - 0.5 * np.hypot(cx - w / 2, cy - h / 2) / half_diag
        score = support * np.sqrt(area) * central
        if score > best_score:
            best, best_score = b, score
    # follow the subject through the samples (2 passes: re-seed with the median box)
    seed = best
    for _ in range(2):
        track = []
        for bs in dets:
            if len(bs):
                ious = [_iou(seed, c) for c in bs]
                k = int(np.argmax(ious))
                if ious[k] > 0.2:
                    track.append(bs[k])
        if track:
            seed = np.median(np.array(track), axis=0)
    return track


def _auto_box(src, cam, detector=None):
    """Find the subject automatically. Returns (box, subject_boxes) or (None, [])."""
    cap = cv2.VideoCapture(str(src))
    n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    ok, frame = cap.read()
    if not ok:
        cap.release()
        raise RuntimeError(f"{src}: cannot read the first frame")
    h, w = frame.shape[:2]
    idx = np.unique(np.linspace(0.03 * n, 0.97 * n, AUTO_MASK_SAMPLES).astype(int)) if n > 0 else [0]
    if detector is None:
        detector = _person_detector()
    dets = []
    for i in idx:
        cap.set(cv2.CAP_PROP_POS_FRAMES, int(i))
        ok, frame = cap.read()
        if ok:
            dets.append(detector(frame))
    cap.release()

    track = _pick_subject(dets, w, h)
    if not track:
        print(f"  {cam}: automatic mask found nobody in {len(dets)} sampled frames")
        return None, []
    t = np.array(track)
    x0, y0 = t[:, 0].min(), t[:, 1].min()
    x1, y1 = t[:, 2].max(), t[:, 3].max()
    bw, bh = np.median(t[:, 2] - t[:, 0]), np.median(t[:, 3] - t[:, 1])
    mx, my = AUTO_MASK_MARGIN
    box = (int(max(0, x0 - mx * bw)), int(max(0, y0 - my * bh)),
           int(min(w, x1 + mx * bw)), int(min(h, y1 + my * bh)))

    if len(track) < 0.6 * len(dets):
        print(f"  WARNING {cam}: subject found in only {len(track)} of {len(dets)} sampled frames; "
              f"check mask_preview_{cam}.jpg")
    # other people whose centre is inside the kept area will still be detected
    tracked = {tuple(np.round(b, 3)) for b in track}
    inside = sum(1 for bs in dets if any(tuple(np.round(b, 3)) not in tracked
                 and box[0] < 0.5 * (b[0] + b[2]) < box[2] and box[1] < 0.5 * (b[1] + b[3]) < box[3]
                 for b in bs))
    # someone just walking past costs only a few frames; warn only if they stay in the area
    if inside > 0.5 * len(dets):
        print(f"  WARNING {cam}: another person is inside the kept area in {inside} sampled frame(s); "
              f"they will still be detected. Check mask_preview_{cam}.jpg; if needed set MASK_BOX['{cam}'] by hand.")
    print(f"  {cam}: subject found automatically in {len(track)}/{len(dets)} sampled frames, "
          f"kept area x={box[0]}..{box[2]}, y={box[1]}..{box[3]}")
    return box, [list(map(float, b)) for b in track]


def _decide_box(cam, src, dst):
    """-> (box or None, subject boxes for the preview), following MASK_BOX[cam]."""
    setting = MASK_BOX.get(cam, "auto")
    subject_boxes = []
    if setting == "auto":
        db = _load_video_cache()
        ck = f"auto_box:{Path(dst).name}"
        params = [AUTO_MASK_SAMPLES, list(AUTO_MASK_MARGIN), 1]
        hit = db.get(ck)
        if hit and hit.get("key") == _src_key(src) and hit.get("params") == params:
            return tuple(hit["box"]), hit.get("track", [])
        try:
            box, subject_boxes = _auto_box(src, cam)
        except Exception as e:
            print(f"  {cam}: automatic mask failed ({e})")
            box = None
        if box is not None:
            with _CACHE_LOCK:
                db = _load_video_cache()
                db[ck] = {"key": _src_key(src), "params": params, "box": list(box), "track": subject_boxes}
                _save_video_cache(db)
            return box, subject_boxes
        return (_select_box(src, cam) if AUTO_MASK_FALLBACK == "select" else None), []
    if setting == "select":
        return _select_box(src, cam), []
    return setting, []


def _write_video(cam, src, dst, box, subject_boxes):
    if box is None:
        with _CACHE_LOCK:
            db = _load_video_cache()
            if db.pop(Path(dst).name, None) is not None:   # forget a masked copy from an earlier run
                _save_video_cache(db)
                if Path(dst).exists():
                    Path(dst).unlink()
        _place_video(src, dst)
    else:
        mask_video(src, dst, box, cam, subject_boxes)


def prepare_videos(items):
    """items: [(cam, src, dst), ...]. The boxes are found one camera after the other (a selection
    window may open); the masked videos are then written for all cameras AT THE SAME TIME."""
    from concurrent.futures import ThreadPoolExecutor
    boxes = [_decide_box(cam, src, dst) for cam, src, dst in items]
    with ThreadPoolExecutor(max_workers=len(items)) as ex:
        futs = [ex.submit(_write_video, cam, src, dst, box, sb)
                for (cam, src, dst), (box, sb) in zip(items, boxes)]
        for f in futs:
            f.result()                                     # re-raise any error


def main():
    from Pose2Sim import Pose2Sim

    try:
        _main(Pose2Sim)
    finally:
        print_timings()


def _main(Pose2Sim):
    check_config()

    if REUSE_EXISTING_3D:
        # Analysis-only run: start from the 3D data of the last full run.
        print("\n=== REUSING 3D DATA FROM THE LAST FULL RUN (calibration, pose estimation, "
              "triangulation, filtering skipped) ===")
        calib_toml = Path(CALIB_DIR) / "Calib.toml"
        if not calib_toml.exists():
            raise FileNotFoundError(f"{calib_toml} not found: do one full run (REUSE_EXISTING_3D = False) first.")
        C1, C2 = _centres_from_toml(calib_toml)
        trc_file = _latest_trc()
        print(f"  3D data: {trc_file}")
    else:
        with _stage("Setup (videos)"):
            os.makedirs("videos", exist_ok=True)
            os.makedirs("pose-3d", exist_ok=True)
            prepare_videos([("Cam1", VID_CAM1_PATH, "videos/Cam1.mp4"),
                            ("Cam2", VID_CAM2_PATH, "videos/Cam2.mp4")])

        print("\n=== CALIBRATION (JSON intrinsics + ChArUco solvePnP) ===")
        with _stage("Calibration"):
            C1, C2 = get_calibration()

        # An old 'pose-sync' would be preferred by triangulation, so it must not survive.
        for stale in ("pose-sync", "pose-associated"):
            if Path(stale).exists():
                shutil.rmtree(stale)

        print("\n=== POSE2SIM PIPELINE ===")
        with _stage("2D pose estimation (both videos)"):
            Pose2Sim.poseEstimation(".")

        # Keep ONLY the subject (person 0) in BOTH cameras, so sync, triangulation, filtering,
        # the CSVs and the annotated videos all see a single person.
        with _stage("Keep only the subject"):
            for cam in CAMERA_NAMES:
                keep_only_person(cam, _subject_index(cam))

        if APPLY_SYNC_TO_TRIANGULATION:
            with _stage("Synchronization"):
                Pose2Sim.synchronization(CALIB_SYNC_CONFIG)
                if not Path("pose-sync").exists():
                    raise RuntimeError("Synchronization did not create 'pose-sync'. Check the Pose2Sim log.")
        else:
            _log("Synchronization skipped: triangulation uses the unshifted keypoints in 'pose'.")
        with _stage("Triangulation"):
            Pose2Sim.triangulation(".")
        with _stage("Filtering"):
            Pose2Sim.filtering(".")

        trc_file = _latest_trc()

    with _stage("Gait analysis (build_csv)"):
        out, strides, fwd_up = build_csv(trc_file, C1, C2, OUTPUT_CSV,
                                         belt_speed_ms=TREADMILL_SPEED_KMH / 3.6, height_m=SUBJECT_HEIGHT_M)

    if RUN_OPENSIM:
        with _stage("OpenSim (scaling + IK + tables)"):
            run_opensim_pipeline(Pose2Sim, out, strides, fwd_up)

    if ANNOTATE_VIDEOS:
        with _stage("Annotated videos"):
            annotate_all()


if __name__ == "__main__":
    main()