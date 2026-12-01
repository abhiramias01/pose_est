# ==============================================================================
# POSE2SIM + RTMPOSE + 3D CAMERA DISTANCE ANNOTATION
# ==============================================================================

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
# import toml

# from Pose2Sim import Pose2Sim

# CALIB_CAM1_JSON = "abhi_fullhd_charuco_better.json"
# CALIB_CAM2_JSON = "lek_fullhd_charuco_better.json"

# IMG_CAM1_PATH = r"c:\Users\Genrobotics\Pictures\dist_sample_front_m34.png"
# IMG_CAM2_PATH = r"c:\Users\Genrobotics\Pictures\dist_sample_side_px8.png"

# VID_CAM1_PATH = r"c:\Users\Genrobotics\Downloads\front_cam_m34.mp4"
# VID_CAM2_PATH = r"c:\Users\Genrobotics\Downloads\side_cam_px8.mp4"

# # SQUARES_X = 8
# # SQUARES_Y = 7
# # SQUARE_LENGTH_M = 0.034       # 35 mm
# # MARKER_LENGTH_M = 0.020       # 21 mm

# SQUARES_X = 8   # columns
# SQUARES_Y = 6   # rows
# SQUARE_LENGTH_M = 0.0435  # 4.35 cm
# MARKER_LENGTH_M = 0.0290  # 2.9 cm

# # ==============================================================================
# # JOINTS TO ANNOTATE
# # ==============================================================================
# TARGET_JOINTS = [
#     "R_Hip",
#     "L_Hip",
#     "R_Knee",
#     "L_Knee",
# ]

# ANNOTATED_CAM1_PATH = "videos/Cam1_distance_annotated.mp4"
# ANNOTATED_CAM2_PATH = "videos/Cam2_distance_annotated.mp4"

# DISTANCE_CSV_PATH = "pose-3d/joint_camera_distances.csv"


# # ==============================================================================
# # CREATE REQUIRED DIRECTORIES
# # ==============================================================================
# os.makedirs("Calibration", exist_ok=True)
# os.makedirs("videos", exist_ok=True)
# os.makedirs("pose-2d", exist_ok=True)
# os.makedirs("pose-3d", exist_ok=True)


# # ==============================================================================
# # COPY VIDEOS INTO POSE2SIM VIDEO DIRECTORY
# # ==============================================================================
# print("\n================================================")
# print("COPYING VIDEOS")
# print("================================================")
# shutil.copy2(VID_CAM1_PATH, "videos/Cam1.mp4")
# shutil.copy2(VID_CAM2_PATH, "videos/Cam2.mp4")
# print("Cam1 copied.")
# print("Cam2 copied.")


# # ==============================================================================
# # LOAD CALIBRATION IMAGES
# # ==============================================================================
# img1 = cv2.imread(IMG_CAM1_PATH)
# img2 = cv2.imread(IMG_CAM2_PATH)
# if img1 is None:
#     raise FileNotFoundError(f"Could not read Cam1 calibration image:\n{IMG_CAM1_PATH}")
# if img2 is None:
#     raise FileNotFoundError(f"Could not read Cam2 calibration image:\n{IMG_CAM2_PATH}")
# h1, w1 = img1.shape[:2]
# h2, w2 = img2.shape[:2]
# print("\n================================================")
# print("CALIBRATION IMAGE RESOLUTIONS")
# print("================================================")
# print(f"Cam1: {w1} x {h1}")
# print(f"Cam2: {w2} x {h2}")


# # ==============================================================================
# # LOAD INTRINSIC CALIBRATION
# # ==============================================================================
# print("\n================================================")
# print("LOADING INTRINSIC CALIBRATION")
# print("================================================")
# with open(CALIB_CAM1_JSON, "r") as f:
#     calib1 = json.load(f)
# K1 = np.array(calib1["camera_matrix"], dtype=np.float64)
# dist1 = np.array(calib1["dist_coefficients"], dtype=np.float64)

# with open(CALIB_CAM2_JSON, "r") as f:
#     calib2 = json.load(f)
# K2 = np.array(calib2["camera_matrix"], dtype=np.float64)
# dist2 = np.array(calib2["dist_coefficients"], dtype=np.float64)


# # ==============================================================================
# # CREATE CHARUCO BOARD
# # ==============================================================================
# dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)
# board = cv2.aruco.CharucoBoard(
#     size=(SQUARES_X, SQUARES_Y),
#     squareLength=SQUARE_LENGTH_M,
#     markerLength=MARKER_LENGTH_M,
#     dictionary=dictionary,
# )


# # ==============================================================================
# # CHARUCO DETECTOR (RELAXED PARAMETERS)
# # ==============================================================================
# detector_params = cv2.aruco.DetectorParameters()
# detector_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
# detector_params.minMarkerPerimeterRate = 0.005  # Lowered to detect smaller/distant markers
# detector_params.adaptiveThreshWinSizeMin = 3
# detector_params.adaptiveThreshWinSizeMax = 23
# detector_params.adaptiveThreshWinSizeStep = 10

# charuco_params = cv2.aruco.CharucoParameters()
# detector = cv2.aruco.CharucoDetector(
#     board,
#     charucoParams=charuco_params,
#     detectorParams=detector_params
# )


# # ==============================================================================
# # POSE2SIM CAMERA ROTATION
# # ==============================================================================
# def rotate_camera_pose_for_pose2sim(rvec, tvec):
#     """Match Pose2Sim's checkerboard calibration convention."""
#     R, _ = cv2.Rodrigues(rvec)
#     Rx = np.array([
#         [1.0,  0.0,  0.0],
#         [0.0, -1.0,  0.0],
#         [0.0,  0.0, -1.0]
#     ])
#     R_new = R @ Rx
#     # t_new = Rx @ tvec
#     t_new = tvec.copy()
#     rvec_new, _ = cv2.Rodrigues(R_new)
#     return rvec_new, t_new


# # ==============================================================================
# # CHARUCO + SOLVEPNP
# # ==============================================================================
# def detect_corners_and_solve(img_path, K, dist, label):
#     print("\n------------------------------------------------")
#     print(f"EXTRINSIC CALIBRATION: {label}")
#     print("------------------------------------------------")
#     img = cv2.imread(img_path)
#     if img is None:
#         raise FileNotFoundError(f"[{label}] Image not found: {img_path}")       
#     gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)    
#     # Try detection at multiple scales (1.0x, 1.5x, 2.0x, 0.5x)
#     scales = [1.0, 1.5, 2.0, 0.5]
#     corners, ids = None, None    
#     for scale in scales:
#         if scale == 1.0:
#             test_img = gray
#         else:
#             test_img = cv2.resize(
#                 gray, (0, 0), fx=scale, fy=scale, 
#                 interpolation=cv2.INTER_CUBIC if scale > 1.0 else cv2.INTER_AREA
#             )
            
#         c, i, _, _ = detector.detectBoard(test_img)
        
#         if i is not None and len(i) >= 4:
#             corners = c / scale
#             ids = i
#             print(f"[{label}] Successfully detected {len(ids)} corners at scale {scale}x.")
#             break

#     if ids is None or len(ids) < 4:
#         raise ValueError(
#             f"[{label}] Could not detect enough ChArUco corners in {img_path}. "
#             "Verify board dictionary type and lighting."
#         )

#     obj_pts, img_pts = board.matchImagePoints(corners, ids)
#     success, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
#     if not success:
#         raise RuntimeError(f"[{label}] solvePnP failed.")

#     rvec, tvec = rotate_camera_pose_for_pose2sim(rvec, tvec)

#     R, _ = cv2.Rodrigues(rvec)
#     camera_center = (-R.T @ tvec).flatten()
#     return rvec, tvec, camera_center


# # Solve Cameras
# rvec1, tvec1, C1 = detect_corners_and_solve(IMG_CAM1_PATH, K1, dist1, "Cam1")
# rvec2, tvec2, C2 = detect_corners_and_solve(IMG_CAM2_PATH, K2, dist2, "Cam2")


# # ==============================================================================
# # EXPORT POSE2SIM CALIBRATION
# # ==============================================================================
# calib_toml_data = {
#     "Cam1": {
#         "name": "Cam1",
#         "size": [w1, h1],
#         "matrix": K1.tolist(),
#         "distortions": dist1.flatten().tolist(),
#         "rotation": rvec1.flatten().tolist(),
#         "translation": tvec1.flatten().tolist(),
#         "fisheye": False
#     },
#     "Cam2": {
#         "name": "Cam2",
#         "size": [w2, h2],
#         "matrix": K2.tolist(),
#         "distortions": dist2.flatten().tolist(),
#         "rotation": rvec2.flatten().tolist(),
#         "translation": tvec2.flatten().tolist(),
#         "fisheye": False
#     }
# }

# calib_path = Path("Calibration/Calib.toml")
# with open(calib_path, "w") as f:
#     toml.dump(calib_toml_data, f)


# # ==============================================================================
# # RUN POSE2SIM PIPELINE
# # ==============================================================================
# print("\n================================================")
# print("RUNNING POSE2SIM PIPELINE")
# print("================================================")

# Pose2Sim.poseEstimation(".")
# Pose2Sim.triangulation(".")
# Pose2Sim.filtering(".")


# # ==============================================================================
# # Function for converting trc to calib frame
# # ==============================================================================
# def trc_to_calib_frame(pt):
#     # Pose2Sim writes the TRC in Y-up: (x, y, z)_trc = (Y, Z, X)_calib
#     return np.array([pt[2], pt[0], pt[1]], dtype=np.float64)


# # ==============================================================================
# # READ TRC DATA & SETUP MAPPINGS
# # ==============================================================================
# trc_candidates = sorted(
#     Path("pose-3d").glob("*_filt_butterworth.trc"),
#     key=lambda p: p.stat().st_mtime,
#     reverse=True
# )
# if not trc_candidates:
#     trc_candidates = sorted(Path("pose-3d").glob("*.trc"), key=lambda p: p.stat().st_mtime, reverse=True)
# if not trc_candidates:
#     raise FileNotFoundError("Could not find any Pose2Sim TRC output in pose-3d.")
# # Stores trc file path to "trc_candidates" variable
# trc_file = trc_candidates[0]

# # Stores each row of trc file as string in "lines" var
# with open(trc_file, "r") as f:
#     lines = f.readlines()

# # Searches through rows where Frame#\tTime occurs and stores this index in "marker_header_index" var
# marker_header_index = next(i for i, line in enumerate(lines) if line.startswith("Frame#\tTime"))  
# # The index found in last step, that row split using \t as splitting factor, so as to obtain each header name and store it in header var as list of strings
# header = lines[marker_header_index].rstrip("\r\n").split("\t") 
# # The first 2 headers (frame and time) are left out and the rest store in "marker_names_raw" var. Format: ['Frame#', 'Time', 'Hip', '', '', 'RHip', '', '', 'RKnee', '', '',.....]
# marker_names_raw = header[2:]
# # Since marker_names_raw is list in format - ['Frame#', 'Time', 'Hip', '', '', 'RHip', '', '', 'RKnee', '', '', ...], to remove the Y and Z positions to extract only the joint names 
# marker_names = [
#     marker_names_raw[i].strip() if marker_names_raw[i].strip() else f"Marker_{i // 3 + 1}"
#     for i in range(0, len(marker_names_raw), 3)
# ]

# TRC_JOINT_MAP = {"R_Hip": "RHip", "L_Hip": "LHip", "R_Knee": "RKnee", "L_Knee": "LKnee"}
# joint_columns = {} # Dictionary to store joint name as key and the indeces at which they lie in the trc file as value (as tuple)
# # Stores new desired heading names in "joint_columns" list: ['Frame#', 'Time', 'R_Hip', '', '', 'R_Knee', '',.....]
# for marker_index, marker_name in enumerate(marker_names):
#     for desired_name, trc_name in TRC_JOINT_MAP.items():
#         if marker_name.lower() == trc_name.lower():
#             start_col = 2 + marker_index * 3
#             joint_columns[desired_name] = (start_col, start_col + 1, start_col + 2)
# # Goes to row 5 of trc file, where numerical data starts and stores them as pandas DataFrame in "df_raw"
# df_raw = pd.read_csv(trc_file, sep="\t", skiprows=marker_header_index + 2, header=None)

# frame_data = {}
# distance_data = {}

# # Iterates through each row of df_raw and stores the values of each row in "row" var. Ignores the index ("_").
# for _, row in df_raw.iterrows():
#     # Saves the value from Frame# column of the row under consideration into "frame_num"
#     try:
#         frame_num = int(float(row.iloc[0]))
#     except:
#         continue
#     frame_joints = {}
#     frame_dists = {}
#     for joint, cols in joint_columns.items():
#         try:
#             pt = np.array([float(row.iloc[cols[0]]), float(row.iloc[cols[1]]), float(row.iloc[cols[2]])], dtype=np.float64)
#             if np.all(np.isfinite(pt)) and np.linalg.norm(pt) > 1e-8:
#                 pt = trc_to_calib_frame(pt)
#                 frame_joints[joint] = pt
#                 d1 = np.linalg.norm(pt - C1)
#                 d2 = np.linalg.norm(pt - C2)
#                 frame_dists[joint] = {"Cam1_m": d1, "Cam2_m": d2}
#         except:
#             continue
#     frame_data[frame_num] = frame_joints
#     distance_data[frame_num] = frame_dists


# # ==============================================================================
# # SAVE DISTANCE CSV
# # ==============================================================================
# distance_rows = []
# for frame_num in sorted(distance_data.keys()):
#     row_data = {"Frame": frame_num}
#     for joint, dists in distance_data[frame_num].items():
#         row_data[f"{joint}_Cam1_m"] = dists["Cam1_m"]
#         row_data[f"{joint}_Cam1_cm"] = dists["Cam1_m"] * 100.0
#         row_data[f"{joint}_Cam2_m"] = dists["Cam2_m"]
#         row_data[f"{joint}_Cam2_cm"] = dists["Cam2_m"] * 100.0
#     distance_rows.append(row_data)

# distance_df = pd.DataFrame(distance_rows)
# distance_csv_path = Path(DISTANCE_CSV_PATH)
# distance_df.to_csv(distance_csv_path, index=False)


# # ==============================================================================
# # REPROJECTION ANNOTATION FUNCTION
# # ==============================================================================
# def project_trc_point_to_camera(point_3d, rvec, tvec, K, dist):
#     """
#     Transforms 3D point in Pose2Sim world frame into camera coordinates,
#     then projects to pixel space using intrinsic calibration matrix.
#     """
#     R, _ = cv2.Rodrigues(rvec)
#     # P_cam = R * P_world + t
#     point_cam = R @ point_3d.reshape(3, 1) + tvec.reshape(3, 1)
#     # Project transformed camera point onto image plane
#     zero_vec = np.zeros((3, 1), dtype=np.float64)
#     projected, _ = cv2.projectPoints(point_cam.reshape(1, 1, 3), zero_vec, zero_vec, K, dist)
#     return projected[0, 0, 0], projected[0, 0, 1]


# def annotate_video(video_path, output_path, camera_name, K_calib, dist, rvec, tvec, frame_data, distance_data):
#     cap = cv2.VideoCapture(video_path)
#     video_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
#     video_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
#     fps = cap.get(cv2.CAP_PROP_FPS) or 30.0

#     fourcc = cv2.VideoWriter_fourcc(*"mp4v")
#     writer = cv2.VideoWriter(output_path, fourcc, fps, (video_width, video_height))

#     trc_frame_numbers = sorted(frame_data.keys())
#     first_trc_frame = trc_frame_numbers[0]
#     frame_index = 0

#     while True:
#         ret, frame = cap.read()
#         if not ret:
#             break

#         trc_frame_num = first_trc_frame + frame_index
#         joints = frame_data.get(trc_frame_num, {})
#         distances = distance_data.get(trc_frame_num, {})

#         for joint in TARGET_JOINTS:
#             if joint not in joints or joint not in distances:
#                 continue

#             point_3d = joints[joint]

#             # Use Pose2Sim world -> camera coordinate transformation
#             u, v = project_trc_point_to_camera(point_3d, rvec, tvec, K_calib, dist)

#             if not np.isfinite(u) or not np.isfinite(v):
#                 continue

#             u_int, v_int = int(round(u)), int(round(v))
#             if 0 <= u_int < video_width and 0 <= v_int < video_height:
#                 dist_m = distances[joint]["Cam1_m" if camera_name == "Cam1" else "Cam2_m"]

#                 # Draw joint marker
#                 cv2.circle(frame, (u_int, v_int), 2, (0, 255, 0), -1)
#                 cv2.circle(frame, (u_int, v_int), 5, (255, 255, 255), 2)

#                 text = f"{joint}: {dist_m:.2f}m"
#                 cv2.putText(frame, text, (u_int + 12, v_int - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

#         writer.write(frame)
#         frame_index += 1

#     cap.release()
#     writer.release()


# print("\n================================================")
# print("ANNOTATING VIDEOS")
# print("================================================")
# annotate_video("videos/Cam1.mp4", ANNOTATED_CAM1_PATH, "Cam1", K1, dist1, rvec1, tvec1, frame_data, distance_data)
# annotate_video("videos/Cam2.mp4", ANNOTATED_CAM2_PATH, "Cam2", K2, dist2, rvec2, tvec2, frame_data, distance_data)

# print("\n============================================================")
# print("PIPELINE COMPLETE")
# print("============================================================")
# print(f"Annotated videos saved to: {Path(ANNOTATED_CAM1_PATH).resolve()} & {Path(ANNOTATED_CAM2_PATH).resolve()}")
# print(f"Distances CSV saved to:   {distance_csv_path.resolve()}")
# print("============================================================")




##########################################################################################################################

# ==============================================================================
# POSE2SIM + RTMPOSE + SYNCHRONIZATION + 3D CAMERA DISTANCE ANNOTATION
# ==============================================================================


# import os

# # Must be set BEFORE importing NumPy / OpenCV / Pose2Sim
# os.environ["KMP_DUPLICATE_LIB_OK"] = "TRUE"
# os.chdir(os.path.dirname(os.path.abspath(__file__)))

# import json
# import re
# import shutil
# from pathlib import Path

# import cv2
# import numpy as np
# import pandas as pd
# import toml

# from Pose2Sim import Pose2Sim

# CALIB_CAM1_JSON = "abhi_fullhd_charuco_better.json"
# CALIB_CAM2_JSON = "lek_fullhd_charuco_better.json"
# IMG_CAM1_PATH = r"c:\Users\Genrobotics\Downloads\front_m34_charuco_29_10.jpg"
# IMG_CAM2_PATH = r"c:\Users\Genrobotics\Downloads\side_px8_charuco_29_10.jpg"
# VID_CAM1_PATH = r"c:\Users\Genrobotics\Downloads\front_m34_29_10.mp4"
# VID_CAM2_PATH = r"c:\Users\Genrobotics\Downloads\side_px8_29_10.mp4"

# SQUARES_X = 8   # columns
# SQUARES_Y = 6   # rows
# SQUARE_LENGTH_M = 0.0435  # 4.35 cm
# MARKER_LENGTH_M = 0.0290  # 2.9 cm

# CAM_NAMES = ["Cam1", "Cam2"]  # must match videos/Cam1.mp4, videos/Cam2.mp4

# # When the annotated person is not 0th
# SIDE_CAM_NAME = "Cam2"          # side view camera
# SIDE_CAM_PERSON_INDEX = 0       # index in Pose2Sim's output (0 = first).

# # ==============================================================================
# # SYNCHRONIZATION SETTINGS (Pose2Sim.synchronization)
# # ==============================================================================
# # Pose2Sim estimates each camera's time offset by cross-correlating the vertical speed of the keypoints below

# SYNC_KEYPOINTS = ["RWrist", "LWrist", "RAnkle", "LAnkle"]

# # "auto" searches the whole clip. If you know when the distinctive movement
# # happens, give one time in seconds per camera, in the order of CAM_NAMES,
# # e.g. [3.2, 4.1]; Pose2Sim then only searches +/- SYNC_TIME_RANGE_S around it.
# SYNC_APPROX_TIMES = "auto"
# SYNC_TIME_RANGE_S = 2.0

# # GUI off so the script runs unattended. With the GUI off Pose2Sim cannot ask
# # which person to use, so keep only the subject in view, or set this to True to
# # pick keypoints / person / time by hand in the Pose2Sim window.
# SYNC_GUI = False

# SYNC_CONFIG = {
#     "project": {"project_dir": "."},
#     "synchronization": {
#         "synchronization_gui": SYNC_GUI,
#         "display_sync_plots": False,
#         "save_sync_plots": True,           # saved as pose-sync/sync_<ref>_vs_<cam>.png
#         "keypoints_to_consider": SYNC_KEYPOINTS,
#         "approx_time_maxspeed": SYNC_APPROX_TIMES,
#         "time_range_around_maxspeed": SYNC_TIME_RANGE_S,
#         "likelihood_threshold_synchronization": 0.4,
#         "filter_cutoff": 6,
#         "filter_order": 4,
#     },
# }

# # ==============================================================================
# # JOINTS TO ANNOTATE
# # ==============================================================================
# TARGET_JOINTS = [
#     "R_Hip",
#     "L_Hip",
#     "R_Knee",
#     "L_Knee",
# ]

# ANNOTATED_CAM1_PATH = "videos/Cam1_distance_annotated.mp4"
# ANNOTATED_CAM2_PATH = "videos/Cam2_distance_annotated.mp4"

# DISTANCE_CSV_PATH = "pose-3d/joint_camera_distances.csv"


# # ==============================================================================
# # CREATE REQUIRED DIRECTORIES
# # ==============================================================================
# os.makedirs("Calibration", exist_ok=True)
# os.makedirs("videos", exist_ok=True)
# # os.makedirs("pose-2d", exist_ok=True)
# os.makedirs("pose-3d", exist_ok=True)


# # ==============================================================================
# # COPY VIDEOS INTO POSE2SIM VIDEO DIRECTORY
# # ==============================================================================
# print("\n================================================")
# print("COPYING VIDEOS")
# print("================================================")
# shutil.copy2(VID_CAM1_PATH, "videos/Cam1.mp4")
# shutil.copy2(VID_CAM2_PATH, "videos/Cam2.mp4")
# print("Cam1 copied.")
# print("Cam2 copied.")


# # ==============================================================================
# # LOAD CALIBRATION IMAGES
# # ==============================================================================
# img1 = cv2.imread(IMG_CAM1_PATH)
# img2 = cv2.imread(IMG_CAM2_PATH)
# if img1 is None:
#     raise FileNotFoundError(f"Could not read Cam1 calibration image:\n{IMG_CAM1_PATH}")
# if img2 is None:
#     raise FileNotFoundError(f"Could not read Cam2 calibration image:\n{IMG_CAM2_PATH}")
# h1, w1 = img1.shape[:2]
# h2, w2 = img2.shape[:2]
# print("\n================================================")
# print("CALIBRATION IMAGE RESOLUTIONS")
# print("================================================")
# print(f"Cam1: {w1} x {h1}")
# print(f"Cam2: {w2} x {h2}")


# # ==============================================================================
# # LOAD INTRINSIC CALIBRATION
# # ==============================================================================
# print("\n================================================")
# print("LOADING INTRINSIC CALIBRATION")
# print("================================================")
# with open(CALIB_CAM1_JSON, "r") as f:
#     calib1 = json.load(f)
# K1 = np.array(calib1["camera_matrix"], dtype=np.float64)
# dist1 = np.array(calib1["dist_coefficients"], dtype=np.float64)

# with open(CALIB_CAM2_JSON, "r") as f:
#     calib2 = json.load(f)
# K2 = np.array(calib2["camera_matrix"], dtype=np.float64)
# dist2 = np.array(calib2["dist_coefficients"], dtype=np.float64)


# # ==============================================================================
# # CREATE CHARUCO BOARD
# # ==============================================================================
# dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)
# board = cv2.aruco.CharucoBoard(
#     size=(SQUARES_X, SQUARES_Y),
#     squareLength=SQUARE_LENGTH_M,
#     markerLength=MARKER_LENGTH_M,
#     dictionary=dictionary,
# )


# # ==============================================================================
# # CHARUCO DETECTOR (RELAXED PARAMETERS)
# # ==============================================================================
# detector_params = cv2.aruco.DetectorParameters()
# detector_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
# detector_params.minMarkerPerimeterRate = 0.005  # Lowered to detect smaller/distant markers
# detector_params.adaptiveThreshWinSizeMin = 3
# detector_params.adaptiveThreshWinSizeMax = 23
# detector_params.adaptiveThreshWinSizeStep = 10

# charuco_params = cv2.aruco.CharucoParameters()
# detector = cv2.aruco.CharucoDetector(
#     board,
#     charucoParams=charuco_params,
#     detectorParams=detector_params
# )


# # ==============================================================================
# # WORLD-FRAME FLIP (keeps the pinhole model valid; t is unchanged)
# # ==============================================================================
# def rotate_camera_pose_for_pose2sim(rvec, tvec):
#     R, _ = cv2.Rodrigues(rvec)
#     Rx = np.diag([1.0, -1.0, -1.0])
#     R_new = R @ Rx          # world-frame flip, not camera-frame
#     t_new = tvec.copy()
#     rvec_new, _ = cv2.Rodrigues(R_new)
#     return rvec_new, t_new


# # ==============================================================================
# # CHARUCO + SOLVEPNP
# # ==============================================================================
# def detect_corners_and_solve(img_path, K, dist, label):
#     print("\n------------------------------------------------")
#     print(f"EXTRINSIC CALIBRATION: {label}")
#     print("------------------------------------------------")
#     img = cv2.imread(img_path)
#     if img is None:
#         raise FileNotFoundError(f"[{label}] Image not found: {img_path}")
#     gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
#     # Try detection at multiple scales (1.0x, 1.5x, 2.0x, 0.5x)
#     scales = [1.0, 1.5, 2.0, 0.5]
#     corners, ids = None, None
#     for scale in scales:
#         if scale == 1.0:
#             test_img = gray
#         else:
#             test_img = cv2.resize(
#                 gray, (0, 0), fx=scale, fy=scale,
#                 interpolation=cv2.INTER_CUBIC if scale > 1.0 else cv2.INTER_AREA
#             )

#         c, i, _, _ = detector.detectBoard(test_img)

#         if i is not None and len(i) >= 4:
#             corners = c / scale
#             ids = i
#             print(f"[{label}] Successfully detected {len(ids)} corners at scale {scale}x.")
#             break

#     if ids is None or len(ids) < 4:
#         raise ValueError(
#             f"[{label}] Could not detect enough ChArUco corners in {img_path}. "
#             "Verify board dictionary type and lighting."
#         )

#     obj_pts, img_pts = board.matchImagePoints(corners, ids)
#     success, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
#     if not success:
#         raise RuntimeError(f"[{label}] solvePnP failed.")

#     rvec, tvec = rotate_camera_pose_for_pose2sim(rvec, tvec)

#     R, _ = cv2.Rodrigues(rvec)
#     camera_center = (-R.T @ tvec).flatten()
#     return rvec, tvec, camera_center


# # Solve Cameras
# rvec1, tvec1, C1 = detect_corners_and_solve(IMG_CAM1_PATH, K1, dist1, "Cam1")
# rvec2, tvec2, C2 = detect_corners_and_solve(IMG_CAM2_PATH, K2, dist2, "Cam2")


# # ==============================================================================
# # EXPORT POSE2SIM CALIBRATION
# # ==============================================================================
# calib_toml_data = {
#     "Cam1": {
#         "name": "Cam1",
#         "size": [w1, h1],
#         "matrix": K1.tolist(),
#         "distortions": dist1.flatten().tolist(),
#         "rotation": rvec1.flatten().tolist(),
#         "translation": tvec1.flatten().tolist(),
#         "fisheye": False
#     },
#     "Cam2": {
#         "name": "Cam2",
#         "size": [w2, h2],
#         "matrix": K2.tolist(),
#         "distortions": dist2.flatten().tolist(),
#         "rotation": rvec2.flatten().tolist(),
#         "translation": tvec2.flatten().tolist(),
#         "fisheye": False
#     }
# }

# calib_path = Path("Calibration/Calib.toml")
# with open(calib_path, "w") as f:
#     toml.dump(calib_toml_data, f)


# def keep_only_person(cam_name, person_index, backup_root="pose_all_people_backup"):
#     """Keep only people[person_index] in every pose JSON of one camera."""
#     cam_dir = next(
#         (p for p in sorted(Path("pose").iterdir())
#          if p.is_dir() and cam_name in p.name and "json" in p.name),
#         None,
#     )
#     if cam_dir is None:
#         raise FileNotFoundError(f"No pose json folder for {cam_name}")

#     # Backup lives OUTSIDE 'pose' so Pose2Sim never picks it up
#     backup_dir = Path(backup_root) / cam_dir.name
#     if backup_dir.exists():
#         shutil.rmtree(backup_dir)
#     backup_dir.parent.mkdir(exist_ok=True)
#     shutil.copytree(cam_dir, backup_dir)

#     kept = missing = 0
#     for jf in sorted(cam_dir.glob("*.json")):
#         with open(jf, "r") as f:
#             data = json.load(f)
#         people = data.get("people", [])
#         if person_index < len(people):
#             data["people"] = [people[person_index]]
#             kept += 1
#         else:
#             data["people"] = []     # better a gap than the wrong person
#             missing += 1
#         with open(jf, "w") as f:
#             json.dump(data, f)
#     print(f"{cam_name}: kept person {person_index} in {kept} frames, not found in {missing} frames")


# # ==============================================================================
# # RUN POSE2SIM PIPELINE (pose -> SYNCHRONIZATION -> triangulation -> filtering)
# # ==============================================================================
# print("\n================================================")
# print("RUNNING POSE2SIM PIPELINE")
# print("================================================")

# # Triangulation reads 'pose-associated' first, then 'pose-sync', then 'pose'.
# # Stale folders from earlier runs would be picked up silently (and old files in
# # pose-sync would mix with the new ones), so clear them before this run.
# for stale_dir in ("pose-sync", "pose-associated"):
#     if Path(stale_dir).exists():
#         print(f"Removing stale folder from a previous run: {stale_dir}")
#         shutil.rmtree(stale_dir)

# Pose2Sim.poseEstimation(".")
# keep_only_person(SIDE_CAM_NAME, SIDE_CAM_PERSON_INDEX)

# print("\n------------------------------------------------")
# print("SYNCHRONIZATION")
# print("------------------------------------------------")
# # The dict is merged over your Config.toml, so only the keys above are overridden.
# Pose2Sim.synchronization(SYNC_CONFIG)

# if not Path("pose-sync").exists():
#     raise RuntimeError(
#         "Synchronization did not create the 'pose-sync' folder. Check the Pose2Sim log above."
#     )

# Pose2Sim.triangulation(".")
# Pose2Sim.filtering(".")


# # ==============================================================================
# # PER-CAMERA FRAME OFFSETS FROM SYNCHRONIZATION
# # ==============================================================================
# # Pose2Sim copies each camera's json files into 'pose-sync' renumbered as
# #     new_frame = old_frame - offset
# # and the reference camera (the one with the fewest frames) gets offset 0.
# # The TRC therefore lives on the synchronized timeline = the reference camera's
# # own frame numbers. For camera c, video frame i matches TRC frame (i - offset_c).
# # The offset is recovered from the files, so no log parsing is needed.
# def _frame_number(path):
#     return int(re.split(r"(\d+)", path.name)[-2])


# def _last_frame(base_dir, cam_name):
#     cam_dir = next(
#         (p for p in sorted(Path(base_dir).iterdir())
#          if p.is_dir() and cam_name in p.name and "json" in p.name),
#         None,
#     )
#     if cam_dir is None:
#         raise FileNotFoundError(f"No json folder for {cam_name} in {base_dir}")
#     frames = [_frame_number(f) for f in cam_dir.glob("*.json")]
#     if not frames:
#         raise FileNotFoundError(f"No json files in {cam_dir}")
#     return max(frames)


# def get_sync_offset(cam_name):
#     return _last_frame("pose", cam_name) - _last_frame("pose-sync", cam_name)


# def get_fps(video_path):
#     cap = cv2.VideoCapture(video_path)
#     fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
#     cap.release()
#     return fps


# print("\n================================================")
# print("SYNCHRONIZATION RESULT")
# print("================================================")
# sync_offsets = {}
# for cam in CAM_NAMES:
#     sync_offsets[cam] = get_sync_offset(cam)
#     fps = get_fps(f"videos/{cam}.mp4")
#     print(f"{cam}: offset = {sync_offsets[cam]:+d} frames ({sync_offsets[cam] / fps * 1000:+.0f} ms)")
# print("Check the saved plots in pose-sync/ (sync_*_vs_*.png): the correlation should have one clear peak.")


# # ==============================================================================
# # READ TRC DATA & SETUP MAPPINGS
# # ==============================================================================
# trc_candidates = sorted(
#     Path("pose-3d").glob("*_filt_butterworth.trc"),
#     key=lambda p: p.stat().st_mtime,
#     reverse=True
# )
# if not trc_candidates:
#     trc_candidates = sorted(Path("pose-3d").glob("*.trc"), key=lambda p: p.stat().st_mtime, reverse=True)
# if not trc_candidates:
#     raise FileNotFoundError("Could not find any Pose2Sim TRC output in pose-3d.")
# trc_file = trc_candidates[0]

# with open(trc_file, "r") as f:
#     lines = f.readlines()

# marker_header_index = next(i for i, line in enumerate(lines) if line.startswith("Frame#\tTime"))
# header = lines[marker_header_index].rstrip("\r\n").split("\t")
# marker_names_raw = header[2:]
# marker_names = [
#     marker_names_raw[i].strip() if marker_names_raw[i].strip() else f"Marker_{i // 3 + 1}"
#     for i in range(0, len(marker_names_raw), 3)
# ]

# TRC_JOINT_MAP = {"R_Hip": "RHip", "L_Hip": "LHip", "R_Knee": "RKnee", "L_Knee": "LKnee"}
# joint_columns = {}  # joint name -> (x_col, y_col, z_col) indices in the TRC
# for marker_index, marker_name in enumerate(marker_names):
#     for desired_name, trc_name in TRC_JOINT_MAP.items():
#         if marker_name.lower() == trc_name.lower():
#             start_col = 2 + marker_index * 3
#             joint_columns[desired_name] = (start_col, start_col + 1, start_col + 2)
# df_raw = pd.read_csv(trc_file, sep="\t", skiprows=marker_header_index + 2, header=None)

# def bone_stats(a, b):
#     d = np.array([np.linalg.norm(j[a] - j[b]) for j in frame_data.values() if a in j and b in j])
#     print(f"{a}-{b}: mean {d.mean():.3f} m | std {d.std()*100:.1f} cm | min {d.min():.3f} | max {d.max():.3f}")

# def trc_to_calib_frame(pt):
#     """Pose2Sim writes the TRC in Y-up: (x, y, z)_trc = (Y, Z, X)_calib. Undo that."""
#     return np.array([pt[2], pt[0], pt[1]], dtype=np.float64)


# frame_data = {}
# distance_data = {}

# for _, row in df_raw.iterrows():
#     try:
#         frame_num = int(float(row.iloc[0]))
#     except Exception:
#         continue
#     frame_joints = {}
#     frame_dists = {}
#     for joint, cols in joint_columns.items():
#         try:
#             pt = np.array([float(row.iloc[cols[0]]), float(row.iloc[cols[1]]), float(row.iloc[cols[2]])], dtype=np.float64)
#             if np.all(np.isfinite(pt)) and np.linalg.norm(pt) > 1e-8:
#                 pt = trc_to_calib_frame(pt)
#                 frame_joints[joint] = pt
#                 d1 = np.linalg.norm(pt - C1)
#                 d2 = np.linalg.norm(pt - C2)
#                 frame_dists[joint] = {"Cam1_m": d1, "Cam2_m": d2}
#         except Exception:
#             continue
#     frame_data[frame_num] = frame_joints
#     distance_data[frame_num] = frame_dists


# # ==============================================================================
# # SAVE DISTANCE CSV  (Frame = synchronized timeline = reference camera's frame index)
# # ==============================================================================
# distance_rows = []
# for frame_num in sorted(distance_data.keys()):
#     row_data = {"Frame": frame_num}
#     for joint, dists in distance_data[frame_num].items():
#         row_data[f"{joint}_Cam1_m"] = dists["Cam1_m"]
#         row_data[f"{joint}_Cam1_cm"] = dists["Cam1_m"] * 100.0
#         row_data[f"{joint}_Cam2_m"] = dists["Cam2_m"]
#         row_data[f"{joint}_Cam2_cm"] = dists["Cam2_m"] * 100.0
#     distance_rows.append(row_data)

# distance_df = pd.DataFrame(distance_rows)
# distance_csv_path = Path(DISTANCE_CSV_PATH)
# distance_df.to_csv(distance_csv_path, index=False)

# print("\n================================================")
# print("BONE LENGTH CHECK (thigh should stay roughly constant)")
# print("================================================")
# bone_stats("R_Hip", "R_Knee")
# bone_stats("L_Hip", "L_Knee")
# bone_stats("R_Hip", "L_Hip")

# # ==============================================================================
# # REPROJECTION ANNOTATION FUNCTION
# # ==============================================================================
# def project_calib_point_to_camera(point_3d, rvec, tvec, K, dist):
#     """Project a 3D point in the calibration world frame to pixels (with distortion)."""
#     R, _ = cv2.Rodrigues(rvec)
#     point_cam = R @ point_3d.reshape(3, 1) + tvec.reshape(3, 1)
#     zero_vec = np.zeros((3, 1), dtype=np.float64)
#     projected, _ = cv2.projectPoints(point_cam.reshape(1, 1, 3), zero_vec, zero_vec, K, dist)
#     return projected[0, 0, 0], projected[0, 0, 1]

# def annotate_video(video_path, output_path, camera_name, K_calib, dist, rvec, tvec,
#                    frame_data, distance_data, frame_offset):
#     """frame_offset: sync offset of this camera. Video frame i <-> TRC frame (i - frame_offset)."""
#     cap = cv2.VideoCapture(video_path)
#     video_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
#     video_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
#     fps = cap.get(cv2.CAP_PROP_FPS) or 30.0

#     fourcc = cv2.VideoWriter_fourcc(*"mp4v")
#     writer = cv2.VideoWriter(output_path, fourcc, fps, (video_width, video_height))

#     frame_index = 0

#     while True:
#         ret, frame = cap.read()
#         if not ret:
#             break

#         trc_frame_num = frame_index - frame_offset
#         joints = frame_data.get(trc_frame_num, {})
#         distances = distance_data.get(trc_frame_num, {})

#         for joint in TARGET_JOINTS:
#             if joint not in joints or joint not in distances:
#                 continue

#             point_3d = joints[joint]
#             u, v = project_calib_point_to_camera(point_3d, rvec, tvec, K_calib, dist)

#             if not np.isfinite(u) or not np.isfinite(v):
#                 continue

#             u_int, v_int = int(round(u)), int(round(v))
#             if 0 <= u_int < video_width and 0 <= v_int < video_height:
#                 dist_m = distances[joint]["Cam1_m" if camera_name == "Cam1" else "Cam2_m"]

#                 cv2.circle(frame, (u_int, v_int), 8, (0, 255, 0), -1)
#                 cv2.circle(frame, (u_int, v_int), 10, (255, 255, 255), 2)

#                 text = f"{dist_m:.2f}m"
#                 cv2.putText(frame, text, (u_int + 12, v_int - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)
#         writer.write(frame)
#         frame_index += 1

#     cap.release()
#     writer.release()


# print("\n================================================")
# print("ANNOTATING VIDEOS")
# print("================================================")
# annotate_video("videos/Cam1.mp4", ANNOTATED_CAM1_PATH, "Cam1", K1, dist1, rvec1, tvec1,
#                frame_data, distance_data, sync_offsets["Cam1"])
# annotate_video("videos/Cam2.mp4", ANNOTATED_CAM2_PATH, "Cam2", K2, dist2, rvec2, tvec2,
#                frame_data, distance_data, sync_offsets["Cam2"])

# print("\n============================================================")
# print("PIPELINE COMPLETE")
# print("============================================================")
# print(f"Annotated videos saved to: {Path(ANNOTATED_CAM1_PATH).resolve()} & {Path(ANNOTATED_CAM2_PATH).resolve()}")
# print(f"Distances CSV saved to:   {distance_csv_path.resolve()}")
# print("============================================================")



######################################################################################################################


# ==============================================================================
# POSE2SIM + RTMPOSE + SYNCHRONIZATION + 3D CAMERA DISTANCE ANNOTATION
# Utilizes multiple image sets of charuco board for extrinsics
# ==============================================================================

import os

# Must be set BEFORE importing NumPy / OpenCV / Pose2Sim
os.environ["KMP_DUPLICATE_LIB_OK"] = "TRUE"
os.chdir(os.path.dirname(os.path.abspath(__file__)))

import json
import shutil
from pathlib import Path

import cv2
import numpy as np
import pandas as pd
import toml
import re

from Pose2Sim import Pose2Sim
from multiset_extrinsics import calibrate_multiset

CALIB_CAM1_JSON = "abhi_fullhd_charuco_better.json"
CALIB_CAM2_JSON = "lek_fullhd_charuco_better.json"

# ==============================================================================
# MULTIPLE CALIBRATION IMAGES (3+ positions per camera)
# ==============================================================================
IMG_CAM1_PATHS = [
    r"c:\Users\Genrobotics\Downloads\front_m34_charuco_29_10.jpg",
    r"c:\Users\Genrobotics\Downloads\front_m34_charuco_29_10_1.jpg"
]

IMG_CAM2_PATHS = [
    r"c:\Users\Genrobotics\Downloads\side_px8_charuco_29_10.jpg",
    r"c:\Users\Genrobotics\Downloads\side_px8_charuco_29_10_1.jpg"
]

# Element i of both lists must be the SAME board position, photographed by both cameras
# at the same moment (cameras fixed, board static). The first set defines the world frame.
assert len(IMG_CAM1_PATHS) == len(IMG_CAM2_PATHS), "need one Cam1 and one Cam2 image per board position"
EXTRINSIC_SETS = [{"Cam1": a, "Cam2": b} for a, b in zip(IMG_CAM1_PATHS, IMG_CAM2_PATHS)]

VID_CAM1_PATH = r"c:\Users\Genrobotics\Downloads\front_m34_29_10.mp4"
VID_CAM2_PATH = r"c:\Users\Genrobotics\Downloads\side_px8_29_10.mp4"

CALIB_CAM1_JSON = "abhi_fullhd_charuco_better.json"
CALIB_CAM2_JSON = "lek_fullhd_charuco_better.json"


SQUARES_X = 8   # columns
SQUARES_Y = 6   # rows
SQUARE_LENGTH_M = 0.0435  # 4.35 cm
MARKER_LENGTH_M = 0.0290  # 2.9 cm

CAM_NAMES = ["Cam1", "Cam2"]

# ==============================================================================
# SYNCHRONIZATION SETTINGS (Pose2Sim.synchronization)
# ==============================================================================
SYNC_KEYPOINTS = ["RWrist", "LWrist", "RAnkle", "LAnkle"]
SYNC_APPROX_TIMES = "auto"
SYNC_TIME_RANGE_S = 2.0
SYNC_GUI = False

SYNC_CONFIG = {
    "project": {"project_dir": "."},
    "synchronization": {
        "synchronization_gui": SYNC_GUI,
        "display_sync_plots": False,
        "save_sync_plots": True,           
        "keypoints_to_consider": SYNC_KEYPOINTS,
        "approx_time_maxspeed": SYNC_APPROX_TIMES,
        "time_range_around_maxspeed": SYNC_TIME_RANGE_S,
        "likelihood_threshold_synchronization": 0.4,
        "filter_cutoff": 6,
        "filter_order": 4,
    },
}

# ==============================================================================
# JOINTS TO ANNOTATE
# ==============================================================================
TARGET_JOINTS = [
    "R_Hip",
    "L_Hip",
    "R_Knee",
    "L_Knee",
]

ANNOTATED_CAM1_PATH = "videos/Cam1_distance_annotated.mp4"
ANNOTATED_CAM2_PATH = "videos/Cam2_distance_annotated.mp4"

DISTANCE_CSV_PATH = "pose-3d/joint_camera_distances.csv"


# ==============================================================================
# CREATE REQUIRED DIRECTORIES
# ==============================================================================
os.makedirs("Calibration", exist_ok=True)
os.makedirs("videos", exist_ok=True)
os.makedirs("pose-3d", exist_ok=True)


# ==============================================================================
# COPY VIDEOS INTO POSE2SIM VIDEO DIRECTORY
# ==============================================================================
print("\n================================================")
print("COPYING VIDEOS")
print("================================================")
shutil.copy2(VID_CAM1_PATH, "videos/Cam1.mp4")
shutil.copy2(VID_CAM2_PATH, "videos/Cam2.mp4")
print("Cam1 copied.")
print("Cam2 copied.")


# ==============================================================================
# LOAD INTRINSIC CALIBRATION & RESOLUTION
# ==============================================================================
print("\n================================================")
print("LOADING INTRINSIC CALIBRATION")
print("================================================")
with open(CALIB_CAM1_JSON, "r") as f:
    calib1 = json.load(f)
K1 = np.array(calib1["camera_matrix"], dtype=np.float64)
dist1 = np.array(calib1["dist_coefficients"], dtype=np.float64)

with open(CALIB_CAM2_JSON, "r") as f:
    calib2 = json.load(f)
K2 = np.array(calib2["camera_matrix"], dtype=np.float64)
dist2 = np.array(calib2["dist_coefficients"], dtype=np.float64)

img1_test = cv2.imread(IMG_CAM1_PATHS[0])
img2_test = cv2.imread(IMG_CAM2_PATHS[0])
if img1_test is None:
    raise FileNotFoundError(f"Could not read Cam1 calibration image: {IMG_CAM1_PATHS[0]}")
if img2_test is None:
    raise FileNotFoundError(f"Could not read Cam2 calibration image: {IMG_CAM2_PATHS[0]}")
h1, w1 = img1_test.shape[:2]
h2, w2 = img2_test.shape[:2]


# ==============================================================================
# CREATE CHARUCO BOARD
# ==============================================================================
dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)
board = cv2.aruco.CharucoBoard(
    size=(SQUARES_X, SQUARES_Y),
    squareLength=SQUARE_LENGTH_M,
    markerLength=MARKER_LENGTH_M,
    dictionary=dictionary,
)


# ==============================================================================
# CHARUCO DETECTOR (SUBPIXEL REFINEMENT & PARAMETERS)
# ==============================================================================
detector_params = cv2.aruco.DetectorParameters()
detector_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
detector_params.minMarkerPerimeterRate = 0.01  
detector_params.adaptiveThreshWinSizeMin = 3
detector_params.adaptiveThreshWinSizeMax = 23
detector_params.adaptiveThreshWinSizeStep = 10

charuco_params = cv2.aruco.CharucoParameters()
detector = cv2.aruco.CharucoDetector(
    board,
    charucoParams=charuco_params,
    detectorParams=detector_params
)


# ==============================================================================
# WORLD-FRAME FLIP
# ==============================================================================
def rotate_camera_pose_for_pose2sim(rvec, tvec):
    R, _ = cv2.Rodrigues(rvec)
    Rx = np.diag([1.0, -1.0, -1.0])
    R_new = R @ Rx          
    t_new = tvec.copy()
    rvec_new, _ = cv2.Rodrigues(R_new)
    return rvec_new, t_new


# Solve both cameras jointly using multi-set calibration
calib = calibrate_multiset(
    EXTRINSIC_SETS,
    {"Cam1": (K1, dist1), "Cam2": (K2, dist2)},
    board, detector,
)
rvec1, tvec1, C1 = calib["Cam1"]
rvec2, tvec2, C2 = calib["Cam2"]


# ==============================================================================
# EXPORT POSE2SIM CALIBRATION
# ==============================================================================
calib_toml_data = {
    "Cam1": {
        "name": "Cam1",
        "size": [w1, h1],
        "matrix": K1.tolist(),
        "distortions": dist1.flatten().tolist(),
        "rotation": rvec1.flatten().tolist(),
        "translation": tvec1.flatten().tolist(),
        "fisheye": False
    },
    "Cam2": {
        "name": "Cam2",
        "size": [w2, h2],
        "matrix": K2.tolist(),
        "distortions": dist2.flatten().tolist(),
        "rotation": rvec2.flatten().tolist(),
        "translation": tvec2.flatten().tolist(),
        "fisheye": False
    }
}

calib_path = Path("Calibration/Calib.toml")
with open(calib_path, "w") as f:
    toml.dump(calib_toml_data, f)


# ==============================================================================
# RUN POSE2SIM PIPELINE (pose -> SYNCHRONIZATION -> triangulation -> filtering)
# ==============================================================================
print("\n================================================")
print("RUNNING POSE2SIM PIPELINE")
print("================================================")

for stale_dir in ("pose-sync", "pose-associated"):
    if Path(stale_dir).exists():
        print(f"Removing stale folder from a previous run: {stale_dir}")
        shutil.rmtree(stale_dir)

Pose2Sim.poseEstimation(".")

print("\n------------------------------------------------")
print("SYNCHRONIZATION")
print("------------------------------------------------")
Pose2Sim.synchronization(SYNC_CONFIG)

if not Path("pose-sync").exists():
    raise RuntimeError(
        "Synchronization did not create the 'pose-sync' folder. Check the Pose2Sim log above."
    )

Pose2Sim.triangulation(".")
Pose2Sim.filtering(".")


# ==============================================================================
# READ TRC DATA & SETUP MAPPINGS
# ==============================================================================
trc_candidates = sorted(
    Path("pose-3d").glob("*_filt_butterworth.trc"),
    key=lambda p: p.stat().st_mtime,
    reverse=True
)
if not trc_candidates:
    trc_candidates = sorted(Path("pose-3d").glob("*.trc"), key=lambda p: p.stat().st_mtime, reverse=True)
if not trc_candidates:
    raise FileNotFoundError("Could not find any Pose2Sim TRC output in pose-3d.")
trc_file = trc_candidates[0]

with open(trc_file, "r") as f:
    lines = f.readlines()

marker_header_index = next(i for i, line in enumerate(lines) if line.startswith("Frame#\tTime"))
header = lines[marker_header_index].rstrip("\r\n").split("\t")
marker_names_raw = header[2:]
marker_names = [
    marker_names_raw[i].strip() if marker_names_raw[i].strip() else f"Marker_{i // 3 + 1}"
    for i in range(0, len(marker_names_raw), 3)
]

TRC_JOINT_MAP = {"R_Hip": "RHip", "L_Hip": "LHip", "R_Knee": "RKnee", "L_Knee": "LKnee"}
joint_columns = {}  
for marker_index, marker_name in enumerate(marker_names):
    for desired_name, trc_name in TRC_JOINT_MAP.items():
        if marker_name.lower() == trc_name.lower():
            start_col = 2 + marker_index * 3
            joint_columns[desired_name] = (start_col, start_col + 1, start_col + 2)
df_raw = pd.read_csv(trc_file, sep="\t", skiprows=marker_header_index + 2, header=None)

def bone_stats(a, b):
    d = np.array([np.linalg.norm(j[a] - j[b]) for j in frame_data.values() if a in j and b in j])
    if len(d) > 0:
        print(f"{a}-{b}: mean {d.mean():.3f} m | std {d.std()*100:.1f} cm | min {d.min():.3f} | max {d.max():.3f}")
    else:
        print(f"{a}-{b}: No valid tracking data found!")

def trc_to_calib_frame(pt):
    return np.array([pt[2], pt[0], pt[1]], dtype=np.float64)


frame_data = {}
distance_data = {}

for _, row in df_raw.iterrows():
    try:
        frame_num = int(float(row.iloc[0]))
    except Exception:
        continue
    frame_joints = {}
    frame_dists = {}
    for joint, cols in joint_columns.items():
        try:
            pt = np.array([float(row.iloc[cols[0]]), float(row.iloc[cols[1]]), float(row.iloc[cols[2]])], dtype=np.float64)
            if np.all(np.isfinite(pt)) and np.linalg.norm(pt) > 1e-8:
                pt = trc_to_calib_frame(pt)
                frame_joints[joint] = pt
                d1 = np.linalg.norm(pt - C1)
                d2 = np.linalg.norm(pt - C2)
                frame_dists[joint] = {"Cam1_m": d1, "Cam2_m": d2}
        except Exception:
            continue
    frame_data[frame_num] = frame_joints
    distance_data[frame_num] = frame_dists


# ==============================================================================
# SAVE DISTANCE CSV
# ==============================================================================
distance_rows = []
for frame_num in sorted(distance_data.keys()):
    row_data = {"Frame": frame_num}
    for joint, dists in distance_data[frame_num].items():
        row_data[f"{joint}_Cam1_m"] = dists["Cam1_m"]
        row_data[f"{joint}_Cam1_cm"] = dists["Cam1_m"] * 100.0
        row_data[f"{joint}_Cam2_m"] = dists["Cam2_m"]
        row_data[f"{joint}_Cam2_cm"] = dists["Cam2_m"] * 100.0
    distance_rows.append(row_data)

distance_df = pd.DataFrame(distance_rows)
distance_csv_path = Path(DISTANCE_CSV_PATH)
distance_df.to_csv(distance_csv_path, index=False)

print("\n================================================")
print("BONE LENGTH CHECK")
print("================================================")
bone_stats("R_Hip", "R_Knee")
bone_stats("L_Hip", "L_Knee")
bone_stats("R_Hip", "L_Hip")

# ==============================================================================
# REPROJECTION ANNOTATION FUNCTION
# ==============================================================================
def project_calib_point_to_camera(point_3d, rvec, tvec, K, dist):
    R, _ = cv2.Rodrigues(rvec)
    point_cam = R @ point_3d.reshape(3, 1) + tvec.reshape(3, 1)
    zero_vec = np.zeros((3, 1), dtype=np.float64)
    projected, _ = cv2.projectPoints(point_cam.reshape(1, 1, 3), zero_vec, zero_vec, K, dist)
    return projected[0, 0, 0], projected[0, 0, 1]

def annotate_video(video_path, output_path, camera_name, K_calib, dist, rvec, tvec,
                   frame_data, distance_data, frame_offset):
    cap = cv2.VideoCapture(video_path)
    video_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    video_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0

    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    writer = cv2.VideoWriter(output_path, fourcc, fps, (video_width, video_height))

    frame_index = 0

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        trc_frame_num = frame_index - frame_offset
        joints = frame_data.get(trc_frame_num, {})
        distances = distance_data.get(trc_frame_num, {})

        for joint in TARGET_JOINTS:
            if joint not in joints or joint not in distances:
                continue

            point_3d = joints[joint]
            u, v = project_calib_point_to_camera(point_3d, rvec, tvec, K_calib, dist)

            if not np.isfinite(u) or not np.isfinite(v):
                continue

            u_int, v_int = int(round(u)), int(round(v))
            if 0 <= u_int < video_width and 0 <= v_int < video_height:
                dist_m = distances[joint]["Cam1_m" if camera_name == "Cam1" else "Cam2_m"]

                cv2.circle(frame, (u_int, v_int), 1, (0, 255, 0), -1)
                cv2.circle(frame, (u_int, v_int), 3, (255, 255, 255), 2)

                text = f"{dist_m:.2f}m"
                cv2.putText(frame, text, (u_int + 12, v_int - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)

        writer.write(frame)
        frame_index += 1

    cap.release()
    writer.release()


# ==============================================================================
# PER-CAMERA FRAME OFFSETS FROM SYNCHRONIZATION
# ==============================================================================
def _frame_number(path):
    return int(re.split(r"(\d+)", path.name)[-2])

def _last_frame(base_dir, cam_name):
    cam_dir = next(
        (p for p in sorted(Path(base_dir).iterdir())
         if p.is_dir() and cam_name in p.name and "json" in p.name),
        None,
    )
    if cam_dir is None:
        raise FileNotFoundError(f"No json folder for {cam_name} in {base_dir}")
    frames = [_frame_number(f) for f in cam_dir.glob("*.json")]
    if not frames:
        raise FileNotFoundError(f"No json files in {cam_dir}")
    return max(frames)

def get_sync_offset(cam_name):
    return _last_frame("pose", cam_name) - _last_frame("pose-sync", cam_name)

sync_offsets = {cam: get_sync_offset(cam) for cam in CAM_NAMES}


annotate_video("videos/Cam1.mp4", ANNOTATED_CAM1_PATH, "Cam1", K1, dist1, rvec1, tvec1,
               frame_data, distance_data, sync_offsets["Cam1"])
annotate_video("videos/Cam2.mp4", ANNOTATED_CAM2_PATH, "Cam2", K2, dist2, rvec2, tvec2,
               frame_data, distance_data, sync_offsets["Cam2"])

print("\n============================================================")
print("PIPELINE COMPLETE")
print("============================================================")
print(f"Annotated videos saved to: {Path(ANNOTATED_CAM1_PATH).resolve()} & {Path(ANNOTATED_CAM2_PATH).resolve()}")
print(f"Distances CSV saved to:   {distance_csv_path.resolve()}")
print("============================================================")