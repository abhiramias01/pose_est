# 2 cam input, triangulation and calculating distance from each cam lens to charuco center


import cv2
import numpy as np
import json

def setup_charuco_board():
    """Defines the ChArUco board parameters. Match these to your physical board."""
    squares_x = 8
    squares_y = 7
    square_length = 0.0345  
    marker_length = 0.0205 
    
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)
    board = cv2.aruco.CharucoBoard((squares_x, squares_y), square_length, marker_length, dictionary)
    return board

def load_and_rescale_camera_params(json_path, scale_factor=1.0):
    """
    Loads camera matrix (K) and distortion coefficients from JSON,
    and rescales K if a scale_factor (e.g., 1.5) is applied to the image.
    Note: Distortion coefficients (dist) do NOT change when rescaling images.
    """
    with open(json_path, 'r') as f:
        data = json.load(f)
    
    K = np.array(data["camera_matrix"], dtype=np.float64)
    dist = np.array(data["dist_coefficients"], dtype=np.float64)
    
    if scale_factor != 1.0:
        # Scale focal lengths (fx, fy) and principal point (cx, cy)
        K[0, 0] *= scale_factor  # fx
        K[1, 1] *= scale_factor  # fy
        K[0, 2] *= scale_factor  # cx
        K[1, 2] *= scale_factor  # cy
        
    return K, dist

def calculate_distance_triangulation(img1, img2, K1, dist1, K2, dist2, board):
    gray1 = cv2.cvtColor(img1, cv2.COLOR_BGR2GRAY)
    gray2 = cv2.cvtColor(img2, cv2.COLOR_BGR2GRAY)
    
    # Configure detector parameters to be more sensitive to smaller boards
    detector_params = cv2.aruco.DetectorParameters()
    detector_params.minMarkerPerimeterRate = 0.01 
    
    refinement_params = cv2.aruco.CharucoParameters()
    detector = cv2.aruco.CharucoDetector(board, charucoParams=refinement_params, detectorParams=detector_params)
    
    # Detect ChArUco board corners
    corners1, ids1, _, _ = detector.detectBoard(gray1)
    corners2, ids2, _, _ = detector.detectBoard(gray2)
    
    if corners1 is None or corners2 is None or ids1 is None or ids2 is None:
        print("Could not detect enough markers in one or both images.")
        print(f"Cam 1 detected corners: {0 if ids1 is None else len(ids1)}")
        print(f"Cam 2 detected corners: {0 if ids2 is None else len(ids2)}")
        return None
        
    # 1. Estimate individual PnP poses to find camera positions relative to the board
    success1, rvec1, tvec1 = cv2.aruco.estimatePoseCharucoBoard(corners1, ids1, board, K1, dist1, None, None)
    success2, rvec2, tvec2 = cv2.aruco.estimatePoseCharucoBoard(corners2, ids2, board, K2, dist2, None, None)
    
    if not (success1 and success2):
        print("PnP estimation failed for one of the cameras.")
        return None

    # Convert rotation vectors to rotation matrices
    R1, _ = cv2.Rodrigues(rvec1)
    R2, _ = cv2.Rodrigues(rvec2)
    
    # 2. Compute relative extrinsics between Camera 1 and Camera 2
    R_rel = R2 @ R1.T
    T_rel = tvec2 - R_rel @ tvec1

    # 3. Find common ChArUco corner IDs detected by both cameras
    ids1 = ids1.flatten()
    ids2 = ids2.flatten()
    common_ids = np.intersect1d(ids1, ids2)
    
    if len(common_ids) < 4:
        print(f"Not enough common corners for triangulation. Found only {len(common_ids)} common IDs.")
        return None
        
    pts1, pts2 = [], []
    for cid in common_ids:
        idx1 = np.where(ids1 == cid)[0][0]
        idx2 = np.where(ids2 == cid)[0][0]
        pts1.append(corners1[idx1])
        pts2.append(corners2[idx2])
        
    pts1 = np.array(pts1).reshape(-1, 2)
    pts2 = np.array(pts2).reshape(-1, 2)
    
    # Undistort points
    pts1_ud = cv2.undistortPoints(pts1, K1, dist1, P=K1).reshape(-1, 2)
    pts2_ud = cv2.undistortPoints(pts2, K2, dist2, P=K2).reshape(-1, 2)
    
    # 4. Build Projection Matrices
    P1 = K1 @ np.hstack((np.eye(3), np.zeros((3, 1))))
    P2 = K2 @ np.hstack((R_rel, T_rel))
    
    # 5. Triangulate points
    points_4d = cv2.triangulatePoints(P1, P2, pts1_ud.T, pts2_ud.T)
    points_3d = (points_4d[:3] / points_4d[3]).T  # Convert homogeneous to 3D
    
    # 6. Calculate board center in Camera 1's frame
    board_center_3d = np.mean(points_3d, axis=0)
    
    # Distances to board center
    dist_cam1 = np.linalg.norm(board_center_3d)
    
    # Camera 2 position relative to Camera 1 frame, then distance to center
    cam2_origin_cam1 = -R_rel.T @ T_rel
    dist_cam2 = np.linalg.norm(board_center_3d - cam2_origin_cam1.flatten())
    
    return {'cam1': dist_cam1, 'cam2': dist_cam2}


if __name__ == "__main__":
    board = setup_charuco_board()
    
    # Set scale factor > 1.0 to upscale/zoom the image digitally (e.g., 1.5 or 2.0)
    scale_factor = 1.5  

    # Load and scale intrinsics matching the scale factor
    K1, dist1 = load_and_rescale_camera_params("aliya_2m_3840x2160.json", scale_factor=scale_factor)
    K2, dist2 = load_and_rescale_camera_params("abhi_2m_3840x2160.json", scale_factor=scale_factor)
    
    # Load images
    img1_path = r"c:\Users\Genrobotics\Downloads\aliya_charuco_2m.png"
    img2_path = r"c:\Users\Genrobotics\Downloads\abhi_charuco_2m.jpg"
    
    img1 = cv2.imread(img1_path)
    img2 = cv2.imread(img2_path)
    
    if img1 is None or img2 is None:
        print("Error: Could not load one or both images. Check file paths.")
        exit()

    # Upscale images using cubic interpolation for smoother zoomed edges
    if scale_factor != 1.0:
        img1 = cv2.resize(img1, (0, 0), fx=scale_factor, fy=scale_factor, interpolation=cv2.INTER_CUBIC)
        img2 = cv2.resize(img2, (0, 0), fx=scale_factor, fy=scale_factor, interpolation=cv2.INTER_CUBIC)
    
    # Run Triangulation Method
    distances = calculate_distance_triangulation(img1, img2, K1, dist1, K2, dist2, board)
    print("Camera Distances via Triangulation:", distances)