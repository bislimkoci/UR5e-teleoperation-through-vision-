import cv2
import numpy as np
import math

class StereoCamera:
    """Handles 3D triangulation and fallback depth heuristics for two cameras."""
    def __init__(self, calibration_file: str | None = None):
        self.has_calibration = False
        
        if calibration_file is not None:
            self.load_calibration(calibration_file)

    def load_calibration(self, calibration_file: str):
        """Loads intrinsic and extrinsic stereo camera parameters from an npz file."""
        data = np.load(calibration_file)
        self.K1, self.dist1 = data["K1"], data["dist1"]
        self.K2, self.dist2 = data["K2"], data["dist2"]
        self.R1, self.R2 = data["R1"], data["R2"]
        self.P1, self.P2 = data["P1"], data["P2"]
        self.has_calibration = True
        print(f"Stereo calibration loaded: {calibration_file}")

    def triangulate(self, pts_left: np.ndarray, pts_right: np.ndarray) -> np.ndarray:
        """
        Triangulates 3D points from 2D stereo pixel coordinates.
        Returns: Transposed 4D array (x, y, z, w=1) normalized by the w-coordinate.
        """
        if not self.has_calibration:
            raise ValueError("Cannot triangulate without calibration file.")
            
        # Reshape for OpenCV distortion correction
        pts_left_input = pts_left.T.reshape(-1, 1, 2).astype(np.float32)
        pts_right_input = pts_right.T.reshape(-1, 1, 2).astype(np.float32)

        # Undistort and rectify points based on calibration matrices
        pts_left_rect = cv2.undistortPoints(pts_left_input, self.K1, self.dist1, R=self.R1, P=self.P1)
        pts_right_rect = cv2.undistortPoints(pts_right_input, self.K2, self.dist2, R=self.R2, P=self.P2)

        # Triangulate and normalize homogeneous coordinates
        points4D = cv2.triangulatePoints(
            self.P1, self.P2, 
            pts_left_rect.reshape(-1, 2).T, 
            pts_right_rect.reshape(-1, 2).T
        )
        return (points4D / points4D[3, :]).T

    @staticmethod
    def landmarks_to_pixels(hand_landmarks, width: int, height: int) -> np.ndarray:
        """Converts normalized MediaPipe landmarks to absolute pixel coordinates."""
        pts = [[lm.x * width, lm.y * height] for lm in hand_landmarks]
        return np.array(pts, dtype=np.float32).T 

    @staticmethod
    def compute_fallback_depth(hand_landmarks, h: int, w: int) -> float:
        """Heuristic calculation for Z-depth based on the distance between wrist and middle finger."""
        p1 = hand_landmarks[0] # Wrist
        p2 = hand_landmarks[9] # Middle finger MCP

        min_dist = 50
        max_dist = 200

        # Calculate Euclidean distance in pixels
        x1, y1 = p1.x * w, p1.y * h
        x2, y2 = p2.x * w, p2.y * h
        dist = math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)

        # Normalize distance into a 0.0 to 1.0 depth score
        z = (dist - min_dist) / (max_dist - min_dist)
        return max(0.0, min(1.0, z))