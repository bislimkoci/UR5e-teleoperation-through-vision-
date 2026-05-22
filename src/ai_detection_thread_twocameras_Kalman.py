import threading
import time
import math
import cv2
import numpy as np
import mediapipe as mp

from mediapipe.tasks.python.core.base_options import BaseOptions
from mediapipe.tasks.python.vision import GestureRecognizer, GestureRecognizerOptions
from filterpy.kalman import KalmanFilter

class AI_detection_thread_twocameras_Kalman(threading.Thread):
    """
    Two-camera AI detection thread for hand tracking and gesture recognition.

    Features:
        - Opens two cameras (e.g., laptop camera and external webcam).
        - Detects the same hand in both video streams using MediaPipe.
        - Triangulates 3D hand landmarks if a stereo calibration file is provided.
        - Defaults to 2D estimation (with a depth heuristic) if uncalibrated.
        - Applies two parallel Kalman filters (a custom implementation and one via `filterpy`) 
          to smooth the 3D coordinates.
        - Interfaces with an external `control` object to drive a robot.
    """

    def __init__(
        self,
        control,
        cam_left: int = 0,
        cam_right: int = 6,
        show_camera: bool = True,
        calibration_file: str | None = None
    ):
        super().__init__()

        # --- Hardware & Core Config ---
        self.control = control
        self.cam_left = cam_left
        self.cam_right = cam_right
        self.show_camera = show_camera
        self.calibration_file = calibration_file
        self.running = True
        self.h = 1.0 / 15.0  # Target loop interval (15 FPS)

        # --- State Variables ---
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.points3D = None
        self.gesture = "None"
        
        # Locks for thread-safe data access
        self.coordinate_lock = threading.RLock()
        self.gesture_lock = threading.RLock()

        # --- Custom Kalman Filter Parameters ---
        self.coords_filt_k = np.zeros(6)
        self.coords_pred_k_1 = np.zeros(6)
        self.first_iteration = True

        # Load pre-calculated Kalman matrices
        kalman_data = np.load("Covariance_matrix_R2.npz")
        self.R2_kalman = kalman_data["R2"]
        self.L = kalman_data["L"]
        self.P = kalman_data["P"]
        self.Phi = kalman_data["Phi"]
        self.C = kalman_data["C"]
        self.GRG = kalman_data["GRG"]

        # --- FilterPy Kalman Filter Setup ---
        self.kf = KalmanFilter(dim_x=6, dim_z=3)
        self.kf.F = self.Phi           # State transition matrix
        self.kf.B = None               # Control input matrix
        self.kf.H = self.C             # Measurement function
        self.kf.Q = self.GRG           # Process noise covariance
        self.kf.R = self.R2_kalman     # Measurement noise covariance
        self.kf.x = np.zeros((6, 1))   # Initial state estimate
        self.kf.P = 1000 * np.eye(6)   # Initial covariance matrix (high uncertainty)

        # --- Logging Arrays ---
        self.raw_coordinates = np.array([0, 0, 0])
        self.Kalman_coordinates = np.array([0, 0, 0])
        self.Kalman_py_coordinates = np.array([0, 0, 0])

        # --- Camera Calibration ---
        self.has_stereo_calibration = False
        if self.calibration_file is not None:
            self.load_stereo_calibration(self.calibration_file)

        # --- MediaPipe Gesture Recognizers ---
        options_gesture = GestureRecognizerOptions(
            base_options=BaseOptions(model_asset_path="AI_models/gesture_recognizer.task"),
            num_hands=1
        )
        self.recognizer_left = GestureRecognizer.create_from_options(options_gesture)
        self.recognizer_right = GestureRecognizer.create_from_options(options_gesture)


    def load_stereo_calibration(self, calibration_file: str):
        """Loads intrinsic and extrinsic stereo camera parameters from an npz file."""
        data = np.load(calibration_file)

        self.K1, self.dist1 = data["K1"], data["dist1"]
        self.K2, self.dist2 = data["K2"], data["dist2"]
        self.R1, self.R2 = data["R1"], data["R2"]
        self.P1, self.P2 = data["P1"], data["P2"]
  
        self.has_stereo_calibration = True
        print(f"Stereo calibration loaded: {calibration_file}")


    def read_stereo(self, cap_left: cv2.VideoCapture, cap_right: cv2.VideoCapture):
        """
        Grabs and retrieves frames from both cameras synchronously.
        Returns: (success_bool, frame_left, frame_right)
        """
        # Grab frames first to minimize time delay between the two cameras
        ok_l = cap_left.grab()
        ok_r = cap_right.grab()

        if not ok_l or not ok_r:
            return False, None, None

        # Retrieve the grabbed frames
        ok_l, frame_l = cap_left.retrieve()
        ok_r, frame_r = cap_right.retrieve()

        if not ok_l or not ok_r:
            return False, None, None

        return True, frame_l, frame_r


    def configure_camera(self, cap: cv2.VideoCapture):
        """Configures the camera to the required resolution and format."""
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        cap.set(cv2.CAP_PROP_FPS, 30)


    def detect_hand(self, frame: np.ndarray, recognizer):
        """
        Processes a single frame to detect hand landmarks and gestures.
        Returns: (hand_landmarks, gesture_name) or None if no hand is found.
        """
        rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_frame)
        
        result = recognizer.recognize(mp_image)

        if not result.hand_landmarks:
            return None

        hand_landmarks = result.hand_landmarks[0]
        gesture_name = "None"

        if result.gestures and result.gestures[0]:
            gesture_name = result.gestures[0][0].category_name

        return hand_landmarks, gesture_name


    def landmarks_to_pixels(self, hand_landmarks, width: int, height: int) -> np.ndarray:
        """Converts normalized MediaPipe landmarks to absolute pixel coordinates."""
        pts = []

        for lm in hand_landmarks:
            x = lm.x * width
            y = lm.y * height
            pts.append([x, y])

        pts = np.array(pts, dtype=np.float32)

        # Return shape 2 x 21
        return pts.T # Return shape 2 x 21 for OpenCV triangulation


    def triangulate_hand_points(self, pts_left: np.ndarray, pts_right: np.ndarray) -> np.ndarray:
        """
        Triangulates 3D points from 2D stereo pixel coordinates.
        Returns: Transposed 4D array (x, y, z, w=1) normalized by the w-coordinate.
        """
        # Reshape for OpenCV distortion correction
        pts_left_input = pts_left.T.reshape(-1, 1, 2).astype(np.float32)
        pts_right_input = pts_right.T.reshape(-1, 1, 2).astype(np.float32)

        # Undistort and rectify points based on calibration matrices
        pts_left_rect = cv2.undistortPoints(pts_left_input, self.K1, self.dist1, R=self.R1, P=self.P1)
        pts_right_rect = cv2.undistortPoints(pts_right_input, self.K2, self.dist2, R=self.R2, P=self.P2)

        pts_left_rect = pts_left_rect.reshape(-1, 2).T
        pts_right_rect = pts_right_rect.reshape(-1, 2).T

        # Triangulate and normalize homogeneous coordinates
        points4D = cv2.triangulatePoints(self.P1, self.P2, pts_left_rect, pts_right_rect)
        points4D = points4D / points4D[3, :]

        return points4D.T


    def compute_depth(self, hand_landmarks, h: int, w: int) -> float:
        """Heuristic calculation for Z-depth based on the distance between wrist and middle finger."""
        p1 = hand_landmarks[0] # Wrist
        p2 = hand_landmarks[9] # Middle finger MCP

        min_dist = 50
        max_dist = 200

        x1, y1 = p1.x * w, p1.y * h
        x2, y2 = p2.x * w, p2.y * h

        dist = math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)

        # Normalize distance into a 0.0 to 1.0 depth score
        z = (dist - min_dist) / (max_dist - min_dist)
        return max(0.0, min(1.0, z))


    def draw_hand(self, frame: np.ndarray, hand_landmarks):
        """Draws hand landmarks and skeleton connections on a given frame."""
        h, w, _ = frame.shape
        points = []

        for lm in hand_landmarks:
            px, py = int(lm.x * w), int(lm.y * h)
            points.append((px, py))
            cv2.circle(frame, (px, py), 4, (0, 255, 0), -1)

        connections = [
            (0, 1), (1, 2), (2, 3), (3, 4),
            (0, 5), (5, 6), (6, 7), (7, 8),
            (0, 9), (9, 10), (10, 11), (11, 12),
            (0, 13), (13, 14), (14, 15), (15, 16),
            (0, 17), (17, 18), (18, 19), (19, 20)
        ]

        for start, end in connections:
            cv2.line(frame, points[start], points[end], (255, 0, 0), 2)


    def run(self):
        """Main thread loop for capturing, processing, tracking, and rendering."""
        print("Two-camera AI thread started")
        print(f"Left camera index: {self.cam_left} | Right camera index: {self.cam_right}")

        cap_left = cv2.VideoCapture(self.cam_left, cv2.CAP_V4L2)
        cap_right = cv2.VideoCapture(self.cam_right, cv2.CAP_V4L2)

        self.configure_camera(cap_left)
        self.configure_camera(cap_right)
        time.sleep(1) # Allow sensors to warm up

        if not cap_left.isOpened() or not cap_right.isOpened():
            print("ERROR: Cannot open one or both cameras")
            self.running = False
            return

        print("Both cameras opened successfully")

        while self.running:
            start_time = time.time()

            # 1. Read Frames
            ok, frame_l, frame_r = self.read_stereo(cap_left, cap_right)
            if not ok:
                print("WARNING: Failed to read stereo frames")
                continue

            # 2. Detect Hands
            result_left = self.detect_hand(frame_l, self.recognizer_left)
            result_right = self.detect_hand(frame_r, self.recognizer_right)

            # 3. Process Detections
            if result_left is not None and result_right is not None:
                landmarks_left, gesture_left = result_left
                landmarks_right, gesture_right = result_right

                self.draw_hand(frame_l, landmarks_left)
                self.draw_hand(frame_r, landmarks_right)

                h_l, w_l, _ = frame_l.shape
                h_r, w_r, _ = frame_r.shape

                # 3a. Update Coordinates based on Calibration State
                if self.has_stereo_calibration:
                    pts_left = self.landmarks_to_pixels(landmarks_left, w_l, h_l)
                    pts_right = self.landmarks_to_pixels(landmarks_right, w_r, h_r)

                    points3D = self.triangulate_hand_points(pts_left, pts_right)
                    
                    # Target specific landmark (index 0 / wrist used here based on previous code comment)
                    control_point = points3D[0, :3]
                    x, y, z = float(control_point[0]), float(control_point[1]), float(control_point[2])

                    with self.coordinate_lock:
                        self.x, self.y, self.z = x, y, z
                        self.points3D = points3D
                        
                        self.updateKalman()
                        
                        # Update filterpy Kalman Filter
                        meas_z = np.array([self.x, self.y, self.z])
                        if self.first_iteration:
                            self.kf.x = meas_z
                        self.kf.predict()
                        self.kf.update(meas_z)

                else:
                    # Fallback to 2D heuristic if uncalibrated
                    x = landmarks_left[9].x
                    y = landmarks_left[9].y
                    z = self.compute_depth(landmarks_left, h_l, w_l)

                    with self.coordinate_lock:
                        self.x, self.y, self.z = float(x), float(y), float(z)
                        self.points3D = None

                with self.gesture_lock:
                    self.gesture = gesture_left

                # 3b. Overlay Data (Valid Detection)
                x_filt, y_filt, z_filt = self.getKalmanEstimates_filterpy()
                cv2.putText(
                    frame_l,
                    f"L detected | x={x_filt:.3f}, y={y_filt:.3f}, z={z_filt:.3f}, gesture={self.gesture}",
                    (20, 40), 
                    cv2.FONT_HERSHEY_SIMPLEX, 
                    0.55, 
                    (0, 255, 0), 
                    2
                )
                cv2.putText(frame_r, 
                            "R detected", 
                            (20, 40), 
                            cv2.FONT_HERSHEY_SIMPLEX, 
                            0.55, 
                            (0, 255, 0), 
                            2
                        )

            else:
                # 4. Handle Missing Detections (Use Kalman Prediction)
                with self.gesture_lock:
                    self.gesture = "None"
                    
                with self.coordinate_lock:
                    self.x, self.y, self.z = self.coords_pred_k_1[0], self.coords_pred_k_1[1], self.coords_pred_k_1[2]
                    self.points3D = None
                    self.updateKalman()
                    
                    # Predict filterpy without updating measurement
                    self.kf.predict()
                    x_py, y_py, z_py = self.getKalmanEstimates_filterpy()
                
                # 4a. Overlay Data (Estimation)
                cv2.putText(
                    frame_l,
                    f"Kalman est. | x={x_py:.3f}, y={y_py:.3f}, z={z_py:.3f}, gesture={self.gesture}",
                    (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2
                )
                cv2.putText(frame_r, "Kalman est.", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
                
                # 4b. Logging Data
                x, y, z = self.get_coordinates()
                x_kal, y_kal, z_kal = self.getKalmanEstimates()
                x_kal_py, y_kal_py, z_kal_py = self.getKalmanEstimates_filterpy()

                self.raw_coordinates = np.vstack((self.raw_coordinates, np.array([x, y, z])))
                self.Kalman_coordinates = np.vstack((self.Kalman_coordinates, np.array([x_kal, y_kal, z_kal])))
                self.Kalman_py_coordinates = np.vstack((self.Kalman_py_coordinates, np.array([x_kal_py, y_kal_py, z_kal_py])))

            # 5. Display Streams
            if self.show_camera:
                cv2.imshow("Left Camera / Laptop", frame_l)
                cv2.imshow("Right Camera / C920", frame_r)

                # Exit loop if 'Esc' is pressed
                if cv2.waitKey(1) & 0xFF == 27:
                    self.running = False
                    break
            
            # 6. Command the Robot
            self.control.move_robot(self)

            # 7. Maintain Target FPS
            elapsed = time.time() - start_time
            sleep_time = self.h - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

        # --- Teardown ---
        cap_left.release()
        cap_right.release()
        cv2.destroyAllWindows()
        print("Two-camera AI thread stopped")
        
        # Save logged tracking samples
        np.savez(
            "Coord_samples_moving1.npz",
            raw_coordinates=self.raw_coordinates,
            Kalman_coordinates=self.Kalman_coordinates,
            Kalman_py_coordinates=self.Kalman_py_coordinates # Corrected variable passing bug from original script
        )

    # --- Data Accessors ---

    def get_coordinates(self):
        with self.coordinate_lock:
            return self.x, self.y, self.z

    def get_points3D(self):
        with self.coordinate_lock:
            return self.points3D

    def get_gesture(self):
        with self.gesture_lock:
            return self.gesture

    def stop(self):
        """Signals the main loop to safely terminate."""
        self.running = False

    # --- Kalman Filtering Functions ---

    def updateKalman(self):
        """Updates the custom Kalman filter matrices based on current coordinate observations."""
        with self.coordinate_lock:
            if self.first_iteration:
                self.coords_filt_k = np.array([self.x, self.y, self.z, 0, 0, 0])
                self.coords_pred_k_1 = self.Phi @ self.coords_filt_k
                self.first_iteration = False
                return
            
            y = np.array([self.x, self.y, self.z])
            coords_pred_k_1_temp = self.coords_pred_k_1.copy()

            self.coords_filt_k = coords_pred_k_1_temp + self.L @ (y - self.C @ coords_pred_k_1_temp)
            self.coords_pred_k_1 = self.Phi @ self.coords_filt_k

    def getKalmanEstimates(self):
        """Retrieves the smoothed (x, y, z) output from the custom Kalman filter."""
        with self.coordinate_lock:
            return tuple(self.coords_filt_k[:3])
    
    def getKalmanEstimates_filterpy(self):
        """Retrieves the smoothed (x, y, z) output from the filterpy Kalman filter."""
        with self.coordinate_lock:
            return tuple(self.kf.x[:3, 0])