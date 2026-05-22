import threading
import time
import cv2
import numpy as np
import mediapipe as mp

from mediapipe.tasks.python.core.base_options import BaseOptions
from mediapipe.tasks.python.vision import GestureRecognizer, GestureRecognizerOptions

# Import the refactored external modules
from kalman_tracker import DualKalmanTracker
from stereo_vision import StereoCamera

class AI_detection_thread_twocameras_Kalman(threading.Thread):
    """
    Two-camera AI detection thread.
    Handles I/O, runs inference, and coordinates the tracking and vision modules.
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
        self.running = True
        self.h = 1.0 / 15.0  # Target loop interval (15 FPS)

        # --- External Sub-modules ---
        self.tracker = DualKalmanTracker()
        self.stereo = StereoCamera(calibration_file)

        # --- State Variables ---
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.points3D = None
        self.gesture = "None"
        
        # Locks for thread-safe data access
        self.coordinate_lock = threading.RLock()
        self.gesture_lock = threading.RLock()

        # --- Logging Arrays ---
        self.raw_coordinates = np.array([0, 0, 0])
        self.Kalman_coordinates = np.array([0, 0, 0])
        self.Kalman_py_coordinates = np.array([0, 0, 0])

        # --- MediaPipe Gesture Recognizers ---
        options_gesture = GestureRecognizerOptions(
            base_options=BaseOptions(model_asset_path="AI_models/gesture_recognizer.task"),
            num_hands=1
        )
        self.recognizer_left = GestureRecognizer.create_from_options(options_gesture)
        self.recognizer_right = GestureRecognizer.create_from_options(options_gesture)

    def read_stereo(self, cap_left: cv2.VideoCapture, cap_right: cv2.VideoCapture):
        """Grabs and retrieves frames from both cameras synchronously."""
        ok_l = cap_left.grab()
        ok_r = cap_right.grab()

        if not ok_l or not ok_r:
            return False, None, None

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
        """Processes a single frame to detect hand landmarks and gestures."""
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

            ok, frame_l, frame_r = self.read_stereo(cap_left, cap_right)
            if not ok:
                print("WARNING: Failed to read stereo frames")
                continue

            result_left = self.detect_hand(frame_l, self.recognizer_left)
            result_right = self.detect_hand(frame_r, self.recognizer_right)

            if result_left is not None and result_right is not None:
                landmarks_left, gesture_left = result_left
                landmarks_right, gesture_right = result_right

                self.draw_hand(frame_l, landmarks_left)
                self.draw_hand(frame_r, landmarks_right)

                h_l, w_l, _ = frame_l.shape
                h_r, w_r, _ = frame_r.shape

                # 1. Update Coordinates based on Calibration State
                if self.stereo.has_calibration:
                    pts_left = self.stereo.landmarks_to_pixels(landmarks_left, w_l, h_l)
                    pts_right = self.stereo.landmarks_to_pixels(landmarks_right, w_r, h_r)
                    points3D = self.stereo.triangulate(pts_left, pts_right)
                    
                    # Target specific landmark
                    control_point = points3D[0, :3]
                    x, y, z = float(control_point[0]), float(control_point[1]), float(control_point[2])

                    with self.coordinate_lock:
                        self.x, self.y, self.z = x, y, z
                        self.points3D = points3D
                        self.tracker.update(self.x, self.y, self.z)
                else:
                    # Fallback to 2D heuristic if uncalibrated
                    x, y = landmarks_left[9].x, landmarks_left[9].y
                    z = self.stereo.compute_fallback_depth(landmarks_left, h_l, w_l)

                    with self.coordinate_lock:
                        self.x, self.y, self.z = float(x), float(y), float(z)
                        self.points3D = None
                        # We don't run 2D coordinates through the 3D tracker matrix in this state

                with self.gesture_lock:
                    self.gesture = gesture_left

                # 2. Overlay Data (Valid Detection)
                x_filt, y_filt, z_filt = self.getKalmanEstimates_filterpy()
                cv2.putText(
                    frame_l,
                    f"L detected | x={x_filt:.3f}, y={y_filt:.3f}, z={z_filt:.3f}, gesture={self.gesture}",
                    (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2
                )
                cv2.putText(frame_r, "R detected", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)

            else:
                # 3. Handle Missing Detections (Use Kalman Prediction)
                with self.gesture_lock:
                    self.gesture = "None"
                    
                with self.coordinate_lock:
                    self.tracker.predict_only()
                    pred_x, pred_y, pred_z = self.tracker.get_prediction()
                    self.x, self.y, self.z = float(pred_x), float(pred_y), float(pred_z)
                    self.points3D = None
                
                # 4. Overlay Data (Estimation)
                x_py, y_py, z_py = self.getKalmanEstimates_filterpy()
                cv2.putText(
                    frame_l,
                    f"Kalman est. | x={x_py:.3f}, y={y_py:.3f}, z={z_py:.3f}, gesture={self.gesture}",
                    (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2
                )
                cv2.putText(frame_r, "Kalman est.", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
                
                # 5. Logging Data
                x, y, z = self.get_coordinates()
                x_kal, y_kal, z_kal = self.getKalmanEstimates()
                x_kal_py, y_kal_py, z_kal_py = self.getKalmanEstimates_filterpy()

                self.raw_coordinates = np.vstack((self.raw_coordinates, np.array([x, y, z])))
                self.Kalman_coordinates = np.vstack((self.Kalman_coordinates, np.array([x_kal, y_kal, z_kal])))
                self.Kalman_py_coordinates = np.vstack((self.Kalman_py_coordinates, np.array([x_kal_py, y_kal_py, z_kal_py])))

            # 6. Display Streams
            if self.show_camera:
                cv2.imshow("Left Camera / Laptop", frame_l)
                cv2.imshow("Right Camera / C920", frame_r)

                if cv2.waitKey(1) & 0xFF == 27: # Exit on 'Esc'
                    self.running = False
                    break
            
            # 7. Command the Robot
            self.control.move_robot(self)

            # 8. Maintain Target FPS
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
            Kalman_py_coordinates=self.Kalman_py_coordinates 
        )

    # ==========================================
    # DATA ACCESSORS (Backward Compatibility)
    # ==========================================

    def stop(self):
        """Signals the main loop to safely terminate."""
        self.running = False

    def get_coordinates(self):
        with self.coordinate_lock:
            return self.x, self.y, self.z

    def get_points3D(self):
        with self.coordinate_lock:
            return self.points3D

    def get_gesture(self):
        with self.gesture_lock:
            return self.gesture

    def updateKalman(self):
        """Wrapper to manually trigger the Kalman update if called externally."""
        with self.coordinate_lock:
            self.tracker.update(self.x, self.y, self.z)

    def getKalmanEstimates(self):
        """Retrieves the smoothed output from the custom Kalman filter."""
        with self.coordinate_lock:
            return self.tracker.get_custom_estimate()
    
    def getKalmanEstimates_filterpy(self):
        """Retrieves the smoothed output from the filterpy Kalman filter."""
        with self.coordinate_lock:
            return self.tracker.get_filterpy_estimate()