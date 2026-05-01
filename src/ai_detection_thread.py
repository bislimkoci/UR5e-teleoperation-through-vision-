import threading
import cv2
import mediapipe as mp
import numpy as np

import math
import time

from mediapipe.tasks.python import vision
from mediapipe.tasks.python.core.base_options import BaseOptions
from mediapipe.tasks.python.vision import GestureRecognizer, GestureRecognizerOptions


class AI_detection_thread(threading.Thread):
    """
    AI thread

    This thread is suppose to start the camera and for every picture use the mediapipe
    ai model to detect hand position in x and y (image coordinates) and z. 
    The z value is calculated by taking two same points on the hand and calculate the distance and normalize it.

    There is a function to connect to a camera through the network by using the App IP Webcam on playstore. 
    Set variable ip to the same ip as the one given in the app. So set up the camera server first!

    """


    def __init__(self, ip : str = None):
        """
        Parameters
        ----------
        x : float
            x value of middle of hand (normalized)
        y : float
            y value of middle of hand (normalized) 
        z : float
            z value of middle of hand (normalized)
        gesture : string
            the last seen gesture

        h : float
            interval time, desired fps

        lock : RLock
            lock to keep it thread safe
        running : bool
            to keep running
        ip : str
            default None. If None - uses built in camera. Otherwise a string given by the app IP Webcam and will automatically connect to the camera
        recognizer : Any
            the ai model
        """


        super().__init__()

        #NEED TO FIX LATER SO IT STARTS THE SAME AS ROBOT!!!!!
        self.x = 0
        self.y = 0
        self.z = 0
        self.gesture = None

        # TESTING
        #self.z_min = float("inf")
        #self.z_max = float("-inf")

        self.h = 1/15

        #Locks so no race conditions
        self.coordinate_lock = threading.RLock()
        self.gesture_lock = threading.RLock()
        self.running = True

        self.ip = ip

        # Load model
        options_gesture = GestureRecognizerOptions(
            base_options=BaseOptions(model_asset_path="src/AI_models/gesture_recognizer.task"),
            num_hands=1
        )
     

        self.recognizer = GestureRecognizer.create_from_options(options_gesture)

    def run(self):
        print("AI thread started")


        if (self.ip != None):
            cap = cv2.VideoCapture(f"http://{self.ip}:8080/video")
            print(f"http://{self.ip}:8080/video")
        else:
            cap = cv2.VideoCapture(0)


        while self.running and cap.isOpened():

            t = time.time()

            success, frame = cap.read()
            if not success:
                continue

            rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_frame)

            result_gesture = self.recognizer.recognize(mp_image)

            if result_gesture.gestures and result_gesture.hand_landmarks:
                
                                
                gestures = result_gesture.gestures[0]
                if gestures:
                    top = gestures[0]
                    gesture_name = top.category_name

                    # Get position from middle of the hand landmark
                    hand_landmarks = result_gesture.hand_landmarks[0]

                    self.draw_hand(frame, hand_landmarks)

                    h, w, _ = frame.shape
                    x = hand_landmarks[9].x
                    y = hand_landmarks[9].y

                    z = self.compute_depth(hand_landmarks, h, w)

                    #Safe update
                    with self.coordinate_lock, self.gesture_lock:
                        self.x = x
                        self.y = y
                        self.z = z
                        self.gesture = gesture_name
            else:
                with self.gesture_lock:
                    self.gesture = "None"

            # Optional: show camera
            cv2.imshow("AI Thread", frame)
            if cv2.waitKey(1) & 0xFF == 27:
                break
            
            t = t + self.h
            duration = t - time.time()
            if duration > 0:
                time.sleep(duration)

        cap.release()
        cv2.destroyAllWindows()

    def get_coordinates(self):
        """Safe read from other threads"""
        with self.coordinate_lock:
            return self.x, self.y, self.z
    
    def get_gesture(self):
        with self.gesture_lock:
            return self.gesture

    def stop(self):
        self.running = False

    def compute_depth(self, hand_landmarks, h, w):
        # WRIST = 0, MIDDLE_FINGER_MCP = 9
        p1 = hand_landmarks[0]
        p2 = hand_landmarks[9]

        min_dist = 50
        max_dist = 200

        x1, y1 = p1.x * w, p1.y * h
        x2, y2 = p2.x * w, p2.y * h

        # distance
        dist = math.sqrt((x2 - x1)**2 + (y2 - y1)**2)

        # map to depth. OBS!! NEEDS TO BE TUNED FOR FUTURE USES
        z = (dist - min_dist) / (max_dist - min_dist)   # normalize
        z = max(0, min(1, z))          # clamp

        return z 
    
    def draw_hand(self, frame, hand_landmarks):
        h, w, _ = frame.shape

        # Convert landmarks to pixel coordinates
        points = []
        for lm in hand_landmarks:
            px = int(lm.x * w)
            py = int(lm.y * h)
            points.append((px, py))

            # Draw each point
            cv2.circle(frame, (px, py), 4, (0, 255, 0), -1)

        # Define hand connections (same as MediaPipe)
        connections = [
            # Thumb
            (0,1),(1,2),(2,3),(3,4),
            # Index
            (0,5),(5,6),(6,7),(7,8),
            # Middle
            (0,9),(9,10),(10,11),(11,12),
            # Ring
            (0,13),(13,14),(14,15),(15,16),
            # Pinky
            (0,17),(17,18),(18,19),(19,20)
        ]

        # Draw lines
        for start, end in connections:
            cv2.line(frame, points[start], points[end], (255, 0, 0), 2)

    def project(p, a, b): # TESTING
        a = np.array(a)
        b = np.array(b)
        p = np.array(p)

        ab = b - a
        ab = ab / (np.linalg.norm(ab) + 1e-6)

        return np.dot(p - a, ab)
    

    def compute_depth_linnea(self, hand_landmarks, h, w):

        pts = np.array([(lm.x * w, lm.y * h) for lm in hand_landmarks], dtype=np.float32)

        # 2D image points (MCP + wrist)
        image_points = np.array([
            pts[0],   # wrist
            pts[5],   # index MCP
            pts[9],   # middle MCP
            pts[13],  # ring MCP
            pts[17],  # pinky MCP
        ], dtype=np.float32)

        # Simple 3D hand model (relative structure only)
        model_points = np.array([
            [0, 0, 0],      # wrist
            [-1, 1, 0],     # index MCP
            [0, 1, 0],      # middle MCP
            [1, 1, 0],      # ring MCP
            [2, 1, 0],      # pinky MCP
        ], dtype=np.float32)

        fx = fy = w
        cx = w / 2
        cy = h / 2

        camera_matrix = np.array([
            [fx, 0, cx],
            [0, fy, cy],
            [0,  0,  1]
        ], dtype=np.float32)

        dist_coeffs = np.zeros((4, 1))

        success, rvec, tvec = cv2.solvePnP(
            model_points,
            image_points,
            camera_matrix,
            dist_coeffs,
            flags=cv2.SOLVEPNP_ITERATIVE
        )

        if not success:
            return None

        # THIS is your depth
        z = tvec[2][0]

        self.z_min = min(self.z_min, z)
        self.z_max = max(self.z_max, z)

        z_norm = self.normalize_depth(z)

        return z_norm
    
    def normalize_depth(self, z):
        if self.z_max - self.z_min < 1e-6:
            return 0.0  # not enough data yet

        z_norm = (z - self.z_min) / (self.z_max - self.z_min)
        return max(0.0, min(1.0, z_norm))
