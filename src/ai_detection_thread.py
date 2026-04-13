import threading
import cv2
import mediapipe as mp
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

        self.h = 1/30

        #Locks so no race conditions
        self.lock = threading.RLock()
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
                    h, w, _ = frame.shape
                    x = hand_landmarks[9].x
                    y = hand_landmarks[9].y

                    z = self.compute_depth(hand_landmarks, h, w)

                    #Safe update
                    with self.lock:
                        self.x = x
                        self.y = y
                        self.z = z
                        self.gesture = gesture_name
            else:
                with self.lock:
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

    def get_data(self):
        """Safe read from other threads"""
        with self.lock:
            return self.x, self.y, self.z, self.gesture

    def stop(self):
        self.running = False


    def compute_depth(self, hand_landmarks, h, w):
        # WRIST = 0, MIDDLE_FINGER_MCP = 9
        p1 = hand_landmarks[0]
        p2 = hand_landmarks[9]

        min_dist = 50
        max_dist = 300

        x1, y1 = p1.x * w, p1.y * h
        x2, y2 = p2.x * w, p2.y * h

        # distance
        dist = math.sqrt((x2 - x1)**2 + (y2 - y1)**2)

        # map to depth. OBS!! NEEDS TO BE TUNED FOR FUTURE USES
        z = (dist - min_dist) / (max_dist - min_dist)   # normalize
        z = max(0, min(1, z))          # clamp

        return z
    

    
