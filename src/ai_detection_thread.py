import threading
import cv2
import mediapipe as mp

from mediapipe.tasks.python import vision
from mediapipe.tasks.python.core.base_options import BaseOptions
from mediapipe.tasks.python.vision import GestureRecognizer, GestureRecognizerOptions


class AI_detection_thread(threading.Thread):

    def __init__(self):
        super().__init__()

        #NEED TO FIX LATER SO IT STARTS THE SAME AS ROBOT!!!!!
        self.x = 0
        self.y = 0
        self.z = 0
        self.gesture = None

        #Locks so no race conditions
        self.lock = threading.RLock()
        self.running = True

        # Load model
        options = GestureRecognizerOptions(
            base_options=BaseOptions(model_asset_path="src/AI_models/gesture_recognizer.task"),
            num_hands=1
        )
        self.recognizer = GestureRecognizer.create_from_options(options)

    def run(self):
        print("AI thread started")

        cap = cv2.VideoCapture(0)

        #OBS need to add time so it sleeps if it is too fast for each frame! Or if we want to do 10 fps instead of 30 etc

        while self.running and cap.isOpened():
            success, frame = cap.read()
            if not success:
                continue

            rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_frame)

            result = self.recognizer.recognize(mp_image)

            if result.gestures:
                gestures = result.gestures[0]
                if gestures:
                    top = gestures[0]

                    gesture_name = top.category_name

                    #OBS!!!!
                    #What I can see we can only track the wrist with the gesture model
                    #There is another model I can push up and use instead that tracks different parts of the hand if we want that instead

                    # Get position from middle of the hand landmark
                    hand_landmarks = result.hand_landmarks[0]
                    h, w, _ = frame.shape
                    x = int(hand_landmarks[0].x * w)
                    y = int(hand_landmarks[0].y * h)

                    #THIS NEED TO BE FIXED IDK HOW YET WE WILL SEE
                    z = hand_landmarks[0].z

                    #Safe update
                    with self.lock:
                        self.x = x
                        self.y = y
                        self.z = z
                        self.gesture = gesture_name

            # Optional: show camera
            cv2.imshow("AI Thread", frame)
            if cv2.waitKey(1) & 0xFF == 27:
                break

        cap.release()
        cv2.destroyAllWindows()

    def get_data(self):
        """Safe read from other threads"""
        with self.lock:
            return self.x, self.y, self.z, self.gesture

    def stop(self):
        self.running = False
    

    
