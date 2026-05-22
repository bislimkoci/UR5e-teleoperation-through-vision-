"""
Calibrate the cameras before running this program. The purpose is to calculate the
covariance matrix of the position R2 which is used in the Kalman filter. You must 
hold the hand completely still in front of the camera for the whole duration as it's
meant to capture measurement noise, not "hand noise".
"""

import os
import time

import ai_detection_thread_twocameras_Kalman as ai
import filter_regulator_controller_thread as fc
import numpy as np

import numpy as np
# Just to solve the Riccati equation with my own implementation
from scipy.linalg import solve_discrete_are

#Kalman library
from filterpy.kalman import KalmanFilter


print("CWD:", os.getcwd())


if __name__ == "__main__":

    ai_thread = ai.AI_detection_thread_twocameras_Kalman(
        cam_left=0,      # laptop camera
        cam_right=4,     # external C920
        show_camera=True,
        calibration_file="stereo_calibration.npz"   # 先不做3D标定；之后改成 "stereo_calibration.npz"
    )

    ai_thread.start()
    time.sleep(10)

    measure_time = 40 # seconds
    start_time = time.time()

    raw_coordinates = np.array([0,0,0])
    Kalman_coordinates = np.array([0,0,0])
    Kalman_py_coordinates = np.array([0,0,0])

    h = ai_thread.h

    while (time.time() - start_time) < measure_time:
        x, y, z = ai_thread.get_coordinates()
        x_kal, y_kal, z_kal = ai_thread.getKalmanEstimates()
        x_kal_py, y_kal_py, z_kal_py = ai_thread.getKalmanEstimates_filterpy()

        raw_coordinates = np.vstack((raw_coordinates, np.array([x,y,z])))
        Kalman_coordinates = np.vstack((Kalman_coordinates, np.array([x_kal,y_kal,z_kal])))
        Kalman_py_coordinates = np.vstack((Kalman_py_coordinates, np.array([x_kal_py,y_kal_py,z_kal_py])))
        time.sleep(h)
    
    
   
    np.savez(
        "Coord_samples_moving.npz",
        raw_coordinates = raw_coordinates,
        Kalman_coordinates = Kalman_coordinates,
        Kalman_py_coordinates = Kalman_coordinates
    )

    ai_thread.stop()
    
    ai_thread.join()

    print("Stopped.")