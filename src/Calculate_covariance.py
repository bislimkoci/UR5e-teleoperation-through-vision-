"""
Calibrate the cameras before running this program. The purpose is to calculate the
covariance matrix of the position R2 which is used in the Kalman filter. You must 
hold the hand completely still in front of the camera for the whole duration as it's
meant to capture measurement noise, not "hand noise".
"""

import os
import time

import ai_detection_thread_twocameras as ai
import filter_regulator_controller_thread as fc
import numpy as np

import numpy as np
# Just to solve the Riccati equation with my own implementation
from scipy.linalg import solve_discrete_are

#Kalman library
from filterpy.kalman import KalmanFilter


print("CWD:", os.getcwd())


if __name__ == "__main__":

    ai_thread = ai.AI_detection_thread_twocameras(
        cam_left=0,      # laptop camera
        cam_right=4,     # external C920
        show_camera=True,
        calibration_file="stereo_calibration.npz"   # 先不做3D标定；之后改成 "stereo_calibration.npz"
    )

    ai_thread.start()
    time.sleep(10)

    measure_time = 40 # seconds
    start_time = time.time()
    coordinates = np.array([0,0,0])
    h = ai_thread.h

    while (time.time() - start_time) < measure_time:
        x, y, z = ai_thread.get_coordinates()
        coordinates = np.vstack((coordinates, np.array([x,y,z])))
        time.sleep(h)
    
    R2 = np.cov(coordinates[1:].T)
    
    
    Phi = np.array([
        [1.0, 0.0, 0.0, h, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0, h, 0.0],
        [0.0, 0.0, 1.0, 0.0, 0.0, h],
        [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
    ])

    Gamma = np.array([
        [0.0],
        [0.0],
        [0.0],
        [0.0],
        [0.0],
        [0.0]
    ])

    G = np.array([
            [h**2/2, 0.0, 0.0],
            [0.0, h**2/2, 0.0],
            [0.0, 0.0, h**2/2],
            [h, 0, 0],
            [0, h, 0],
            [0, 0, h]
    ])

    R1 = 1.0**2*np.eye(3) # A variance in acceleration of 0.1**2 means a standard deviation of 0.1
    
    C = np.array([
        [1, 0, 0, 0, 0, 0],
        [0, 1, 0, 0, 0, 0],
        [0, 0, 1, 0, 0, 0]
    ])
    
    
    # Solve steady-state Riccati equation
    P = solve_discrete_are(Phi.T, C.T, G@R1@G.T, R2)

    # Calculate L from P 
    L = P@C.T@np.linalg.inv(C@P@C.T + R2)


    print(L)
    print(P)


   
    np.savez(
        "Covariance_matrix_R2.npz",
        R2 = R2,
        L = L,
        P = P,
        Phi = Phi,
        C = C,
        GRG = G @ R1 @ G.T
    )

    ai_thread.stop()
    
    ai_thread.join()

    print("Stopped.")