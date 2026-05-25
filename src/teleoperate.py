
import smc
from custom_move import mover
from controller import Controller
from netdata import NetData
# from spline_move_test import mover
import threading

import numpy as np

# import ai_detection_thread_twocameras as ai
import ai_detection_thread_twocameras_Kalman as ai

def calibration(T, control):
    """used for calibrating robot start position and hand center position and starting camera thread"""
    step = 0.05  # movement step in meters

    print("Position the robot arm first with (asdw) in horizontal plane and (qe) for up down. Type done when finished.")

    while True:
        key = input("Command: ").strip().lower()

        if key == "start":
            break

        if key == "d":
            T.translation += np.array([ step, 0.0, 0.0])
        elif key == "a":
            T.translation += np.array([-step, 0.0, 0.0])
        elif key == "w" and T.translation[1] + step < -0.3:
            T.translation += np.array([0.0,  step, 0.0])
        elif key == "s":
            T.translation += np.array([0.0, -step, 0.0])
        elif key == "e":
            T.translation += np.array([0.0, 0.0,  step])
        elif key == "q" and T.translation[2] - step > 0.2:
            T.translation += np.array([0.0, 0.0, -step])
        elif key == "down":
            T.rotation = np.array([
                [1,  0,  0],
                [0, -1,  0],
                [0,  0, -1]
            ])

        control.move_manually(T)

    ai_thread = ai.AI_detection_thread_twocameras_Kalman(
        control,
        cam_left=0,      # laptop camera
        cam_right=4,     # external C920
        show_camera=True,
        calibration_file="stereo_calibration.npz",   # 先不做3D标定；之后改成 "stereo_calibration.npz"
    )

    robot.openGripper()

    ai_thread.start()

    input("Press enter to start after hand is centered.")

    control.initRobot(ai_thread)

if __name__ == "__main__":
    # start and load robot config
    cfg = smc.load_config()
    robot = smc.getRobotFromConfig(cfg)

    robot._step()
    T = robot.T_w_e.copy()

    # connect to gripper
    robot.connectToGripper()
    robot.openGripper()

    # init thread synch object used to pass data between threads.
    net_data = NetData(T)

    # create controller object responsible for updating robot positions.
    control = Controller(net_data, cfg, robot, T)
    
    # start a calibration thread given the main loop is needed for robot movement controller
    worker = threading.Thread(
        target=calibration,
        args=(T, control),
        daemon=True,
    )
    worker.start()

    # mover(cfg, robot, None, net_data, run=True)

    # run the robot movement loop used to compute robot movement from current position to goal position
    mover(cfg, robot, T, net_data)
