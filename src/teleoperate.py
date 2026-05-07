from smc import load_config
from smc import getRobotFromConfig
from smc.util.define_random_goal import getRandomlyGeneratedGoal
from smc.robots.utils import defineGoalPointCLI
# from smc.control.cartesian_space.cartesian_space_point_to_point import moveL
from custom_move import mover
# from spline_move import mover
import threading
import pinocchio as pin
import time
import numpy as np
import math

import ai_detection_thread_twocameras as ai
import ai_detection_thread as ai_1
import filter_regulator_controller_thread as fc
import time

def timeout_handler(signum, frame):
    raise TimeoutError("Move timed out")

def safeBounds(T):
    if not hasattr(T, 'translation'):
        print("T type error")
        return False
    if T.translation[1] > -0.4:
        print("value above 0.4 y:", T.translation[1])
        return False
    #if T.translation[1] < -0.75:
        #print("value below 0.75 y:", T.translation[1])
        #return False
    if T.translation[2] < 0.2:
        print("value below 0.2 z:", T.translation[2])
        return False
    #if T.translation[2] > 0.65:
       #print("value above 0.65 z:", T.translation[2])
        #return False

    # spherical bound
    if math.sqrt(T.translation[0]**2 + T.translation[1]**2 + T.translation[2]**2) > 0.9:
        return False

    return True

class NetData:
    def __init__(self, value):
        self.T = value.copy()
        self.stop = False

    def set_updated_value(self, value, ignore_bound=False):
        if ignore_bound or safeBounds(value):
            self.T = value.copy()
        else:
            print("out of bounds")

    def get_updated_goal(self):
        return self.T.copy()
    
    def stop_mover(self):
        self.stop = True
    
    def stop_flat(self):
        return self.stop

def key_control(net_data, cfg, robot, T):

    max_move = 0.3 # max dist

    step = 0.05  # movement step in meters

    print("Position the robot arm first with (asdw) in horizontal plane and (qe) for up down. Type done when finished.")
    
    robot.connectToGripper()
    robot.openGripper()

    while True:
        key = input("Command: ").strip().lower()

        if key == "done":
            break

        if key == "d":
            T.translation += np.array([ step, 0.0, 0.0])
        elif key == "a":
            T.translation += np.array([-step, 0.0, 0.0])
        elif key == "w" and T.translation[1] + step < -0.4:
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

        net_data.set_updated_value(T, True)

    inX = T.translation[0]
    inY = T.translation[1]
    inZ = T.translation[2]
    gripper_open = True

    ai_thread = ai.AI_detection_thread_twocameras(
        cam_left=0,      # laptop camera
        cam_right=4,     # external C920
        show_camera=True,
        calibration_file="stereo_calibration.npz"   # 先不做3D标定；之后改成 "stereo_calibration.npz"
    )

    #ai_thread = ai_1.AI_detection_thread()

    #filter_controller = fc.Filter_regulator_controller_thread(ai_thread)

    robot.openGripper()

    ai_thread.start()
    #filter_controller.start()

    input("Press enter to start after hand is centered.")

    calibration_x, calibration_y, calibration_z = ai_thread.get_coordinates()

    print("starting with", calibration_x, calibration_y, calibration_z)

    try:
        # lowpass filter
        alpha = 0.000005
        alpha = 0.00001
        avg_x = 0
        avg_y = 0
        avg_z = 0

        while True:
            x, y, z = ai_thread.get_coordinates()
            x = x - calibration_x
            y = y - calibration_y
            z = z - calibration_z

            x = x * 0.35
            y = y * 0.35
            z = z * 0.35

            #print(f"x={x}, y={y}, z={z}")

            gesture = ai_thread.get_gesture()
            # print(f"x={x}, y={y}, z={z}, gesture={gesture}")
            # time.sleep(0.5)

            if not gripper_open and gesture == "Open_Palm":
                gripper_open = True
                robot.openGripper()
                print(f"detected gesture: {gesture}")
            elif gripper_open and gesture == "Closed_Fist":
                gripper_open = False
                robot.closeGripper()
                print(f"detected gesture: {gesture}")
            elif gesture == "Thumb_Up":
                print(f"detected gesture: {gesture}")
                net_data.stop_mover()
                break

            # lowpass filter
            avg_x = avg_x * (1 - alpha) + x * alpha
            avg_y = avg_y * (1 - alpha) + y * alpha
            avg_z = avg_z * (1 - alpha) + z * alpha

            T.translation = np.array([inX - avg_x, inY - avg_z, inZ - avg_y])

            net_data.set_updated_value(T)
    
    except KeyboardInterrupt:
        print("Stopping...")
        ai_thread.stop()
        ai_thread.join()

        #filter_controller.stop()
        #filter_controller.join()

    print("Stopping...")
    ai_thread.stop()
    ai_thread.join()

    #filter_controller.stop()
    #filter_controller.join()
    # robot.closeGripper()
    # robot.openGripper()

    if cfg.real:
        robot.stopRobot()

    if cfg.visualizer:
        robot.killManipulatorVisualizer()

    if cfg.save_log:
        robot._log_manager.saveLog()

if __name__ == "__main__":
    print("start 2")

    cfg = load_config()
    robot = getRobotFromConfig(cfg)

    robot._step()
    T = robot.T_w_e.copy()

    robot.connectToGripper()
    robot.closeGripper()

    net_data = NetData(T)
    
    worker = threading.Thread(
        target=key_control,
        args=(net_data, cfg, robot, T),
        daemon=True,
    )
    worker.start()

    # mover(cfg, robot, None, net_data, run=True)

    mover(cfg, robot, T, net_data)
