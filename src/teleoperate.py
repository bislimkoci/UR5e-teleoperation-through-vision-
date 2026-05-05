from smc import load_config
from smc import getRobotFromConfig
from smc.util.define_random_goal import getRandomlyGeneratedGoal
from smc.robots.utils import defineGoalPointCLI
# from smc.control.cartesian_space.cartesian_space_point_to_point import moveL
# from custom_move import mover
from spline_move import mover
import threading
import pinocchio as pin
import time
import numpy as np

import ai_detection_thread as ai
import time

def timeout_handler(signum, frame):
    raise TimeoutError("Move timed out")

def safeBounds(T):
    if not hasattr(T, 'translation'):
        return False
    if T.translation[1] < -0.3:
        return False
    if T.translation[2] > 0.05:
        return False

    return True

class NetData:
    def __init__(self, value):
        self.T = value.copy()

    def set_updated_value(self, value):
        if safeBounds(value):
            self.T = value.copy()

    def get_updated_goal(self):
        return self.T.copy()

def key_control(net_data, cfg, robot, T):

    max_move = 0.3 # max dist

    # ai_thread = ai.AI_detection_thread() # ai.AI_detection_thread("ip_address")
    # ai_thread.start()

    step = 0.05  # movement step in meters

    print("Position the robot arm first with (asdw) in horizontal plane and (qe) for up down. Type done when finished.")
    
    robot.openGripper()

    while True:
        key = input("Command: ").strip().lower()

        if key == "done":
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
        elif key == "q" and T.translation[2] - step > 0.05:
            T.translation += np.array([0.0, 0.0, -step])
        elif key == "down":
            T.rotation = np.array([
                [1,  0,  0],
                [0, -1,  0],
                [0,  0, -1]
            ])

        net_data.set_updated_value(T)

    inX = T.translation[0]
    inY = T.translation[1]
    inZ = T.translation[2]
    gripper_open = True

    try:
        while True:
            x, y, z, gesture = ai_thread.get_data()
            print(f"x={x}, y={y}, z={z}, gesture={gesture}")
            time.sleep(0.5)

            if x == 0 and y == 0 and z == 0:
                x = 0.5
                y = 0.5

            if not gripper_open and gesture == "Open_Palm":
                robot.closeGripper()
                print("robot open gripper")
            elif gripper_open and gesture == "Closed_Fist":
                robot.closeGripper()
                print("robot close gripper")
            elif gesture == "Thumb_Up":
                break

            T.translation = np.array([inX - (x-0.5) * max_move, inY, inZ - (y-0.5) * max_move])

            net_data.set_updated_value(T)
    
    except KeyboardInterrupt:
        print("Stopping...")
        ai_thread.stop()
        ai_thread.join()
    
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

    net_data = NetData(T)
    
    worker = threading.Thread(
        target=key_control,
        args=(net_data, cfg, robot, T),
        daemon=True,
    )
    worker.start()

    # mover(cfg, robot, None, net_data, run=True)

    mover(cfg, robot, T, net_data)
