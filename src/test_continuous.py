from smc import load_config
from smc import getRobotFromConfig
from smc.util.define_random_goal import getRandomlyGeneratedGoal
from smc.robots.utils import defineGoalPointCLI
# from smc.control.cartesian_space.cartesian_space_point_to_point import moveL
from custom_move import mover
import threading
import pinocchio as pin
import time
import numpy as np

def timeout_handler(signum, frame):
    raise TimeoutError("Move timed out")

class NetData:
    def __init__(self, value):
        self.T = value.copy()

    def set_updated_value(self, value):
        self.T = value.copy()

    def get_updated_goal(self):
        return self.T.copy()

def key_control(net_data, cfg, robot, T):
    
    step = 0.05  # movement step in meters

    while True:
        key = input("Command: ").strip().lower()

        if key == "x":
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
        elif key == "r":
            T = getRandomlyGeneratedGoal(cfg, robot)
        elif key == "u":
            speed = 0.2
            v = np.zeros(robot.nv)
            v[0] = speed
            robot.sendVelocityCommand(v)


        elif key == "base":
            T.translation = np.array([0.5, -0.5, 0.25])
        elif key == "down":
            T.rotation = np.array([
                [1,  0,  0],
                [0, -1,  0],
                [0,  0, -1]
            ])
        elif key == "p":
            T = robot.T_w_e.copy()
            print("Current robot pose:", T.translation)
            continue
        else:
            print("Invalid key")
            continue

        net_data.set_updated_value(T)
        print("updated", T)
    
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
    
    moveL(cfg, robot, None, net_data, run=True)
