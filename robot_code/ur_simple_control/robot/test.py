from smc import load_config
from smc import getRobotFromConfig
from smc.util.define_random_goal import getRandomlyGeneratedGoal
from smc.robots.utils import defineGoalPointCLI
from smc.control.cartesian_space.cartesian_space_point_to_point import moveL
import pinocchio as pin
import time
import numpy as np
import signal

def timeout_handler(signum, frame):
    raise TimeoutError("Move timed out")

if __name__ == "__main__":
    print("start 1")

    cfg = load_config()
    robot = getRobotFromConfig(cfg)

    # time.sleep(1.0)
    if not hasattr(robot, "_T_w_e"):
        robot._T_w_e = pin.SE3.Identity()

    step = 0.05  # movement step in meters
    
    while True:
        T = robot.T_w_e.copy()

        key = input("Command: ").strip().lower()

        if key == "x":
            break

        if key == "w":
            T.translation += np.array([ step, 0.0, 0.0])
        elif key == "s":
            T.translation += np.array([-step, 0.0, 0.0])
        elif key == "a":
            T.translation += np.array([0.0,  step, 0.0])
        elif key == "d":
            T.translation += np.array([0.0, -step, 0.0])
        elif key == "e":
            T.translation += np.array([0.0, 0.0,  step])
        elif key == "q":
            T.translation += np.array([0.0, 0.0, -step])
        elif key == "r":
            T = getRandomlyGeneratedGoal(cfg, robot)
        else:
            print("Invalid key")
            continue

        try:
            print(T)

            signal.signal(signal.SIGALRM, timeout_handler)
            signal.alarm(10)

            moveL(cfg, robot, T)

            signal.alarm(0)
            print("fin")

        except TimeoutError:
            signal.alarm(0)
            print("Move timed out!")
            if hasattr(robot, "stopRobot"):
                robot.stopRobot()

        except Exception as err:
            signal.alarm(0)
            print("Move failed:", err)
        # try:
        #     print(T)
        #     moveL(cfg, robot, T)
        #     print("fin")
        #     # robot.moveL(T)
        #     # moveL(cfg, robot, T_w_goal)
        # except Exception as err:
        #     print("Move failed:", err)


    # robot.closeGripper()
    # robot.openGripper()

    if cfg.real:
        robot.stopRobot()

    if cfg.visualizer:
        robot.killManipulatorVisualizer()

    if cfg.save_log:
        robot._log_manager.saveLog()