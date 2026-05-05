from smc import load_config
from smc import getRobotFromConfig
from smc.util.define_random_goal import getRandomlyGeneratedGoal
from smc.robots.utils import defineGoalPointCLI
# from smc.control.cartesian_space.cartesian_space_point_to_point import moveL
from custom_move import mover
import pinocchio as pin
import time
import numpy as np
import signal

def timeout_handler(signum, frame):
    raise TimeoutError("Move timed out")

class NetData:
    def get_updated_goal(self):
        print("netty")
        return None

if __name__ == "__main__":
    print("start 1")

    cfg = load_config()
    robot = getRobotFromConfig(cfg)

    robot._step()
    T = robot.T_w_e.copy()

    net_data = NetData()

    # print(type(robot))
    # print(hasattr(robot, "sendVelocityCommand"))
    # print(hasattr(robot, "sendVelocityCommandToReal"))
    # print([x for x in dir(robot) if "velocity" in x.lower()])

    # time.sleep(1.0)
    # if not hasattr(robot, "_T_w_e"):
    #     robot._T_w_e = pin.SE3.Identity()

    step = 0.05  # movement step in meters
    
    while True:
        key = input("Command: ").strip().lower()

        if key == "x":
            break

        if key == "w":
            T.translation += np.array([ step, 0.0, 0.0])
        elif key == "s":
            T.translation += np.array([-step, 0.0, 0.0])
        elif key == "a" and T.translation[1] + step < -0.3:
            T.translation += np.array([0.0,  step, 0.0])
        elif key == "d":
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
            robot.sendVelocityCommand()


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

        try:
            print(T.translation)

            signal.signal(signal.SIGALRM, timeout_handler)
            signal.alarm(10)

            mover(cfg, robot, T, net_data)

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