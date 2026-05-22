from smc import load_config, getRobotFromConfig
from spline_path_planner_test import (
    TestSE3PathGenerator,
)

# from smc.visualization.meshcat_viewer_wrapper.visualizer import MeshcatVisualizer
from smc.motion_planning.interpolation.bsplinesSE3 import CubicBezierSplineSE3
from smc.motion_planning.trajectory_generation.end_effector_velocity_limit_scaling import (
    UniformTimeLawWithEEContraints,
)
from smc.motion_planning.motion_planner import MotionPlannerUpdatingPath
from smc.control.cartesian_space.cartesian_space_trajectory_tracking import (
    cartesianTrajectoryTracking,
)
from smc.util.math_helpers import SE3ToPoseArray
import numpy as np

from pinocchio import SE3

from toppra_time_law import ToppraTimeLaw 

def start():
    cfg = load_config()
    robot = getRobotFromConfig(cfg)
    robot._step()
    T_start = robot.T_w_e

    return T_start

def mover(cfg, robot, T_start, net_data):
    T_goal = net_data.get_updated_goal()
    T_goal.translation[2] = 0.5
    path_generator = TestSE3PathGenerator(cfg, SE3ToPoseArray(T_start), T_goal, net_data)
    path_generator.runInASideProcess(cfg)
    V_start = np.zeros(6)
    V_end = np.zeros(6)
    if len(path_generator.path_points) < 2:
        return
    
    interpolator = CubicBezierSplineSE3(path_generator.path_points, V_start, V_end)
    time_law = ToppraTimeLaw(interpolator)
    robot.enablePositionSharing()
    robot.enableVelocitySharing()
    motion_planner = MotionPlannerUpdatingPath(
        cfg, path_generator, robot.velocity_lock, interpolator, time_law
    )
    motion_planner.setVisualizer(robot.visualizer_manager)
    cartesianTrajectoryTracking(motion_planner, cfg, robot)