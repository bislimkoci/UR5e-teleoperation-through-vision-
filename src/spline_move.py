from smc import load_config, getRobotFromConfig
# from smc.motion_planning.path_planning.test_planners.test_path_generator import (
#     TestSE3PathGenerator,
# )

from spline_path_planner import SE3PathGenerator

# from smc.visualization.meshcat_viewer_wrapper.visualizer import MeshcatVisualizer
from smc.motion_planning.interpolation.bsplinesSE3 import CubicBezierSplineSE3
from smc.motion_planning.trajectory_generation.end_effector_velocity_limit_scaling import (
    UniformTimeLawWithEEContraints,
)
from smc.motion_planning.motion_planner import MotionPlannerUpdatingPath
from smc.control.cartesian_space.cartesian_space_trajectory_tracking import (
    cartesianTrajectoryTracking,
)
import numpy as np

from pinocchio import SE3

def start():
    cfg = load_config()
    robot = getRobotFromConfig(cfg)
    robot._step()
    T_start = robot.T_w_e

    return T_start

def mover(cfg, robot, T_start, net_data):
    # T_goal = SE3.Random()
    # T_goal.translation[0] = 3.0
    
    path_generator = SE3PathGenerator(cfg, T_start, None, net_data)
    path_generator.runInASideProcess(cfg)

    path_points = path_generator.path_points

    print("Initial path points:")
    print("start:", path_points[0].translation)
    print("goal:", path_points[1].translation)
    print("distance:", np.linalg.norm(path_points[1].translation - path_points[0].translation))

    V_start = np.zeros(6)
    V_end = np.zeros(6)

    interpolator = CubicBezierSplineSE3(path_generator.path_points, V_start, V_end)
    time_law = UniformTimeLawWithEEContraints(interpolator)
    robot.enablePositionSharing()
    robot.enableVelocitySharing()
    motion_planner = MotionPlannerUpdatingPath(
        cfg, path_generator, robot.velocity_lock, interpolator, time_law
    )
    motion_planner.setVisualizer(robot.visualizer_manager)
    cartesianTrajectoryTracking(motion_planner, cfg, robot)