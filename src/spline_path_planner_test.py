# TODO: the same idea as signal generator in planar manipulation.
# basically the same, except now these curves represent paths instead
# of control inputs. you can basically copy-paste that here.
# have few path classes, like line and sinusoid.
# for sinusoid you decide
# add optional noise to that so that path filtering actually has something to do.
# this is important so that we can deal with rrt* outputs for example

from smc.bookkeeping.load_config import GlobalConfig
from smc.motion_planning.path_planning.path_planner import AbstractPathPlanner
from smc.motion_planning.path_planning.test_planners.test_planner_config import (
    ConfigTestPathGenerator,
    SignalShape,
)

import numpy as np
from pinocchio import SE3, rpy, log
from copy import deepcopy

from smc.bookkeeping.types import (
    CartesianReference,
    Points2D,
    Points3D,
    PointsSE3,
    Point2D,
    Point3D,
)
from time import sleep
from smc.util.math_helpers import poseArrayToSE3

from smc.multiprocessing.collaborative_process import CollaborativeProcess
from smc.util.math_helpers import poseArrayToSE3, SE3ToPoseArray


# NOTE: now it's the motion planner's task to
# apply interpolation to this
class TestSE3PathGenerator(AbstractPathPlanner[PointsSE3]):
    def __init__(
        self,
        cfg: GlobalConfig,
        start_point: SE3 | np.ndarray,
        goal_point: SE3,
        net
    ):
        # TODO: make heights, widths, arclength etc parameters/arguments
        self.cfg = cfg
        self.path_points: list[SE3] = []
        self.n_points = 10
        self.net_data = net
        self.path_changed = False
        super().__init__(None, start_point, goal_point)

    @staticmethod
    def noiseFilter(i: int, n: int) -> float:
        if i < n // 2:
            return i / n
        else:
            return 1 - i / n

    # def computePath(self, start_point: SE3):
    #     self.start_point = start_point

    #     start_T = poseArrayToSE3(start_point.copy())

    #     new_goal = self.net_data.get_updated_goal()

    #     self.goal_point = new_goal
    #     self.path_points = [start_T, self.goal_point]

    def computePath(self, start_point):
        self.path_changed = False

        if isinstance(start_point, SE3):
            start_T = start_point
        else:
            start_T = poseArrayToSE3(start_point.copy())

        new_goal = self.net_data.get_updated_goal()

        if new_goal is None:
            return

        dist_to_goal = np.linalg.norm(new_goal.translation - start_T.translation)

        # IMPORTANT: stop replanning near the goal
        if dist_to_goal < 0.02:
            self.path_points = [new_goal, new_goal]
            self.goal_point = new_goal
            self.path_changed = False
            return

        # Do not recompute same goal repeatedly
        if np.linalg.norm(new_goal.translation - self.goal_point.translation) < 1e-4:
            return

        self.goal_point = new_goal
        self.path_points = [start_T, self.goal_point]
        self.path_changed = True