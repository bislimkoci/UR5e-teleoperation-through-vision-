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

# NOTE: now it's the motion planner's task to
# apply interpolation to this
class SE3PathGenerator(AbstractPathPlanner[PointsSE3]):
    def __init__(
        self,
        cfg: GlobalConfig,
        start_point: SE3 | np.ndarray,
        goal_point: SE3,
        net_code
    ):
        # TODO: make heights, widths, arclength etc parameters/arguments
        self.cfg = cfg
        self.path_points: list[SE3] = []
        self.n_points = 10
        self.net_code = net_code
        super().__init__(None, start_point, goal_point)

    @staticmethod
    def noiseFilter(i: int, n: int) -> float:
        if i < n // 2:
            return i / n
        else:
            return 1 - i / n
        
    def computePath(self, start_point):
        start_T = poseArrayToSE3(start_point.copy())
        goal_T = self.net_code.get_updated_goal()
        goal_T.translation[0] += 0.50

        self.path_points.clear()
        self.path_points.append(start_T)
        self.path_points.append(goal_T)

    # def computePath(self, start_point: SE3):
    #     T = self.net_code.get_updated_goal()

    #     self.path_points = [start_point, T]

    #     # if type(start_point) is np.ndarray:
        #    start_point = poseArrayToSE3(start_point)
        # self.start_point = start_point
        # sleep(0.003)
        # if len(self.path_points) != 0:
        #    return
        # if np.random.random() < 0.9995 and len(self.path_points) != 0:
        #    return
        # self.path_points.clear()
        # self.path_points.append(poseArrayToSE3(start_point.copy()))
        # direction = T.translation - self.path_points[0].translation
        # distance = np.linalg.norm(log(T.actInv(self.path_points[0])))
        # self.n_points = int(distance * 10)
        # for i in range(1, self.n_points):
        #     rpy_rot = rpy.matrixToRpy(T.rotation) + (
        #         self.noiseFilter(i, self.n_points)
        #     ) * (np.random.random(3) * 1.5 - 1.5)
        #     # rpy_rot[0] += np.pi
        #     R = rpy.rpyToMatrix(rpy_rot)
        #     # translation = np.zeros(3)
        #     # translation[0] = (i + 1) / 5 + np.random.random() * 0.1
        #     # translation[1] = np.random.random() * ((i + 1) / 5)
        #     # translation[2] = 1.1 + np.random.random() * 0.1
        #     translation = (
        #         self.path_points[0].translation
        #         + (i / self.n_points) * direction
        #         + self.noiseFilter(i, self.n_points) * (np.random.random(3) * 0.2 - 0.1)
        #     )

        #     self.path_points.append(SE3(R, translation))
        # self.path_points.append(self.goal_point)
        # sleep(np.random.random() + 0.2)
        # sleep(
        #     self.cfg.test_path.planning_delay * (1 + (np.random.random() * 0.2 - 0.1))
        # )