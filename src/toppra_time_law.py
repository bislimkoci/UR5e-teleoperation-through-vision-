import numpy as np
import toppra as ta
import toppra.constraint as constraint
import toppra.algorithm as algo

from smc.motion_planning.trajectory_generation.trajectory_generator import AbstractTimeLaw


class ToppraTimeLaw(AbstractTimeLaw):
    def __init__(
        self,
        interpolator,
        vlim=0.25,
        alim=0.5,
        grid_size=100,
    ):
        self.interpolator = interpolator
        self.vlim = vlim
        self.alim = alim
        self.grid_size = grid_size
        self.traj = None
        self.duration = 0.0
        self.use_fallback = False

        self.computeTimeLaw()

    def setInterpolator(self, interpolator):
        self.interpolator = interpolator
        self.computeTimeLaw()

    def computeTimeLaw(self):
        ss = np.linspace(0.0, 1.0, self.grid_size)

        # TOPPRA needs a vector path. For your Cartesian/SE3 path,
        # we use only translation: x, y, z.
        way_pts = np.array([
            self.interpolator.getPoint(s).translation
            for s in ss
        ])

        path = ta.SplineInterpolator(ss, way_pts)

        vlims = np.array([
            [-self.vlim, self.vlim],
            [-self.vlim, self.vlim],
            [-self.vlim, self.vlim],
        ])

        alims = np.array([
            [-self.alim, self.alim],
            [-self.alim, self.alim],
            [-self.alim, self.alim],
        ])

        pc_vel = constraint.JointVelocityConstraint(vlims)
        pc_acc = constraint.JointAccelerationConstraint(alims)

        instance = algo.TOPPRA([pc_vel, pc_acc], path)

        self.traj = instance.compute_trajectory(0, 0)

        if self.traj is None:
            # print("TOPPRA failed. Falling back to simple constant time law.")
            self.use_fallback = True
            self.duration = 2.0
            return

        self.use_fallback = False
        self.duration = self.traj.duration

    # def getCurrentPathParameter(self, t):
    #     if self.traj is None:
    #         return 0.0, 0.0, 0.0

    #     if self.duration <= 1e-9:
    #         return 1.0, 0.0, 0.0

    #     tq = np.clip(t, 0.0, self.duration)

    #     # TOPPRA trajectory returns path position in Cartesian xyz.
    #     # But your framework needs scalar s.
    #     # Since we built the path using ss from 0 to 1, we approximate:
    #     s = tq / self.duration

    #     # Conservative scalar derivatives.
    #     sdot = 1.0 / self.duration
    #     sddot = 0.0

    #     if t >= self.duration:
    #         return 1.0, 0.0, 0.0

    #     return s, sdot, sddot

    def getCurrentPathParameter(self, t):
        if self.duration <= 1e-9:
            return 1.0, 0.0, 0.0

        if self.use_fallback:
            if t >= self.duration:
                return 1.0, 0.0, 0.0

            s = np.clip(t / self.duration, 0.0, 1.0)

            if s >= 0.995:
                return 1.0, 0.0, 0.0

            return s, 1.0 / self.duration, 0.0

        if self.traj is None:
            return 0.0, 0.0, 0.0

        if t >= self.duration:
            return 1.0, 0.0, 0.0

        tq = np.clip(t, 0.0, self.duration)

        s = tq / self.duration
        sdot = 1.0 / self.duration
        sddot = 0.0

        if s >= 0.995:
            return 1.0, 0.0, 0.0

        return s, sdot, sddot