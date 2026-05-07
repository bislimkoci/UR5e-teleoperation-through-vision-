from smc.control.cartesian_space.cartesian_space_config import ConfigCartesianSpace
from smc.bookkeeping.load_config import GlobalConfig
from smc.control.control_loop_manager import ControlLoopManager
from smc.robots.interfaces.single_arm_interface import SingleArmInterface
from smc.control.controller_templates.point_to_point import (
    EEP2PCtrlLoopTemplate,
    DualEEP2PCtrlLoopTemplate,
)
from smc.control.cartesian_space.ik_solvers import getIKSolver, dampedPseudoinverse
from functools import partial
from pinocchio import SE3, log6
import numpy as np
from collections import deque
from typing import Callable

def controlLoopClik(
    net_data,  
    ik_solver: Callable[
        [ConfigCartesianSpace, SingleArmInterface, np.ndarray], np.ndarray
    ],
    T_w_goal: SE3,
    cfg: GlobalConfig,
    robot: SingleArmInterface,
    t: int,
    past_data: dict[str, deque[np.ndarray]],
) -> tuple[np.ndarray, dict[str, np.ndarray], dict[str, np.ndarray]]:
    """
    controlLoopClik
    ---------------
    generic control loop for clik (handling error to final point etc).
    in some version of the universe this could be extended to a generic
    point-to-point motion control loop.
    """
    log_item= {}
    save_past_item = {}
    breakFlag = False

    T_w_e = robot.T_w_e
    T = net_data.get_updated_goal()
    if T is None:
        T = T_w_goal
    
    SEerror = T_w_e.actInv(T)
    err_vector = log6(SEerror).vector
    # compute the joint velocities based on controller you passed
    # qd = ik_solver(cfg, robot, err_vector, past_qd=past_data['vs_cmd'][-1])
    v_cmd = ik_solver(cfg.cs, robot, err_vector)
    if v_cmd is None:
        print(
            t,
            "the controller you chose produced None as output, using dampedPseudoinverse instead",
        )
        v_cmd = dampedPseudoinverse(cfg.cs, robot, err_vector)
    robot.sendVelocityCommand(v_cmd)

    T_w_e = robot.T_w_e
    SEerror = T_w_e.actInv(T)
    err_vector = log6(SEerror).vector
    err_vector_norm = np.linalg.norm(err_vector)

    log_item["qs"] = robot.q
    log_item["vs"] = robot.v
    log_item["vs_cmd"] = v_cmd
    log_item["err_norm"] = err_vector_norm.reshape((1,))

    if net_data.stop_flat():
        breakFlag = True

    return breakFlag, save_past_item, log_item


def mover(
    cfg: GlobalConfig, robot: SingleArmInterface, T_w_goal: SE3, net_data, run=True
) -> None | ControlLoopManager:
    """
    moveL
    -----
    does moveL.
    send a SE3 object as goal point.
    if you don't care about rotation, make it np.zeros((3,3))
    """
    # assert type(T_w_goal) is SE3
    ik_solver = getIKSolver(cfg.cs, robot)
    # controlLoop = partial(
    #     EEP2PCtrlLoopTemplate, ik_solver, T_w_goal, controlLoopClik, cfg, robot
    # )
    controlLoop = partial(
        controlLoopClik, net_data, ik_solver, T_w_goal, cfg, robot
    )
    log_item = {
        "qs": np.zeros(robot.nq),
        "vs": np.zeros(robot.nv),
        "vs_cmd": np.zeros(robot.nv),
        "err_norm": np.zeros(1),
    }
    save_past_dict = {}
    loop_manager = ControlLoopManager(robot, controlLoop, cfg, save_past_dict, log_item)
    if run:
        loop_manager.run()
    else:
        return loop_manager