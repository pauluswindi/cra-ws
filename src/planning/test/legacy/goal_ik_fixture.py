"""Synthetic IK probes using native kinematics and the legacy checker API."""
import numpy as np
from cra_planning_native import PositionIkSearch, PositionKinematics
from simulation.frame_transform import FrameTransform

def _position_kinematics(checker, body):
    return PositionKinematics(
        checker.base_id, body, FrameTransform.ROBOT_FROM_MUJOCO_BASE, checker.joint_ids)


def position_and_jacobian(checker, body):
    """Read FK and Jacobian in the same CRA base frame as joint_eof."""
    return _position_kinematics(checker, body).position_and_jacobian(
        checker.model._address, checker.data._address)


def position(checker, body):
    return _position_kinematics(checker, body).position(
        checker.model._address, checker.data._address)


def solve_position_steps(checker, body, point, seed, settings, alive):
    """Damped least-squares position IK with limits and a cooperative checkpoint.

    Intermediate mathematical iterates are not motion or collision certificates.
    The caller must validate the endpoint and the complete subsequent path.
    """
    search = PositionIkSearch(
        seed, point, checker.lower, checker.upper, settings['max_iterations'],
        settings['position_tolerance'], settings['damping'],
        settings['max_joint_step'], settings['step_size'])
    kinematics = _position_kinematics(checker, body)
    previous = checker.data.qpos[checker.qpos_addresses].copy()
    try:
        while search.has_next():
            yield
            if not alive():
                return None
            solution = search.advance(
                checker.model._address, checker.data._address, kinematics,
                checker.qpos_addresses, checker.lower, checker.upper, checker.limited.tolist())
            if solution is not None:
                return solution
    finally:
        checker._set_joint_configuration(previous)


