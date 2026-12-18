"""Bounded goal recovery in CRA base_link; never commands the robot."""

from copy import copy, deepcopy

from cra_planning_native import (
    GoalDataset, GoalSearchIterator, GoalSelectionState,
)

import numpy as np


def goal_settings(config):
    section = config.get('planning', {}).get('goal_selection', {})
    if not isinstance(section, dict):
        raise ValueError('planning_test_reference.goal_selection must be a mapping')
    ik = section.get('ik_fallback', {})
    if not isinstance(ik, dict):
        raise ValueError('goal_selection.ik_fallback must be a mapping')
    settings = {'retain_valid_goal': section.get('retain_valid_goal', False),
                'ik_enabled': ik.get('enabled', False)}
    for name, value in settings.items():
        if not isinstance(value, bool):
            raise ValueError(f'goal_selection.{name} must be boolean')
    for name, value, low, high, integer in (
        ('clearance_candidates', section.get('clearance_candidates', 1), 1, 16, True),
        ('preferred_clearance', section.get('preferred_clearance', .07), 0., 1., False),
        ('max_seeds', ik.get('max_seeds', 6), 1, 32, True),
        ('max_iterations', ik.get('max_iterations', 80), 1, 500, True),
        ('time_budget_ms', ik.get('time_budget_ms', 100.), .1, 500., False),
        ('retry_interval', ik.get('retry_interval', 1.), .1, 60., False),
        ('position_tolerance', ik.get('position_tolerance', .001), .00001, .01, False),
    ):
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not np.isfinite(value) or not low <= value <= high
                or (integer and int(value) != value)):
            raise ValueError(f'Invalid goal_selection.{name}')
        settings[name] = int(value) if integer else float(value)
    inverse = config.get('kinematics', {}).get('inverse', {})
    for name, default in (('damping', .01), ('step_size', .5), ('max_joint_step', .1)):
        value = inverse.get(name, default)
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not np.isfinite(value) or value <= 0.):
            raise ValueError(f'Invalid kinematics.inverse.{name}')
        settings[name] = float(value)
    # This new recovery remains a simulation experiment, like RRT fallback.
    settings['ik_enabled'] &= config.get('robot', {}).get('mode') == 'simulation'
    return settings


class GoalSelector:
    def __init__(self, config):
        self.settings = goal_settings(config)
        self.body_name = config['robot']['frames']['end_effector']
        self._state = GoalSelectionState()
        self.report = None
        self._dataset = None

    def fork(self):
        snapshot = copy(self)
        snapshot._state = self._state.clone()
        snapshot.settings = deepcopy(self.settings)
        snapshot.report = deepcopy(self.report)
        return snapshot

    def adopt(self, other):
        self.__dict__.update(other.fork().__dict__)

    def remember(self, goal):
        self._state.remember(goal)

    def retry_due(self, now):
        return self._state.retry_due(now)

    @property
    def last_goal(self):
        goal = self._state.last_goal
        return None if goal is None else np.asarray(goal)

    @property
    def cached_ik(self):
        return [np.asarray(goal) for goal in self._state.cached_ik]

    @cached_ik.setter
    def cached_ik(self, goals):
        self._state.cached_ik = goals

    def candidates_steps(self, planner, target, tolerance, clearance):
        """Expose native goal selection using the existing cooperative API."""
        if self._dataset is None:
            self._dataset = GoalDataset(planner.joint_q, planner.joint_eof)
        request = GoalSearchIterator(
            self._dataset, self._state, planner.collision_filter,
            np.asarray(target, dtype=float), tolerance, clearance, self.settings,
            planner.goal_seed, planner.goal_require_human, planner.goal_empty_until,
            self.body_name)
        self.report = request.report
        try:
            for candidate in request:
                self.report = request.report
                yield candidate
        finally:
            request.close()
            self.report = request.report
