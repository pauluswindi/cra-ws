"""Optional clearance preference around RRT-Connect.

A preferred search band is not a new mandatory human margin. The original
checker is never reconfigured. All selected paths need ordinary certification.
"""

from collections import OrderedDict
import copy
import time

import numpy as np

from cra_planning_native import (
    select_clearance_path,
)
from rrt_test_adapter import RRTConnectPlanner
from planning_test_reference.collision_filter import CollisionFilter


def _samples(start, goal, step):
    count = max(1, int(np.ceil(np.abs(goal - start).max() / step)))
    for index in range(count + 1):
        yield start + (goal - start) * (index / count)


class _PreferredChecker:
    """Search guidance only. Delegate all mandatory checks to the real checker."""

    def __init__(self, checker, clearance, step):
        self.base = checker
        self.clearance = clearance
        self.step = step
        self.revision = checker.environment_revision
        self.search_checker = None
        if isinstance(checker, CollisionFilter):
            # Reuse immutable model/geometry, copy all mutable MuJoCo data
            # (including current mocap obstacle poses), and isolate the cache.
            # One stricter query is cheaper than repeating hard and soft FK.
            self.search_checker = object.__new__(_ClearanceGuidedFilter)
            self.search_checker.__dict__.update(checker.__dict__)
            self.search_checker.data = copy.copy(checker.data)
            self.search_checker._human_report_cache = OrderedDict()
            self.search_checker.preferred_clearance = clearance
            self.search_checker.max_joint_step = min(checker.max_joint_step, step)
            self.search_checker.human_report_cache_hits = 0
            self.search_checker.human_report_cache_misses = 0

    def __getattr__(self, name):
        return getattr(self.base, name)

    def human_data_ready(self):
        return (self.base.environment_revision == self.revision
                and self.base.human_data_ready()
                and (self.search_checker is None or self.search_checker.human_data_ready()))

    def is_state_valid(self, point):
        if self.search_checker is not None:
            return self.search_checker.is_state_valid(point)
        if not self.base.is_state_valid(point):
            return False
        report = self.base.human_collision_report(point)
        return (report['status'] == 'FAR' and report['clearance'] is not None
                and report['clearance'] >= self.clearance)

    def is_edge_valid(self, start, goal):
        if self.search_checker is not None:
            return self.search_checker.is_edge_valid(start, goal)
        revision = self.base.environment_revision
        if not self.base.is_edge_valid(start, goal):
            return False
        for point in _samples(start, goal, self.step):
            if not self.base.human_data_ready() or self.base.environment_revision != revision:
                return False
            # The full ordinary edge check above already covered mandatory
            # geometry. Extra samples measure preference only; candidate scoring
            # later recertifies hard geometry at this finer spacing too.
            report = self.base.human_collision_report(point)
            if (report['status'] != 'FAR' or report['clearance'] is None
                    or report['clearance'] < self.clearance):
                return False
        return self.base.human_data_ready() and self.base.environment_revision == revision


class _ClearanceGuidedFilter(CollisionFilter):
    """Always refine boxes, keeping the mandatory threshold unchanged.

    Fast boolean queries may return a sphere lower bound once it exceeds the
    margin. Preference scores instead require one consistent, refined metric.
    Both representations remain conservative; final hard certification is
    performed independently by the original checker.
    """

    def _human_collision_after_forward(self, include_pairs=False):
        report = super()._human_collision_after_forward(include_pairs=True)
        if (report['status'] == 'FAR' and report['clearance'] is not None
                and report['clearance'] < self.preferred_clearance):
            return dict(report, status='NEAR')
        return report


class ClearancePathPreference:
    """Improve one baseline path, preferring clearance within a length cap.

    The cooperative budget includes baseline scoring, one preferred RRT attempt,
    candidate scoring and final certification; baseline generation is external.
    This is bounded selection, not an optimal RRT* or a dynamic-human planner.
    """

    def __init__(self, checker, preferred_clearance=.07, max_length_ratio=1.25,
                 time_budget=2., search_budget=.8, sample_step=.01, clock=None):
        for name, value in [('preferred_clearance', preferred_clearance),
                            ('max_length_ratio', max_length_ratio),
                            ('time_budget', time_budget), ('search_budget', search_budget),
                            ('sample_step', sample_step)]:
            if isinstance(value, bool) or not np.isfinite(value) or value <= 0.:
                raise ValueError(f'{name} must be positive and finite')
        if preferred_clearance < checker.human_safety_margin or max_length_ratio < 1.:
            raise ValueError('Preference cannot reduce the human margin or length ratio below 1')
        self.checker = checker
        self.preferred_clearance = float(preferred_clearance)
        self.max_length_ratio = float(max_length_ratio)
        self.time_budget = float(time_budget)
        self.search_budget = float(search_budget)
        self.sample_step = min(float(sample_step), float(checker.max_joint_step))
        self.clock = time.perf_counter if clock is None else clock
        self.last_plan_failure = 'NOT_RUN'
        self.last_error = None
        self.last_statistics = {}

    def _alive(self):
        if self.last_plan_failure != 'EVALUATING':
            return False
        if self.checker.environment_revision != self.revision:
            self.last_plan_failure = 'ENVIRONMENT_CHANGED'
        elif not self.checker.human_obstacles_enabled or not self.checker.human_data_ready():
            self.last_plan_failure = 'HUMAN_VISION_UNKNOWN'
        elif self.clock() >= self.deadline:
            self.last_plan_failure = 'TIME_BUDGET_EXHAUSTED'
        return self.last_plan_failure == 'EVALUATING'

    def _sample_clearance(self, point):
        valid = self.checker.is_state_valid(point)
        report = (self.checker._human_collision_after_forward(include_pairs=True)
                  if isinstance(self.checker, CollisionFilter)
                  else self.checker.human_collision_report(point))
        self.last_statistics['clearance_samples'] = self.last_statistics.get('clearance_samples', 0) + 1
        return report['clearance'] if valid and report['status'] == 'FAR' else None

    def improve(self, baseline, seed=0):
        began = self.clock()
        self.deadline = began + self.time_budget
        self.revision = self.checker.environment_revision
        self.last_plan_failure = 'EVALUATING'
        self.last_error = None
        self.last_statistics = {}
        try:
            path = np.asarray(baseline, dtype=float)
            if (path.ndim != 2 or path.shape[1] != 5 or len(path) < 2
                    or not np.isfinite(path).all() or isinstance(seed, bool)
                    or not isinstance(seed, int) or seed < 0):
                self.last_plan_failure = 'INVALID_INPUT'
                return None

            def interruption():
                return '' if self._alive() else self.last_plan_failure

            def search_candidate(clearance, allowance):
                preferred = _PreferredChecker(self.checker, clearance, self.sample_step)
                search = RRTConnectPlanner(preferred, time_budget=allowance, clock=self.clock)
                candidate = search.plan(path[0], path[-1], seed=seed)
                self.last_statistics['candidate_search'] = search.last_statistics.copy()
                self.last_error = search.last_error
                return candidate, search.last_plan_failure

            report = select_clearance_path(
                path, self.preferred_clearance, self.max_length_ratio, self.sample_step,
                self.search_budget, self.checker.human_safety_margin, interruption,
                lambda: self.deadline - self.clock(), self.checker.is_edge_valid,
                self._sample_clearance, search_candidate)
            selected = report.pop('path')
            self.last_statistics.update(report)
            self.last_plan_failure = report['reason']
            return None if selected is None else np.asarray(selected, dtype=float)
        except Exception as error:
            self.last_plan_failure = 'COLLISION_CHECK_ERROR'
            self.last_error = f'{type(error).__name__}: {error}'
            return None
        finally:
            self.last_statistics.update(reason=self.last_plan_failure,
                                        environment_revision=self.revision,
                                        elapsed_s=float(self.clock() - began))
