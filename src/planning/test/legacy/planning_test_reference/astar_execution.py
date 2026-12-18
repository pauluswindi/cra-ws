"""Optional cooperative primary graph search; never dispatch Motion commands."""

from collections import OrderedDict
from copy import copy
import time

from cra_planning_native import (
    GoalAttempt, GraphAlgorithm, GraphGoalAttempts, GraphSliceScheduler, GraphStep,
    copy_obstacle_state, graph_retry_reason, same_obstacle_state,
)

import mujoco
import numpy as np


def astar_settings(planning):
    settings = planning.get('astar', {})
    if not isinstance(settings, dict):
        raise ValueError('planning.astar must be a mapping')
    mode = settings.get('mode', 'blocking')
    if mode not in ('blocking', 'incremental'):
        raise ValueError('planning.astar.mode must be blocking or incremental')
    algorithm = settings.get('algorithm', 'astar')
    if algorithm not in ('astar', 'dijkstra', 'combined'):
        raise ValueError('planning.astar.algorithm must be astar, dijkstra or combined')
    if algorithm != 'astar' and mode != 'incremental':
        raise ValueError('Dijkstra graph modes require planning.astar.mode: incremental')
    budgets = {}
    for name in ('primary_budget_s', 'dijkstra_budget_s'):
        value = settings.get(name, 10.)
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not np.isfinite(value) or value <= 0.):
            raise ValueError(f'planning.astar.{name} must be positive and finite')
        budgets[name] = float(value)
    fallback_on_timeout = settings.get('fallback_on_timeout', False)
    if not isinstance(fallback_on_timeout, bool):
        raise ValueError('planning.astar.fallback_on_timeout must be a boolean')
    fallback_after_s = settings.get('fallback_after_s', 10.)
    if (isinstance(fallback_after_s, bool) or not isinstance(fallback_after_s, (int, float))
            or not np.isfinite(fallback_after_s) or fallback_after_s <= 0.):
        raise ValueError('planning.astar.fallback_after_s must be positive and finite')
    result = dict(mode=mode, algorithm=algorithm, **budgets,
                  fallback_on_timeout=fallback_on_timeout,
                  fallback_after_s=float(fallback_after_s))
    for name, default, minimum, maximum in (
        ('slice_budget_ms', 10., .1, 100.),
        ('slice_period_ms', 10., 1., 100.),
        ('max_operations_per_slice', 2048, 1, 10000),
    ):
        value = settings.get(name, default)
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not np.isfinite(value) or not minimum <= value <= maximum):
            raise ValueError(f'Invalid planning.astar.{name}')
        if name == 'max_operations_per_slice' and int(value) != value:
            raise ValueError('max_operations_per_slice must be an integer')
        result[name] = int(value) if name == 'max_operations_per_slice' else float(value)
    return result


class GraphSearchWorkspace:
    """Reuse one private collision context while sharing the immutable roadmap.

    Live callbacks may change geometry while the generator is suspended. A
    native model copy and separate data prevent that from changing its scene.
    Neither a new process nor another graph is built for each search.
    """

    def __init__(self, planner):
        self.live_planner = planner
        self.planner = copy(planner)
        self.planner.goal_selector = planner.goal_selector.fork()
        checker = copy(planner.collision_filter)
        checker.model = copy(checker.model)
        checker.data = mujoco.MjData(checker.model)
        checker._human_report_cache = OrderedDict()
        self.planner.collision_filter = checker
        self.planner.planner = copy(planner.planner)
        self.planner.planner.checker = checker
        self.planner.planner.reset_collision_cache()
        self.astar = self.planner.planner
        self.dijkstra = None

    def capture(self, live, algorithm='astar'):
        if algorithm == 'dijkstra' and self.dijkstra is None:
            self.dijkstra = copy(self.astar)
            self.dijkstra.algorithm = GraphAlgorithm.DIJKSTRA
        self.planner.planner = self.dijkstra if algorithm == 'dijkstra' else self.astar
        self.planner.goal_selector = self.live_planner.goal_selector.fork()
        self.planner.goal_seed = (None if self.live_planner.goal_seed is None
                                  else self.live_planner.goal_seed.copy())
        self.planner.goal_empty_until = self.live_planner.goal_empty_until
        checker = self.planner.collision_filter
        copy_obstacle_state(live.model._address, live.data._address,
                            checker.model._address, checker.data._address)
        for field in ('human_obstacles_enabled', 'human_status', 'human_capsules',
                      'human_received_at', 'human_expires_at', 'environment_revision',
                      'human_data_timeout', 'human_safety_margin', 'safety_margin',
                      'max_joint_step'):
            setattr(checker, field, getattr(live, field))
        checker._human_report_cache.clear()
        self.planner.planner.reset_collision_cache()
        self.planner.current_path = None
        self.planner.path_revision = None
        self.planner.last_plan_failure = 'NONE'

    def same_scene(self, live):
        """Fresh timestamps alone do not change geometry or safety rules."""
        checker = self.planner.collision_filter
        return all(getattr(checker, field) == getattr(live, field) for field in (
            'human_obstacles_enabled', 'human_status', 'human_capsules',
            'human_safety_margin', 'human_data_timeout', 'safety_margin', 'max_joint_step',
        )) and same_obstacle_state(
            checker.model._address, checker.data._address, live.model._address, live.data._address)


class GraphSearch:
    def __init__(self, workspace, live_checker, start, target, generation,
                 goal_tolerance, target_clearance, settings, search_graph=True, algorithm='astar'):
        workspace.capture(live_checker, algorithm)
        self.workspace = workspace
        self.planner = workspace.planner
        self.start = np.asarray(start).copy()
        self.target = np.asarray(target).copy()
        self.generation = generation
        self.goal_tolerance = goal_tolerance
        self.target_clearance = target_clearance
        self.settings = settings
        self.search_graph = search_graph
        self.algorithm = algorithm
        self.goal = None
        self.planned = False
        self.done = False
        self.completed_at = None
        self.error = None
        self.scheduler = GraphSliceScheduler()
        self.began = time.monotonic()
        self.steps = self._steps()

    def _steps(self):
        attempts = GraphGoalAttempts(self.planner.max_goal_candidates if self.search_graph else 1)
        for goal in self.planner.goal_candidates_steps(
                self.target, self.goal_tolerance, self.target_clearance):
            yield
            if goal is None:
                continue
            attempt = attempts.add(goal)
            if attempt == GoalAttempt.DUPLICATE:
                continue
            if attempt == GoalAttempt.LIMIT:
                return
            self.goal = goal.copy()
            if not self.search_graph:
                self.planner.last_plan_failure = 'NONE'
                return
            self.planned = yield from self.planner.plan_steps(self.start, goal)
            if self.planned or self.planner.last_plan_failure != 'NO_GRAPH_PATH':
                return
            if attempts.full:
                return
        if self.goal is None:
            self.planner.last_plan_failure = (
                'GOAL_UNREACHABLE' if self.planner.human_data_ready()
                else 'HUMAN_VISION_UNKNOWN')
        elif not self.planner.human_data_ready():
            self.planner.last_plan_failure = 'HUMAN_VISION_UNKNOWN'

    @property
    def last_slice_ms(self):
        return self.scheduler.last_slice_ms

    def _advance_step(self):
        try:
            next(self.steps)
        except StopIteration:
            self.done = True
            self.completed_at = time.monotonic()
            return GraphStep.COMPLETE
        except Exception as error:
            self.done = True
            self.error = error
            self.steps.close()
            return GraphStep.ERROR
        return GraphStep.CONTINUE

    def advance(self):
        if not self.done:
            self.scheduler.advance(self.settings['slice_budget_ms'],
                                   self.settings['max_operations_per_slice'],
                                   self._advance_step, time.perf_counter)

    def close(self):
        self.steps.close()

    def retry_reason(self, live_checker):
        """Explain invalid failed-search evidence without turning it into RRT admission."""
        return graph_retry_reason(
            self.planner.human_data_ready(),
            self.planner.collision_filter.human_status == 'OBSERVED',
            self.planner.last_plan_failure or '',
            lambda: self.workspace.same_scene(live_checker))

    def statistics(self, reason=None):
        stats = self.scheduler.statistics()
        for key in ('last_slice_ms', 'max_slice_ms', 'work_ms'):
            stats[key] = round(stats[key], 3)
        return dict(stats, algorithm=self.algorithm if self.search_graph else None,
                    task='GRAPH_SEARCH' if self.search_graph else 'GOAL_SELECTION',
                    elapsed_ms=round((time.monotonic() - self.began) * 1000., 3),
                    search_failure=self.planner.last_plan_failure if self.done else None,
                    reason=reason or (self.planner.last_plan_failure if self.done else 'PENDING'))
