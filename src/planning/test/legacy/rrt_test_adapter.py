"""Bounded geometric RRT-Connect for shadow and simulation fallback workers.

Both trees use the existing checker, finite five-joint bounds and linear joint
segments. This does not predict obstacle motion or authorize margin recovery.
Do not run concurrently with other users of the same mutable collision checker.
"""

import time

import numpy as np
from cra_planning_native import (
    BidirectionalSearch, ExtensionStatus, RrtSession, RrtTree, SlicePreparation,
    backward_sample, certify_rrt_path, join_rrt_branches,
    joint_path_length, rrt_search_issue,
)


class RRTConnectPlanner:
    """Search one snapshot, returning an N-by-5 path or None with a reason.

    Step size is Euclidean joint distance in radians, not human clearance.
    The time bound is cooperative: an individual checker call cannot be
    interrupted, but a result arriving after the deadline is never accepted.
    """

    def __init__(self, collision_filter, step_size=0.15, time_budget=0.5,
                 max_iterations=1000, max_nodes=3000, clock=None, trace=None,
                 project_position=None):
        for name, value in [('step_size', step_size), ('time_budget', time_budget)]:
            if isinstance(value, bool) or not np.isfinite(value) or value <= 0.:
                raise ValueError(f'{name} must be positive and finite')
        for name, value, minimum in [('max_iterations', max_iterations, 1),
                                     ('max_nodes', max_nodes, 2)]:
            if isinstance(value, bool) or not isinstance(value, int) or value < minimum:
                raise ValueError(f'{name} must be an integer >= {minimum}')
        self.checker = collision_filter
        self.lower = np.array(collision_filter.lower, dtype=float, copy=True)
        self.upper = np.array(collision_filter.upper, dtype=float, copy=True)
        if (self.lower.shape != (5,) or self.upper.shape != (5,)
                or not np.isfinite(self.lower).all() or not np.isfinite(self.upper).all()
                or np.any(self.lower >= self.upper)):
            raise ValueError('RRT-Connect requires finite ordered five-joint bounds')
        self.step_size = float(step_size)
        self.time_budget = float(time_budget)
        self.max_iterations = max_iterations
        self.max_nodes = max_nodes
        self.clock = time.perf_counter if clock is None else clock
        self.last_plan_failure = 'NOT_RUN'
        self.last_error = None
        self.last_statistics = {}
        self.trace = trace
        self.project_position = project_position

    def _sample(self, tree, goal, random):
        name = 'start' if tree.from_start else 'goal'
        kind = 'uniform'
        sample = None
        if tree.from_start and self.last_statistics['iterations'] == 1:
            sample = self._backward_sample(tree.point(0), goal)
            if sample is not None:
                kind = 'backward'
        if sample is None:
            sample = random.uniform(self.lower, self.upper)
        if self.trace is not None:
            self._event('SAMPLE_GENERATED', tree=name, q=sample.tolist(), sample_kind=kind)
        return sample

    def _backward_sample(self, start, goal):
        """Rank bounded joint probes by end-effector displacement away from the goal."""
        if self.project_position is None:
            return None
        result = backward_sample(
            start, goal, self.lower, self.upper, self.step_size,
            lambda q: self.project_position(np.asarray(q, dtype=float)), self._alive)
        if result is None:
            return None
        point, projection_m = result
        self.last_statistics['backward_sample_projection_m'] = projection_m
        return np.asarray(point)

    def _event(self, event, **fields):
        if self.trace is not None:
            self.trace.emit(event, iteration=self.last_statistics['iterations'], **fields)

    def _stop(self, reason):
        self.last_plan_failure = reason
        return False

    def _alive(self):
        if self.last_plan_failure != 'SEARCHING':
            return False
        issue = rrt_search_issue(
            self.checker.environment_revision == self.revision,
            self.checker.human_obstacles_enabled,
            lambda: self.checker.human_data_ready(), self.clock, self.deadline)
        return True if issue is None else self._stop(issue)

    def _query(self, kind, *arguments):
        if not self._alive():
            return False
        self.last_statistics[kind + '_checks'] += 1
        try:
            method = getattr(self.checker, 'is_' + kind + '_valid')
            valid = bool(method(*arguments))
        except Exception as error:
            self.last_error = f'{type(error).__name__}: {error}'
            return self._stop('COLLISION_CHECK_ERROR')
        alive = self._alive()
        if self.trace is not None and not (alive and valid):
            failure = getattr(self.checker, 'last_' + kind + '_validation_failure', None) or {}
            self.query_reason = (
                self.last_plan_failure if not alive else failure.get('reason')
                or (failure.get('state') or {}).get('reason')
                or ('STATE_INVALID' if kind == 'state' else 'EDGE_INVALID'))
        return alive and valid

    def _nearest(self, tree, target):
        return tree.nearest(target)

    def _extend(self, tree, target):
        if not self._alive():
            return ExtensionStatus.TRAPPED, None
        nearest = self._nearest(tree, target)
        if nearest is None:
            return ExtensionStatus.TRAPPED, None
        name = 'start' if tree.from_start else 'goal'
        if self.trace is not None:
            self._event('NEAREST_SELECTED', tree=name, q=tree.point(nearest).tolist(),
                        node=nearest)
        parent = tree.point(nearest)
        def check(kind, *points):
            if self._query(kind, *points):
                return True
            candidate = points[-1] if kind == 'state' or tree.from_start else points[0]
            self._rejection(name, candidate, parent, kind)
            return False

        status, index = tree.extend(
            nearest, target, self.step_size, self.last_statistics['nodes'] >= self.max_nodes,
            self.revision, lambda: self._stop('NODE_LIMIT'),
            lambda point: check('state', point), lambda a, b: check('edge', a, b))
        if index is not None and index != nearest:
            self.last_statistics['nodes'] += 1
            if self.trace is not None:
                self.trace.node(name, tree.point(index), nearest, self.last_statistics['iterations'])
        return status, index

    def _rejection(self, tree, candidate, parent, check):
        if self.trace is not None:
            reason = (self.query_reason if self.last_plan_failure == 'SEARCHING'
                      else self.last_plan_failure)
            self.trace.reject(tree, candidate, parent, reason, check,
                              self.last_statistics['iterations'])

    def _search_trees(self, search, trees, goal, random):
        def grow(tree_index, iteration):
            self.last_statistics['iterations'] = iteration
            tree = trees[tree_index]
            sample = self._sample(tree, goal, random)
            _, node = self._extend(tree, sample)
            return -1 if node is None else node

        def advance(tree_index, target_node, first):
            tree = trees[tree_index]
            target = trees[1 - tree_index].point(target_node)
            name = 'start' if tree.from_start else 'goal'
            if first and self.trace is not None:
                self._event('CONNECT_STARTED', tree=name, q=target.tolist())
            status, node = self._extend(tree, target)
            if self.trace is not None and node is not None:
                event = 'CONNECT_REACHED' if status == ExtensionStatus.REACHED else 'CONNECT_ADVANCED'
                self._event(event, tree=name, q=tree.point(node).tolist())
            return status, -1 if node is None else node

        return search.run(self.max_iterations, self._alive, grow, advance)

    def _connected_path(self, trees, connection):
        path = join_rrt_branches(trees[0], connection[0], trees[1], connection[1])
        return self._finish(np.asarray(path))

    def _finish(self, path):
        failure = certify_rrt_path(
            path, lambda point: self._query('state', point),
            lambda start, goal: self._query('edge', start, goal))
        if failure is not None:
            if self._alive():
                self._stop('PATH_INVALID')
            if self.trace is not None:
                self._event('PATH_REJECTED', reason=self.query_reason
                            if self.last_plan_failure == 'PATH_INVALID'
                            else self.last_plan_failure, check=failure)
            return None
        return self._accept_path(path)

    def _accept_path(self, path):
        if not self._alive():
            return None
        self.last_plan_failure = 'NONE'
        self.last_statistics['waypoints'] = len(path)
        self.last_statistics['path_length_rad'] = joint_path_length(path)
        if self.trace is not None:
            self.trace.path = path.tolist()
        return path.copy()

    def plan(self, start, goal, seed=0):
        """Build two temporary trees. A fixed seed reproduces the sampling.

        Failure due to a search limit is not a proof that no geometric path
        exists. Start/goal inside a human margin are rejected by normal rules.
        """
        began = self.clock()
        self.deadline = began + self.time_budget
        self.revision = self.checker.environment_revision
        self.last_plan_failure = 'SEARCHING'
        self.last_error = None
        self.last_statistics = {
            'iterations': 0, 'nodes': 0, 'state_checks': 0, 'edge_checks': 0,
            'waypoints': 0, 'path_length_rad': None,
        }
        if self.trace is not None:
            self.trace.reset()
        self._event('SEARCH_STARTED')
        try:
            try:
                start = np.array(start, dtype=float, copy=True)
                goal = np.array(goal, dtype=float, copy=True)
                if (start.shape != (5,) or goal.shape != (5,)
                        or not np.isfinite(start).all() or not np.isfinite(goal).all()
                        or isinstance(seed, bool) or not isinstance(seed, int) or seed < 0):
                    raise ValueError('Invalid configuration or random seed')
                if any(np.any(q < self.lower) or np.any(q > self.upper) for q in (start, goal)):
                    raise ValueError('Configuration outside sampling bounds')
            except (TypeError, ValueError):
                self._stop('INVALID_INPUT')
                return None
            if not self._query('state', start):
                self._rejection('start', start, start, 'state')
                if self._alive():
                    self._stop('START_INVALID')
                return None
            if self.trace is not None:
                self.trace.node('start', start)
            if not self._query('state', goal):
                self._rejection('goal', goal, goal, 'state')
                if self._alive():
                    self._stop('GOAL_INVALID')
                return None
            if self.trace is not None:
                self.trace.node('goal', goal)
            if np.array_equal(start, goal):
                return self._finish(start[None, :])
            self.last_statistics['nodes'] = 2
            if self._query('edge', start, goal):
                self._event('DIRECT_CONNECTION')
                return self._finish(np.vstack((start, goal)))
            self._rejection('start', goal, start, 'edge')
            if not self._alive():
                return None
            trees = [RrtTree(start, self.max_nodes, True), RrtTree(goal, self.max_nodes, False)]
            connection = self._search_trees(BidirectionalSearch(), trees, goal, np.random.default_rng(seed))
            if connection is not None:
                return self._connected_path(trees, connection)
            if self._alive():
                self._stop('ITERATION_LIMIT')
            return None
        finally:
            if self.trace is not None:
                self.trace.finish(self.trace.path if self.last_plan_failure == 'NONE' else None,
                                  self.last_plan_failure)
            self.last_statistics.update(
                reason=self.last_plan_failure, environment_revision=self.revision,
                elapsed_s=float(self.clock() - began), seed=seed,
            )



class RRTConnectSession(RRTConnectPlanner):
    """Adapt worker collision and trace callbacks to a persistent C++ session."""

    def __init__(self, *args, session_factory=RrtSession, **kwargs):
        super().__init__(*args, **kwargs)
        self.session_factory = session_factory
        self.session = None
        self.trees = None

    @property
    def slices(self):
        return 0 if self.session is None else self.session.slices

    def request_repair(self):
        if self.session is not None:
            self.session.request_repair()
        if self.trace is not None:
            self.trace.path = []
            self._event('VALIDATION_FEEDBACK')

    def _branch_valid(self, tree, index):
        name = 'start' if tree.from_start else 'goal'

        def pruned(node):
            if self.trace is not None:
                for i, marker in enumerate(self.trace.trees[name]):
                    if i < tree.size:
                        marker['active'] = tree.active(i)
                        marker['verified'] = False
                self._event('SUBTREE_DISABLED', tree=name, node=node)

        def certified(node):
            if self.trace is not None and node < len(self.trace.trees[name]):
                self.trace.trees[name][node]['verified'] = True

        return tree.certify(
            index, self.revision, lambda point: self._query('state', point),
            lambda a, b: self._query('edge', a, b), self._alive, pruned, certified)

    def _nearest(self, tree, target):
        return tree.nearest_valid(target, self._alive, lambda i: self._branch_valid(tree, i))

    def _finish(self, path):
        # Every root-chain state and directed edge used to connect the trees
        # was certified by _branch_valid/_extend on this snapshot. Do not repeat
        # an entire route within a short search slice: the coordinator MUST run
        # its separate fresh-scene prepare_execution_path job before adoption.
        return self._accept_path(path)

    def _check_direct(self):
        if self._query('edge', self.start, self.goal):
            self._event('DIRECT_CONNECTION')
            return True
        if self._alive():
            self._rejection('start', self.goal, self.start, 'edge')
        return False

    def plan_slice(self, start, goal, seed=0):
        began = self.clock()
        self.deadline = began + self.time_budget
        self.revision = self.checker.environment_revision
        self.last_plan_failure = 'SEARCHING'
        self.last_error = None
        start, goal = np.asarray(start), np.asarray(goal)
        if self.session is None:
            if (start.shape != (5,) or goal.shape != (5,)
                    or not np.isfinite([start, goal]).all()
                    or np.any(start < self.lower) or np.any(start > self.upper)
                    or np.any(goal < self.lower) or np.any(goal > self.upper)):
                self._stop('INVALID_INPUT')
                return None
            self.start, self.goal = start.copy(), goal.copy()
            self.session = self.session_factory(start, goal, self.max_nodes)
            self.session.begin_slice()
            self.trees = [self.session.tree(0), self.session.tree(1)]
            self.random = np.random.default_rng(seed)
            self.last_statistics = dict(iterations=0, nodes=2, state_checks=0,
                                        edge_checks=0, waypoints=0, path_length_rad=None)
            if self.trace is not None:
                self.trace.reset()
                self.trace.node('start', self.start)
                self.trace.node('goal', self.goal)
            self._event('SEARCH_STARTED')
        else:
            self.session.begin_slice()
            if start.shape != (5,) or goal.shape != (5,) or not self.session.matches(start, goal):
                self._stop('SESSION_CONTEXT_CHANGED')
                return None
            if self.trace is not None:
                for tree, name in zip(self.trees, ('start', 'goal')):
                    for i, node in enumerate(self.trace.trees[name]):
                        node['verified'] = tree.certified(i) == self.revision
            self._event('SEARCH_RESUMED', slice=self.slices)
        try:
            preparation = self.session.prepare(
                lambda tree, index: self._branch_valid(self.trees[tree], index),
                self._alive, self._check_direct)
            if preparation == SlicePreparation.DIRECT:
                return self._finish(np.array([self.start, self.goal]))
            if preparation == SlicePreparation.START_INVALID:
                self._stop('START_INVALID')
                return None
            if preparation == SlicePreparation.GOAL_INVALID:
                self._stop('GOAL_INVALID')
                return None
            if preparation == SlicePreparation.INTERRUPTED:
                return None

            connection = self._search_trees(self.session, self.trees, self.goal, self.random)
            if connection is not None:
                return self._connected_path(self.trees, connection)
            if self._alive():
                self._stop('ITERATION_LIMIT')
            return None
        finally:
            if self.last_plan_failure == 'TIME_BUDGET_EXHAUSTED':
                self.last_plan_failure = 'SEARCH_PAUSED'
            if self.trace is not None and self.last_plan_failure != 'SEARCH_PAUSED':
                self.trace.finish(self.trace.path if self.last_plan_failure == 'NONE' else None,
                                  self.last_plan_failure)
            self.last_statistics.update(reason=self.last_plan_failure, slices=self.slices,
                                        active_nodes=sum(t.active_count() for t in self.trees),
                                        environment_revision=self.revision,
                                        elapsed_s=float(self.clock() - began), seed=seed)
