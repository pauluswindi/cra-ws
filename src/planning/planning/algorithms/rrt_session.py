"""Resumable two-tree RRT-Connect with lazy root-chain certification.

A session owns topology and RNG only. Scene certificates never survive a scene
revision. Inactive subtrees are not reattached or reactivated in this version.
"""

import numpy as np

from planning.algorithms.rrt_connect import RRTConnectPlanner, _Tree


class RRTConnectSession(RRTConnectPlanner):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.trees = None
        self.slices = 0
        self.connection = None
        self.repair_pending = False

    def request_repair(self):
        # Certificates are discarded; topology and sampling history survive.
        if self.trees is not None:
            for tree in self.trees:
                tree.certified[:] = -1
            self.repair_pending = True
        if self.trace is not None:
            self.trace.path = []
            self._event('VALIDATION_FEEDBACK')

    def _new_tree(self, q, from_start):
        tree = _Tree(q, self.max_nodes, from_start)
        tree.active = np.ones(self.max_nodes, dtype=bool)
        tree.certified = np.full(self.max_nodes, -1, dtype=np.int64)
        return tree

    def _prune(self, tree, index):
        tree.active[index] = False
        for i in range(index + 1, tree.size):
            if not tree.active[tree.parents[i]]:
                tree.active[i] = False
        name = 'start' if tree.from_start else 'goal'
        if self.trace is not None:
            for i, node in enumerate(self.trace.trees[name]):
                if i < tree.size:
                    node['active'] = bool(tree.active[i])
                    node['verified'] = False
            self._event('SUBTREE_DISABLED', tree=name, node=index)

    def _branch_valid(self, tree, index):
        chain = []
        current = index
        while current >= 0:
            if not tree.active[current]:
                return False
            if tree.certified[current] == self.revision:
                break
            chain.append(current)
            current = int(tree.parents[current])
        for i in reversed(chain):
            if not self._query('state', tree.points[i]):
                if self._alive():
                    self._prune(tree, i)
                return False
            parent = tree.parents[i]
            if parent >= 0:
                edge = (tree.points[parent], tree.points[i]) if tree.from_start else (
                    tree.points[i], tree.points[parent])
                if not self._query('edge', *edge):
                    if self._alive():
                        self._prune(tree, i)
                    return False
            tree.certified[i] = self.revision
            name = 'start' if tree.from_start else 'goal'
            if self.trace is not None and i < len(self.trace.trees[name]):
                self.trace.trees[name][i]['verified'] = True
        return True

    def _nearest(self, tree, target):
        delta = tree.points[:tree.size] - target
        distances = np.einsum('ij,ij->i', delta, delta)
        distances[~tree.active[:tree.size]] = np.inf
        if not self._alive():
            return None
        nearest = int(np.argmin(distances))
        if tree.active[nearest] and self._branch_valid(tree, nearest):
            return nearest
        if not self._alive():
            return None
        # Sort only when the exact nearest branch cannot be reused.
        distances[nearest] = np.inf
        for index in np.argsort(distances, kind='stable'):
            if not self._alive():
                break
            if index != nearest and tree.active[index] and self._branch_valid(tree, int(index)):
                return int(index)
        return None

    def _finish(self, path):
        # Every root-chain state and directed edge used to connect the trees
        # was certified by _branch_valid/_extend on this snapshot. Do not repeat
        # an entire route within a short search slice: the coordinator MUST run
        # its separate fresh-scene prepare_execution_path job before adoption.
        if not self._alive():
            return None
        self.last_plan_failure = 'NONE'
        self.last_statistics['waypoints'] = len(path)
        self.last_statistics['path_length_rad'] = float(
            np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
        if self.trace is not None:
            self.trace.path = path.tolist()
        return path.copy()

    def plan_slice(self, start, goal, seed=0):
        began = self.clock()
        self.deadline = began + self.time_budget
        self.revision = self.checker.environment_revision
        self.last_plan_failure = 'SEARCHING'
        self.last_error = None
        self.slices += 1
        if self.trees is None:
            self.start, self.goal = np.asarray(start).copy(), np.asarray(goal).copy()
            if (self.start.shape != (5,) or self.goal.shape != (5,)
                    or not np.isfinite([self.start, self.goal]).all()
                    or np.any(self.start < self.lower) or np.any(self.start > self.upper)
                    or np.any(self.goal < self.lower) or np.any(self.goal > self.upper)):
                self._stop('INVALID_INPUT')
                return None
            self.trees = [self._new_tree(self.start, True), self._new_tree(self.goal, False)]
            self.random = np.random.default_rng(seed)
            self.turn = 0
            self.last_statistics = dict(iterations=0, nodes=2, state_checks=0,
                                        edge_checks=0, waypoints=0, path_length_rad=None)
            if self.trace is not None:
                self.trace.reset()
                self.trace.node('start', self.start)
                self.trace.node('goal', self.goal)
            self._event('SEARCH_STARTED')
        elif not np.array_equal(start, self.start) or not np.array_equal(goal, self.goal):
            self._stop('SESSION_CONTEXT_CHANGED')
            return None
        else:
            if self.trace is not None:
                for tree, name in zip(self.trees, ('start', 'goal')):
                    for i, node in enumerate(self.trace.trees[name]):
                        node['verified'] = bool(tree.certified[i] == self.revision)
            self._event('SEARCH_RESUMED', slice=self.slices)
        try:
            for tree, reason in zip(self.trees, ('START_INVALID', 'GOAL_INVALID')):
                if not self._branch_valid(tree, 0):
                    if self._alive():
                        self._stop(reason)
                    return None
            if self.repair_pending:
                if self.connection is not None:
                    for tree_index, node in self.connection:
                        self._branch_valid(self.trees[tree_index], node)
                        if not self._alive():
                            return None
                self.repair_pending = False
            if self.slices == 1:
                if self._query('edge', self.start, self.goal):
                    self._event('DIRECT_CONNECTION')
                    return self._finish(np.array([self.start, self.goal]))
                if self._alive():
                    self._rejection('start', self.goal, self.start, 'edge')
            while self.last_statistics['iterations'] < self.max_iterations and self._alive():
                self.last_statistics['iterations'] += 1
                first, second = self.trees[self.turn], self.trees[1 - self.turn]
                sample = self._sample(first, self.goal, self.random)
                status, index = self._extend(first, sample)
                if status != 'TRAPPED':
                    status, other = self._connect(second, first.points[index])
                    if status == 'REACHED':
                        self.connection = ((self.turn, index), (1 - self.turn, other))
                        a, b = first.root_path(index), second.root_path(other)
                        forward, backward = (a, b) if first.from_start else (b, a)
                        return self._finish(np.vstack((forward, backward[-2::-1])))
                self.turn = 1 - self.turn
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
                                        active_nodes=sum(int(t.active[:t.size].sum())
                                                         for t in self.trees),
                                        environment_revision=self.revision,
                                        elapsed_s=float(self.clock() - began), seed=seed)
