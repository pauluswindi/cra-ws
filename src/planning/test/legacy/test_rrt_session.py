"""Continuation and ancestry validity under changing synthetic collision scenes."""

import unittest
import numpy as np
from cra_planning_native import RrtTree
from rrt_test_adapter import RRTConnectSession
from test_rrt_connect import WallChecker, q


class SessionTests(unittest.TestCase):
    def session(self):
        checker = WallChecker()
        search = RRTConnectSession(checker, clock=lambda: 0.)
        return checker, search

    def test_same_session_retains_rng_and_tree_identity(self):
        checker, search = self.session()
        # Force a cooperative pause after enough checks to grow both trees.
        calls = [0]
        original = search._alive

        def alive():
            calls[0] += 1
            if calls[0] > 60:
                return search._stop('TIME_BUDGET_EXHAUSTED')
            return original()

        search._alive = alive
        start, goal = q(-.8, -.6), q(.8, -.6)
        search.plan_slice(start, goal, seed=9)
        self.assertEqual(search.last_plan_failure, 'SEARCH_PAUSED')
        trees, rng = search.trees[:], search.random
        count = sum(t.size for t in trees)
        self.assertGreater(count, 2)
        search._alive = original
        path = search.plan_slice(start, goal, seed=9)
        self.assertIsNotNone(path)
        self.assertIs(search.trees[0], trees[0])
        self.assertIs(search.random, rng)
        self.assertGreaterEqual(sum(t.size for t in trees), count)
        self.assertEqual(search.slices, 2)

    def test_blocked_parent_disables_descendants_but_preserves_sibling(self):
        checker, search = self.session()
        tree = RrtTree(q(0., 0.), search.max_nodes, True)
        for point, parent in zip([q(.1, 0.), q(.2, 0.), q(0., .2)], [0, 1, 0]):
            tree.append(point, parent, -1)
        search.revision = checker.environment_revision
        search.last_plan_failure = 'SEARCHING'
        search.deadline = float('inf')
        search.last_statistics = dict(state_checks=0, edge_checks=0)
        checker.is_state_valid = lambda point: not np.array_equal(point, tree.point(1))
        checker.is_edge_valid = lambda *_: True
        self.assertFalse(search._branch_valid(tree, 2))
        self.assertFalse(tree.active(1))
        self.assertFalse(tree.active(2))
        self.assertTrue(search._branch_valid(tree, 3))
        self.assertTrue(tree.active(3))

    def test_goal_change_cannot_reuse_old_roots(self):
        _, search = self.session()
        a, b = q(-.8, .7), q(.8, .7)
        search.plan_slice(a, b)
        self.assertIsNone(search.plan_slice(a, q(.7, .7)))
        self.assertEqual(search.last_plan_failure, 'SESSION_CONTEXT_CHANGED')

    def test_changed_scene_rechecks_previously_certified_parent_chain(self):
        checker, search = self.session()
        tree = RrtTree(q(0., 0.), search.max_nodes, True)
        for point, parent in zip([q(.1, 0.), q(.2, 0.)], [0, 1]):
            tree.append(point, parent, -1)
        search.revision = checker.environment_revision
        search.last_plan_failure = 'SEARCHING'
        search.deadline = float('inf')
        search.last_statistics = dict(state_checks=0, edge_checks=0)
        checker.is_state_valid = lambda _: True
        checker.is_edge_valid = lambda *_: True
        self.assertTrue(search._branch_valid(tree, 2))
        checker.environment_revision += 1
        search.revision = checker.environment_revision
        checker.is_edge_valid = lambda a, b: not np.array_equal(b, tree.point(1))
        self.assertFalse(search._branch_valid(tree, 2))
        self.assertTrue(tree.active(0))
        self.assertFalse(tree.active(1))
        self.assertFalse(tree.active(2))

    def test_returned_route_has_all_directed_edges_certified(self):
        checker, search = self.session()
        path = search.plan_slice(q(-.8, -.6), q(.8, -.6), seed=9)
        self.assertIsNotNone(path)
        for a, b in zip(path[:-1], path[1:]):
            self.assertIn((tuple(a), tuple(b)), checker.directed_certificates)

    def test_nearest_falls_back_to_valid_sibling_after_pruning_subtree(self):
        checker, search = self.session()
        tree = RrtTree(q(0., 0.), search.max_nodes, True)
        for point, parent in zip([q(.1, 0.), q(.2, 0.), q(.2, .05)], [0, 1, 0]):
            tree.append(point, parent, -1)
        search.revision = checker.environment_revision
        search.last_plan_failure = 'SEARCHING'
        search.deadline = float('inf')
        search.last_statistics = dict(state_checks=0, edge_checks=0)
        checker.is_state_valid = lambda point: not np.array_equal(point, tree.point(1))
        checker.is_edge_valid = lambda *_: True

        self.assertEqual(search._nearest(tree, tree.point(2)), 3)
        self.assertFalse(tree.active(2))
