#!/usr/bin/env python3

from pathlib import Path
import time

from cra_planning_native import (
    GoalAttempt, GraphGoalAttempts, OrderedSegmentProgress, configured_planner,
    contact_retreat_for_scene, margin_retreat_for_scene, load_roadmap,
)

import numpy as np
import yaml

import cra_planning_native as path_validation
from cra_planning_native import RoadmapPlanner
from planning_test_reference.astar_execution import astar_settings
from planning_test_reference.collision_filter import CollisionFilter
from planning_test_reference.goal_selection import GoalSelector


class PathPlanner:
    def __init__(self, graph_path, model_path, config_path):
        self.graph_path = Path(graph_path)
        self.model_path = Path(model_path)

        with Path(config_path).open(encoding="utf-8") as file:
            config = yaml.safe_load(file)

        self.joint_names = list(config["robot"]["joints"])

        if len(self.joint_names) != 5:
            raise ValueError("Expected five robot joints")

        self.joint_q, self.joint_edges, self.joint_costs, self.joint_eof = load_roadmap(
            str(self.graph_path))

        planning_config = config["planning"]
        self.planner_mode = configured_planner(planning_config) or 'combined'
        self.astar_execution_config = astar_settings(planning_config)
        self.goal_selector = GoalSelector(config)
        self.goal_seed = None
        self.goal_empty_until = None
        self.goal_require_human = bool(planning_config.get('human_avoidance', {}).get(
            'enabled', False))
        joint_config = planning_config["joint_graph"]

        self.max_joint_delta = float(
            joint_config["max_joint_delta"]
        )
        self.max_goal_candidates = int(joint_config.get("max_candidates", 4))
        if self.max_goal_candidates < 1:
            raise ValueError("max_candidates must be positive")

        self.max_segment_delta = float(
            config["motion"]["joint"]["max_segment_delta"]
        )
        self.joint_goal_tolerance = float(config["motion"]["joint"]["tolerance"])
        progress = planning_config.get("execution_progress", {})
        self.segment_progress_enabled = progress.get("enabled", True)
        if not isinstance(self.segment_progress_enabled, bool):
            raise ValueError("execution_progress.enabled must be boolean")
        self.execution_progress_config = {
            "corridor_tolerance": progress.get("corridor_tolerance", .04),
            "confirmation_samples": progress.get("confirmation_samples", 2),
            "handoff_fraction": progress.get("handoff_fraction", .9),
            "max_feedback_step": progress.get("max_feedback_step", .05),
        }
        # Validate settings at startup, without running any robot queries.
        OrderedSegmentProgress(np.zeros((2, 5)), **self.execution_progress_config)

        if any(not np.isfinite(value) or value <= 0. for value in (
            self.max_segment_delta, self.joint_goal_tolerance,
        )):
            raise ValueError("Invalid joint segment delta or tolerance")

        self.collision_filter = CollisionFilter(
            model_path=self.model_path,
            joint_names=self.joint_names,
            safety_margin=float(
                planning_config["obstacle_safety_margin"]
            ),
            human_report_cache_size=planning_config.get(
                "collision_checks", {},
            ).get("human_report_cache_size", 256),
        )

        self.planner = RoadmapPlanner(
            joint_q=self.joint_q,
            joint_edges=self.joint_edges,
            joint_costs=self.joint_costs,
            collision_filter=self.collision_filter,
            max_joint_delta=self.max_joint_delta,
        )

        self.current_path = None
        self.goal_q = None
        self.path_revision = None
        self.last_plan_failure = "NONE"
        self.last_human_retreat_failure = "NONE"
        self.last_human_retreat_statistics = None
        self.safe_recovery_path = None

        self.valid_node_mask = None
        self.valid_edge_mask = None
        self.graph_filter_revision = None

    def human_data_ready(self):
        return path_validation.human_data_ready(self.collision_filter)

    def select_goal(self, target, goal_tolerance, target_clearance):
        return next(self.goal_candidates(target, goal_tolerance, target_clearance), None)

    def goal_candidates(self, target, goal_tolerance, target_clearance):
        for candidate in self.goal_candidates_steps(target, goal_tolerance, target_clearance):
            if candidate is not None:
                yield candidate

    def goal_candidates_steps(self, target, goal_tolerance, target_clearance):
        yield from self.goal_selector.candidates_steps(
            self, target, goal_tolerance, target_clearance)

    def find_alternative_goal_path(self, start, target, failed_goal,
                                   goal_tolerance, target_clearance):
        """Try other valid joint goals for the same Cartesian target bounds.

        Return the successful joint goal, with its fully validated path stored
        as usual. Do not retry alternatives for unsafe input or expired data.
        """
        if self.last_plan_failure != "NO_GRAPH_PATH":
            return None
        revision = self.collision_filter.environment_revision
        candidates = self.goal_candidates(target, goal_tolerance, target_clearance)
        attempts = GraphGoalAttempts(self.max_goal_candidates)
        attempts.add(failed_goal)
        for goal in candidates:
            attempt = attempts.add(goal)
            if attempt == GoalAttempt.DUPLICATE:
                continue
            if attempt == GoalAttempt.LIMIT:
                break
            if self.collision_filter.environment_revision != revision:
                self._plan_failed("ENVIRONMENT_CHANGED", "environment changed between goals")
                return None
            print(f"[PathPlanner] Trying Cartesian goal candidate {attempts.count}/"
                  f"{self.max_goal_candidates}", flush=True)
            if self.plan(start, goal):
                return goal.copy()
            if self.last_plan_failure != "NO_GRAPH_PATH":
                return None
        if self.collision_filter.environment_revision != revision:
            self._plan_failed("ENVIRONMENT_CHANGED", "environment changed between goals")
        elif not self.human_data_ready():
            self._plan_failed("HUMAN_VISION_UNKNOWN", "human data expired between goal candidates")
        return None

    def prepare_execution_path(self, path):
        return path_validation.prepare_execution_path(
            path, self.max_segment_delta,
            human_data_ready=self.human_data_ready, is_path_valid=self.is_path_valid,
        )

    def invalidate_graph_filter(self):
        self.valid_node_mask = None
        self.valid_edge_mask = None
        self.graph_filter_revision = None

    def filter_joint_graph(self):
        if not self.human_data_ready():
            raise RuntimeError("Human Vision data unavailable")

        checker = self.collision_filter
        revision = checker.environment_revision

        if (
            self.graph_filter_revision == revision
            and self.valid_node_mask is not None
            and self.valid_edge_mask is not None
        ):
            return (
                self.valid_node_mask.copy(),
                self.valid_edge_mask.copy(),
            )

        valid_nodes = np.array(
            [
                checker.is_state_valid(joints)
                for joints in self.joint_q
            ],
            dtype=bool,
        )

        valid_edges = np.zeros(
            len(self.joint_edges), dtype=bool
        )

        for index, (a, b) in enumerate(self.joint_edges):
            if valid_nodes[a] and valid_nodes[b]:
                valid_edges[index] = checker.is_edge_valid(
                    self.joint_q[a],
                    self.joint_q[b],
                )

        if checker.environment_revision != revision:
            self.invalidate_graph_filter()

            raise RuntimeError(
                "Environment changed during graph filtering"
            )

        self.valid_node_mask = valid_nodes
        self.valid_edge_mask = valid_edges
        self.graph_filter_revision = revision

        return valid_nodes.copy(), valid_edges.copy()

    def get_filter_statistics(self):
        valid_nodes, valid_edges = self.filter_joint_graph()

        return {
            "total_nodes": len(valid_nodes),
            "valid_nodes": int(np.count_nonzero(valid_nodes)),
            "blocked_nodes": int(np.count_nonzero(~valid_nodes)),
            "total_edges": len(valid_edges),
            "valid_edges": int(np.count_nonzero(valid_edges)),
            "blocked_edges": int(np.count_nonzero(~valid_edges)),
            "environment_revision": self.graph_filter_revision,
        }

    def is_path_valid(self, path):
        return path_validation.complete(self.is_path_valid_steps(path))

    def is_path_valid_steps(self, path):
        return (yield from path_validation.is_path_valid_steps(
            path, self.collision_filter, self.human_data_ready))

    def find_safe_recovery_path(self, current_q, max_steps=12):
        """Find a small monotonic contact retreat, including initial contact."""

        self.safe_recovery_path = None

        checker = self.collision_filter
        current = np.asarray(current_q, dtype=float)

        if current.shape != (5,) or not np.isfinite(current).all():
            return None

        path = contact_retreat_for_scene(
            checker, current, max_steps, self.max_segment_delta)
        if not path:
            return None
        result = np.asarray(path)
        self.safe_recovery_path = result.copy()
        return result

    def find_human_margin_retreat(self, current_q, max_steps=32):
        """Find a bounded retreat away from a human, without contact.

        Return only a certified straight joint segment, so execution can be
        revalidated from measured feedback without inferring waypoint progress.
        Prefer leaving the margin; allow certified progress in stages when the
        search budget cannot reach it in a single segment.
        """
        checker = self.collision_filter
        self.last_human_retreat_failure = "NONE"
        began = time.perf_counter()
        stats = dict(step_limit=max_steps, steps=0, endpoint_checks=0, transition_checks=0,
                     screened_candidates=0, initial_clearance_m=None, final_clearance_m=None,
                     gain_m=None, required_gain_m=checker.safety_margin,
                     final_transition_valid=None, stop_condition=None)
        self.last_human_retreat_statistics = stats

        start = np.asarray(current_q, dtype=float)

        def diagnose(q):
            diagnostic = checker.diagnose_state(q)
            reason = diagnostic["reason"]
            if reason == "VALID":
                return "NOT_IN_HUMAN_MARGIN"
            if reason == "HUMAN_COLLISION" and diagnostic["human"]["clearance"] <= 0.:
                return "HUMAN_OVERLAP"
            return reason

        path = None
        if start.shape != (5,):
            stats['endpoint_checks'] = 1
            reason = diagnose(start)
        else:
            retreat = margin_retreat_for_scene(
                checker, start, max_steps, self.max_segment_delta, self.max_joint_delta)
            for key in ("steps", "endpoint_checks", "transition_checks", "screened_candidates",
                        "initial_clearance_m", "final_clearance_m", "gain_m",
                        "final_transition_valid", "stop_condition"):
                stats[key] = getattr(retreat, key)
            reason = retreat.reason
            if retreat.path:
                path = np.asarray(retreat.path)
        self.last_human_retreat_failure = reason
        stats.update(reason=reason, returned_path=path is not None,
                     elapsed_ms=round((time.perf_counter() - began) * 1000., 3))
        return path

    def _plan_failed(self, reason, message, joints=None):
        self.last_plan_failure = reason
        if reason == "HUMAN_VISION_UNKNOWN":
            # Expired observations can leave negative entries in A*'s caches
            # even when the next fresh observation has identical geometry.
            self.planner.reset_collision_cache()

        if joints is not None:
            try:
                diagnostic = self.collision_filter.diagnose_state(joints)
            except Exception as error:
                diagnostic = {
                    "reason": "DIAGNOSTIC_ERROR",
                    "error": f"{type(error).__name__}: {error}",
                }
            message += (
                f"; q={joints.tolist()}, "
                f"revision={self.collision_filter.environment_revision}, "
                f"diagnostic={diagnostic}"
            )

        print(
            f"[PathPlanner] NO_PATH: {message}",
            flush=True,
        )

        return False

    def plan(self, start_q, goal_q):
        return path_validation.complete(self.plan_steps(start_q, goal_q, cooperative=False))

    def plan_steps(self, start_q, goal_q, cooperative=True):
        """Adapt native graph routing to the manager's cooperative generator API."""
        start = np.asarray(start_q, dtype=float)
        goal = np.asarray(goal_q, dtype=float)
        if (start.shape != (5,) or goal.shape != (5,)
                or not np.isfinite(start).all() or not np.isfinite(goal).all()):
            raise ValueError("Invalid start or goal configuration")
        self.current_path = None
        self.path_revision = None
        self.goal_q = goal.copy()
        self.last_plan_failure = "NONE"
        revision = self.collision_filter.environment_revision
        if not self.human_data_ready():
            return self._plan_failed("HUMAN_VISION_UNKNOWN", "Human Vision data unavailable")

        request = self.planner.execution_steps(start, goal)
        try:
            path, reason = yield from request
        finally:
            request.close()
        if not self.human_data_ready():
            return self._plan_failed("HUMAN_VISION_UNKNOWN", "Human Vision data expired during search")
        if self.collision_filter.environment_revision != revision:
            return self._plan_failed("ENVIRONMENT_CHANGED", "environment changed during search")
        if reason != "NONE" or path is None:
            joints = start if reason == "START_INVALID" else goal if reason == "GOAL_INVALID" else None
            return self._plan_failed(reason, "native graph route rejected", joints=joints)
        self.current_path = np.asarray(path, dtype=float).copy()
        self.path_revision = revision
        self.goal_selector.remember(goal)
        print(f"[PathPlanner] PATH_READY: {len(self.current_path)} waypoints", flush=True)
        return True

    def update_obstacle(
        self,
        name,
        position,
        quaternion=None,
        size=None,
    ):
        self.collision_filter.set_obstacle_pose(
            name=name,
            position=position,
            quaternion=quaternion,
            size=size,
        )

        self.path_revision = None
        self.invalidate_graph_filter()

    def remove_obstacle(self, name):
        self.collision_filter.remove_obstacle(name)

        self.path_revision = None
        self.invalidate_graph_filter()

    def replan_if_needed(self, current_q, remaining_path):
        if not self.human_data_ready():
            return "HUMAN_VISION_UNKNOWN", None

        if self.goal_q is None:
            return "NO_GOAL", None

        current = np.asarray(current_q, dtype=float)
        remaining = np.asarray(remaining_path, dtype=float)

        if (
            current.shape != (5,)
            or not np.isfinite(current).all()
        ):
            return "INVALID_CURRENT_STATE", None

        if remaining.size == 0:
            remaining = np.empty((0, 5), dtype=float)

        if (
            remaining.ndim != 2
            or remaining.shape[1] != 5
            or not np.isfinite(remaining).all()
        ):
            return "INVALID_REMAINING_PATH", None

        if not self.collision_filter.is_state_valid(current):
            self.current_path = None
            self.path_revision = None

            return "CURRENT_STATE_UNSAFE", None

        candidate = np.vstack(
            (current[None, :], remaining)
        )

        if self.is_path_valid(candidate):
            self.current_path = candidate.copy()
            self.path_revision = (
                self.collision_filter.environment_revision
            )

            return "UNCHANGED", candidate

        if self.plan(current, self.goal_q):
            return "REPLANNED", self.current_path.copy()

        return "NO_PATH", None
