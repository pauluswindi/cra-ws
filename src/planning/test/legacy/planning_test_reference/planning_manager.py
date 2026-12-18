#!/usr/bin/env python3

import time
from copy import deepcopy

from cra_planning_native import (
    MotionResponse, OrderedSegmentProgress, PlanningRuntimeState, PlanningDecision,
    run_planning_cycle, dispatch_planning_path,
    RrtManagerAction, SearchMotionContext, TargetChange,
    advance_direct_waypoints,
    can_recover_motion_error, can_switch_to_dijkstra,
    choose_rrt_manager_action,
    execution_progress_report, graph_search_context_issue, graph_timeout_fallback,
    rrt_admission_issue, rrt_candidate_context_issue, rrt_motion_idle,
    rrt_prepared_path_issue,
    rrt_revalidation_context_issue, rrt_start_moved,
)

import numpy as np

from planning_test_reference.profiling import PlanningProfiler, profiled
from planning_test_reference.astar_execution import GraphSearch, GraphSearchWorkspace, astar_settings
from cra_planning_native import validation_detail


class PlanningManager(PlanningRuntimeState):
    def __init__(
        self,
        path_planner,
        goal_tolerance=0.12,
        target_clearance=0.04,
        feedback_timeout=1.0,
        obstacle_timeout=1.0,
        command_timeout=2.0,
        execute_path=False,
        recovery_settle_time=0.5,
        recovery_stability_tolerance=0.01,
        human_avoidance_enabled=False,
        simulation_only_ignore_unknown=False,
        human_margin_recovery_enabled=False,
        profiling_enabled=False,
    ):
        super().__init__()
        self.planner = path_planner
        self.planner_mode = getattr(path_planner, 'planner_mode', 'combined')
        if self.planner_mode not in ('gng', 'rrt', 'combined'):
            raise ValueError('Invalid primary planner mode')
        self.profiler = PlanningProfiler(path_planner.collision_filter, profiling_enabled)
        self.astar_config = getattr(path_planner, 'astar_execution_config', astar_settings({}))
        self.graph_search = None
        self.last_graph_search = None
        # One deadline spans the snapshot jobs for the current planning request.
        self.graph_search_deadline = None
        self.graph_algorithm = self.astar_config['algorithm']
        self.graph_using_dijkstra = self.graph_algorithm == 'dijkstra'
        self.graph_workspace = (GraphSearchWorkspace(path_planner)
                                if self.astar_config['mode'] == 'incremental' else None)

        self.goal_tolerance = float(goal_tolerance)
        self.target_clearance = float(target_clearance)
        self.feedback_timeout = float(feedback_timeout)
        self.obstacle_timeout = float(obstacle_timeout)
        self.command_timeout = float(command_timeout)
        self.execute_path = bool(execute_path)
        self.recovery_settle_time = float(recovery_settle_time)
        self.recovery_stability_tolerance = float(
            recovery_stability_tolerance
        )

        self.human_avoidance_enabled = bool(human_avoidance_enabled)
        self.human_report = {"status": "UNKNOWN", "clearance": None}
        self.last_error = None
        self.last_path_failure = None
        self.path_failure_sequence = 0
        self.execution_path_id = 0
        self.execution_progress_reason = "NO_EXECUTION"
        # Each failed primary attempt can optionally request one bounded fallback.
        self.graph_attempt_sequence = 0
        self.last_graph_failure = None
        self.rrt_primary_attempt = None
        self.rrt_trigger = None
        self.rrt_wait_timeout = 1.2
        self.rrt_validation_budget = .5
        self.rrt_handoff_validation = None
        self.rrt_fallback_attempt = None
        self.rrt_fallback_result = None
        self.rrt_refresh_attempt = None
        self.segment_progress = None
        self.segment_progress_path = None
        self.human_revision = None
        self.simulation_only_ignore_unknown = bool(
            simulation_only_ignore_unknown
        )
        self.human_retry_count = 0
        self.human_retry_revision = None
        self.human_retry_q = None
        self.human_retry_ready = None
        self.human_margin_recovery_enabled = bool(
            human_margin_recovery_enabled and simulation_only_ignore_unknown
        )
        self.human_margin_previous_q = None
        self.human_margin_attempt_revision = None
        self.human_margin_attempt_q = None
        self.human_margin_attempt_time = None
        self.human_margin_attempt_ready = None
        self.human_margin_block_reason = "NO_CERTIFIED_RETREAT"
        self.safe_position_attempted_revision = None

        values = (
            self.goal_tolerance,
            self.feedback_timeout,
            self.obstacle_timeout,
            self.command_timeout,
            self.recovery_settle_time,
            self.recovery_stability_tolerance,
        )

        if any(not np.isfinite(v) or v <= 0 for v in values):
            raise ValueError("Invalid PlanningManager configuration")

        if not 0 <= self.target_clearance < self.goal_tolerance:
            raise ValueError("Invalid target clearance")

        self.current_q = None
        self.current_velocity = None
        self.goal_q = None
        self.current_path = None

        self.last_obstacles = {}

        self.recovery_start_q = None
        self.recovery_start_time = None

        self.failed_execution_path = None
        self.last_execution_path = None
        self.execution_next_waypoint = 1

        self.safe_recovery_initial_state = None

        if self.human_avoidance_enabled:
            self.planner.collision_filter.enable_human_obstacles(True)

    def update_human_snapshot(self, snapshot):
        """Update human geometry without triggering replanning."""

        checker = self.planner.collision_filter
        checker.set_human_capsules(snapshot)
        self.human_status = snapshot.status
        self.human_reason = snapshot.reason
        if snapshot.status == "OBSERVED":
            self.human_observed_since_empty = True
            if self.human_avoidance_enabled:
                checker.enable_human_obstacles(True)
        self.human_empty_until = None
        if snapshot.status == "EMPTY" and not snapshot.capsules:
            deadline = time.monotonic() + checker.human_data_timeout
            expires_at = getattr(snapshot, "expires_at", None)
            self.human_empty_until = (
                deadline if expires_at is None else min(expires_at, deadline)
            )

    def _record_error(self, context, error):
        self.last_error = f"{context}: {type(error).__name__}: {error}"

    def _set_human_report(self, report):
        self.human_report = dict(
            report,
            detection_status=self.human_status,
            revision=self.planner.collision_filter.environment_revision,
            joints=None if self.current_q is None else self.current_q.tolist(),
        )

    def _remember_human_block(self):
        self.human_replan_blocked = True
        checker = self.planner.collision_filter
        self.human_retry_revision = checker.environment_revision
        self.human_retry_ready = checker.human_data_ready()
        self.human_retry_q = (
            None if self.current_q is None else self.current_q.copy()
        )

    def _retry_human_plan(self):
        """Retry a blocked request only after geometry or measured state changes."""
        checker = self.planner.collision_filter
        selector = getattr(self.planner, 'goal_selector', None)
        delayed_retry = selector is not None and selector.retry_due(time.monotonic())
        moved = (
            self.current_q is not None
            and self.human_retry_q is not None
            and np.max(np.abs(self.current_q - self.human_retry_q))
            > self.recovery_stability_tolerance
        )
        if (
            self.human_replan_blocked
            and not self._stop_required()
            and (
                checker.environment_revision != self.human_retry_revision
                or checker.human_data_ready() != self.human_retry_ready
                or moved or delayed_retry
            )
        ):
            self.human_replan_blocked = False
            self.planning_required = True
            self.recovery_blocked = False

    def _fresh_empty_human_scene(self):
        return self.runtime_empty_scene_fresh(time.monotonic())

    def simulation_camera_optional(self):
        return self.runtime_camera_optional()

    def _wait_for_human_validation(self, reason, status="HUMAN_VISION_UNKNOWN"):
        """Keep the route while STOP cancels motion with uncertain geometry."""
        self.human_validation_pending = True
        self.human_path_validation_reason = reason
        if self.human_margin_recovery_active:
            # Margin retreats need their dedicated fresh monotonic certificate.
            self.human_margin_waiting_for_data = True
            self.invalidate_path()
            return "HUMAN_RETREAT_DATA_UNKNOWN"
        if (
            self._stop_required() and self.last_execution_path is not None
            and self.current_path is not None and not self.planning_required
        ):
            self.human_paused_execution = True
        return status

    def _advance_execution_progress(self, previous, current):
        """Retain direct passage and collect local candidates without geometry work."""
        self._advance_direct_waypoints(previous, current)
        path = self.last_execution_path
        if not self.planner.segment_progress_enabled or path is None or not self._stop_required():
            self.segment_progress = None
            self.segment_progress_path = None
            return
        if previous is None or self.segment_progress_path is not path:
            self.segment_progress = OrderedSegmentProgress(
                path, next_waypoint=self.execution_next_waypoint,
                **self.planner.execution_progress_config)
            self.segment_progress_path = path
        if previous is None:
            return
        self.segment_progress.synchronize(self.execution_next_waypoint)
        self.segment_progress.observe(previous, current)
        reason = self.segment_progress.reason
        if reason in ("FEEDBACK_JUMP", "INVALID_FEEDBACK", "OUTSIDE_LOCAL_CORRIDOR",
                      "FEEDBACK_CHORD_OUTSIDE_CORRIDOR", "BACKWARD_APPROACH"):
            self.segment_progress = OrderedSegmentProgress(
                path, next_waypoint=self.execution_next_waypoint,
                **self.planner.execution_progress_config)
            self.segment_progress.reason = reason
            self.execution_progress_reason = "SEGMENT_" + reason
        if self.segment_progress.next_waypoint > self.execution_next_waypoint:
            self.execution_progress_reason = "SEGMENT_CANDIDATE_PENDING_VALIDATION"

    def _advance_direct_waypoints(self, previous, current):
        """Recognize the next waypoint only, using ordered measured passage.

        A nearest waypoint over the whole path could skip a future loop. The
        short feedback chord also recognizes a corner crossed between samples,
        within Motion's existing joint goal tolerance (not a collision margin).
        Unknown or discontinuous feedback leaves the old cursor in place.
        """
        path = self.last_execution_path
        if path is None or not self._stop_required() or previous is None:
            self.execution_progress_reason = (
                "NO_CONTINUOUS_FEEDBACK" if path is not None and self._stop_required()
                else "NO_EXECUTION")
            return
        self.execution_next_waypoint, self.execution_progress_reason = advance_direct_waypoints(
            path, self.execution_next_waypoint, previous, current, self.planner.joint_goal_tolerance)

    def _candidate_next_waypoint(self):
        if (self.segment_progress_path is self.last_execution_path
                and self.segment_progress is not None):
            return max(self.execution_next_waypoint, self.segment_progress.next_waypoint)
        return self.execution_next_waypoint

    def _remaining_execution_path(self, next_waypoint=None):
        path = self.last_execution_path
        if path is None:
            return None
        index = self.execution_next_waypoint if next_waypoint is None else next_waypoint
        return np.vstack((self.current_q, path[index:]))

    def _capture_path_failure(self, stage, path, source, detail, checked_next_waypoint=None):
        """Snapshot existing check evidence before invalidation; never recheck."""
        self.path_failure_sequence += 1
        checker = self.planner.collision_filter
        detail = deepcopy(detail) if isinstance(detail, dict) else {
            "check": "UNAVAILABLE", "reason": "CHECK_RETURNED_FALSE_WITHOUT_TRACE"}
        progress = execution_progress_report(
            self.last_execution_path, self.current_q,
            self.execution_next_waypoint, self.planner.joint_goal_tolerance)
        progress["last_update_reason"] = self.execution_progress_reason
        progress["commanded_path_id"] = self.execution_path_id
        progress["candidate_next_waypoint"] = self._candidate_next_waypoint()
        progress["segment_evidence_reason"] = (
            None if self.segment_progress is None else self.segment_progress.reason)
        progress["segment_corridor_tolerance_rad"] = (
            self.planner.execution_progress_config["corridor_tolerance"])
        checked_cursor = (self.execution_next_waypoint if checked_next_waypoint is None
                          else checked_next_waypoint)
        mapped = {}
        if source == "remaining_execution":
            def command_index(index):
                return None if index == 0 else checked_cursor + index - 1
            point = detail.get("point_index")
            edge = detail.get("edge_index")
            if point is not None:
                mapped["failed_commanded_waypoint"] = command_index(point)
            if edge is not None:
                mapped["failed_commanded_edge"] = [command_index(edge), command_index(edge + 1)]
                mapped["measured_to_ordered_connector"] = edge == 0
        self.last_path_failure = {
            "id": self.path_failure_sequence,
            "cycle": self.profiler.cycle if self.profiler.enabled else None,
            "stage": stage, "path_source": source,
            "checked_next_waypoint": checked_cursor,
            "motion": self.motion_status, "pending": self.pending_action,
            "revision": checker.environment_revision,
            "human_status": self.human_status, "human_reason": self.human_reason,
            "remaining_human_ms": self.profiler.budget_ms(),
            "input_path_points": len(path),
            "checked_path_points": detail.get("path_points", len(path)),
            "checked_path_start_q": path[0].tolist(),
            "checked_path_goal_q": path[-1].tolist(),
            "current_state_report": deepcopy(self.human_report),
            "failure": detail, "progress": progress, **mapped,
        }
        if (self.planner_mode == 'combined' and self.rrt_fallback_enabled and self.execute_path
                and self.path_source in ('GNG_ASTAR', 'GNG_DIJKSTRA')
                and detail.get('check') in ('WAYPOINT', 'EDGE_SAMPLE')
                and source != 'completed_measured_state'):
            self.rrt_path_rejected = True

    @profiled("human_guard")
    def _human_guard(self):
        """Validate human proximity and the currently commanded path."""

        if (
            self.simulation_only_ignore_unknown
            and self.human_status == "EMPTY"
            and self.human_empty_until is not None
            and time.monotonic() <= self.human_empty_until
            and (self.human_margin_waiting_for_data or self.human_margin_recovery_active)
        ):
            # A validated, fresh EMPTY can end the simulation recovery latch.
            # Stop any active retreat, then replan the original target through
            # the ordinary collision checks and STOP/RELEASE handshake.
            active = self._stop_required() or self.pending_action == "RELEASE"
            self.human_margin_waiting_for_data = False
            self.invalidate_path()
            if active:
                return "HUMAN_RETREAT_CLEAR"

        if self.human_margin_recovery_active:
            return self._human_margin_guard()

        checker = self.planner.collision_filter
        ready = checker.human_data_ready()

        if not ready:
            self._set_human_report({
                "status": "UNKNOWN", "clearance": None,
                "reason": self.human_reason,
            })
            if self.human_margin_waiting_for_data:
                return "HUMAN_RETREAT_DATA_UNKNOWN"
            fresh_empty = self._fresh_empty_human_scene()
            if fresh_empty and self.simulation_only_ignore_unknown:
                self.human_observed_since_empty = False
            optional = self.simulation_camera_optional()
            if not fresh_empty and not optional:
                return self._wait_for_human_validation(
                    "DATA_EXPIRED" if self.human_status == "OBSERVED" else self.human_reason)
            if fresh_empty or optional:
                checker.enable_human_obstacles(False)
                self._retry_human_plan()
                if self.human_validation_pending and not fresh_empty:
                    return self._wait_for_human_validation(self.human_reason)
                if not self.human_validation_pending and not self.obstacle_validation_pending:
                    self.human_revision = checker.environment_revision
                    return None
        elif self.simulation_only_ignore_unknown:
            checker.enable_human_obstacles(True)
        self.human_margin_waiting_for_data = False

        if not self.feedback_ready():
            self._set_human_report({
                "status": "UNKNOWN", "clearance": None,
                "reason": "WAITING_FOR_FEEDBACK",
            })
            if (
                not self.human_paused_execution and not self.human_validation_pending
                and (self.current_path is not None or self.path_sent)
            ):
                self.invalidate_path()
            return "WAITING_FOR_FEEDBACK"

        try:
            report = self.profiler.call(
                "current_clearance", checker.human_collision_report, self.current_q)
        except Exception as error:
            self._record_error("human_collision_report", error)
            report = {"status": "UNKNOWN", "reason": "COLLISION_CHECK_ERROR"}

        self._set_human_report(report)

        if checker.human_obstacles_enabled and not checker.human_data_ready():
            return self._wait_for_human_validation("DATA_EXPIRED")

        if report["status"] == "UNKNOWN":
            # Fresh EMPTY still requires validation against the static scene.
            if not checker.human_obstacles_enabled:
                report = {"status": "FAR"}
            elif report.get("reason") != "INVALID_JOINTS":
                return self._wait_for_human_validation(
                    report.get("reason", "COLLISION_CHECK_ERROR"), "HUMAN_VALIDATION_ERROR")

        if report["status"] == "UNKNOWN":
            if self.current_path is not None or self.path_sent:
                self.invalidate_path()
            self._remember_human_block()
            if report.get("reason") == "INVALID_JOINTS":
                return "START_INVALID"
            return "HUMAN_VISION_UNKNOWN"

        if report["status"] == "NEAR":
            # NEAR is itself an invalid start under the existing human margin.
            # Only the dedicated margin certificate can authorize a retreat.
            self.human_path_validation_reason = "CURRENT_CLEARANCE"
            self._cancel_rrt_refresh('HUMAN_TOO_CLOSE')
            self.invalidate_path()
            self._remember_human_block()
            return "HUMAN_TOO_CLOSE"

        self._retry_human_plan()
        return self._validate_retained_route()

    def _validate_retained_route(self):
        """Check the measured state and remaining route against the current scene."""
        if not self.feedback_ready():
            return "WAITING_FOR_FEEDBACK"
        if not self.obstacle_data_ready():
            return "WAITING_FOR_OBSTACLES"
        checker = self.planner.collision_filter
        revision = checker.environment_revision
        active = self._stop_required()
        candidate_cursor = (self._candidate_next_waypoint()
                            if active or self.human_paused_execution
                            else self.execution_next_waypoint)
        progress_pending = candidate_cursor > self.execution_next_waypoint
        if (revision == self.human_revision and not self.human_validation_pending
                and not self.obstacle_validation_pending and not progress_pending):
            return None

        path_source = (
            "remaining_execution" if active or self.human_paused_execution else "planned_path")
        path = (
            self._remaining_execution_path(candidate_cursor)
            if active or self.human_paused_execution else self.current_path
        )
        if self.path_sent and self.motion_status == "COMPLETED":
            path = self.current_q[None, :]
            path_source = "completed_measured_state"

        if path is None:
            # Replan a previously blocked target when human geometry changes.
            if active:
                self.invalidate_path()
                self._remember_human_block()
                return "HUMAN_PATH_BLOCKED"

            self.human_revision = revision
            self.human_validation_pending = False
            self.human_path_validation_reason = "NO_PATH"
            self.obstacle_validation_pending = False
            return None

        try:
            checker.last_path_validation_failure = None
            state_valid = checker.is_state_valid(self.current_q)
            valid = (
                state_valid
                and self.profiler.call("remaining_path_validation", checker.is_path_valid, path)
                and checker.environment_revision == revision
                and self.planner.human_data_ready()
            )
        except Exception as error:
            self._record_error("human path validation", error)
            return self._wait_for_human_validation("COLLISION_CHECK_ERROR",
                                                   "HUMAN_VALIDATION_ERROR")

        if checker.human_obstacles_enabled and not checker.human_data_ready():
            return self._wait_for_human_validation("DATA_EXPIRED")
        if checker.environment_revision != revision:
            return self._wait_for_human_validation("ENVIRONMENT_CHANGED",
                                                   "HUMAN_VALIDATION_PENDING")

        if not valid:
            obstacle_changed = self.obstacle_validation_pending
            self._capture_path_failure(
                "obstacle_update" if obstacle_changed else "human_guard", path, path_source,
                checker.last_path_validation_failure if state_valid else {
                    "check": "CURRENT_STATE", "point_index": 0,
                    "failure": checker.last_state_validation_failure},
                checked_next_waypoint=candidate_cursor)
            self.human_path_validation_reason = "PATH_COLLISION"
            self.human_validation_pending = False
            self.invalidate_path()
            self._remember_human_block()
            return "OBSTACLE_PATH_BLOCKED" if obstacle_changed else "HUMAN_PATH_BLOCKED"

        if progress_pending:
            if not self.feedback_ready() or not self.obstacle_data_ready():
                return ("WAITING_FOR_FEEDBACK" if not self.feedback_ready()
                        else "WAITING_FOR_OBSTACLES")
            self.execution_next_waypoint = candidate_cursor
            self.execution_progress_reason = "SEGMENT_PROGRESS_VALIDATED"
        if self.human_paused_execution:
            self.current_path = path.copy()
            self.planning_required = False
            self.path_sent = False
            self.human_paused_execution = False
        self.human_revision = revision
        self.human_validation_pending = False
        self.obstacle_validation_pending = False
        self.human_path_validation_reason = "CLEAR"
        return None

    @profiled("retreat_preparation")
    def _prepare_human_margin_retreat(self, now):
        """Plan only after an owned STOP and a fresh measured configuration."""
        if (
            not self.human_margin_recovery_enabled or not self.execute_path
            or self.fault or self.motion_status != "STOPPED" or not self.stop_owned
            or self.pending_action is not None
            or not self.feedback_ready() or not self.obstacle_data_ready()
        ):
            return False
        if (
            self.current_velocity is not None
            and np.max(np.abs(self.current_velocity))
            > self.recovery_stability_tolerance / self.recovery_settle_time
        ):
            # STOPPED acknowledges cancellation; the arm may still be braking.
            self.human_margin_block_reason = "ROBOT_STILL_MOVING"
            return False
        checker = self.planner.collision_filter
        revision = checker.environment_revision
        unchanged = (
            revision == self.human_margin_attempt_revision
            and self.human_margin_attempt_q is not None
            and checker.human_data_ready() == self.human_margin_attempt_ready
            and np.max(np.abs(self.current_q - self.human_margin_attempt_q))
            <= self.recovery_stability_tolerance
        )
        if unchanged or (
            self.human_margin_attempt_time is not None
            and now - self.human_margin_attempt_time < self.recovery_settle_time
        ):
            return False
        self.human_margin_attempt_revision = revision
        self.human_margin_attempt_q = self.current_q.copy()
        self.human_margin_attempt_time = now
        try:
            path = self.profiler.call(
                "retreat_search", self.planner.find_human_margin_retreat, self.current_q.copy())
            if path is None:
                self.human_margin_block_reason = self.planner.last_human_retreat_failure
                return False
            path = np.asarray(path, dtype=float)
            initial = checker.human_margin_state(self.current_q)
            endpoint = checker.human_margin_state(path[-1]) if path.shape == (2, 5) else None
            if (
                path.shape != (2, 5) or not np.isfinite(path).all()
                or not np.array_equal(path[0], self.current_q)
                or np.max(np.abs(path[-1] - path[0])) > min(
                    self.planner.max_joint_delta, self.planner.max_segment_delta
                )
                or not self.profiler.call(
                    "retreat_candidate_validation",
                    checker.is_human_margin_transition_valid, path[0], path[1])
                or initial is None or endpoint is None
                or (
                    endpoint["status"] == "NEAR"
                    and endpoint["clearance"] - initial["clearance"] < checker.safety_margin
                )
                or checker.environment_revision != revision
                or not checker.human_data_ready()
                or not self.feedback_ready() or not self.obstacle_data_ready()
            ):
                self.human_margin_block_reason = "RETREAT_REVALIDATION_FAILED"
                return False
        except Exception as error:
            self._record_error("human margin retreat search", error)
            self.human_margin_block_reason = "RETREAT_CHECK_ERROR"
            return False
        finally:
            self.human_margin_attempt_ready = checker.human_data_ready()
        self.current_path = path.copy()
        self.goal_q = path[-1].copy()
        self.path_sent = False
        self.planning_required = False
        self.human_margin_recovery_active = True
        self.human_margin_previous_q = self.current_q.copy()
        self.human_replan_blocked = False
        return True

    @profiled("retreat_guard")
    def _human_margin_guard(self):
        """Revalidate a straight retreat against each new observed snapshot."""
        checker = self.planner.collision_filter
        if not checker.human_data_ready():
            self.human_margin_waiting_for_data = True
            self._set_human_report({
                "status": "UNKNOWN", "clearance": None,
                "reason": self.human_reason,
            })
            self.invalidate_path()
            return "HUMAN_RETREAT_DATA_UNKNOWN"
        if not self.feedback_ready() or not self.obstacle_data_ready():
            self.invalidate_path()
            return "WAITING_FOR_FEEDBACK" if not self.feedback_ready() else "WAITING_FOR_OBSTACLES"
        if (
            not self._stop_required() and self.current_velocity is not None
            and np.max(np.abs(self.current_velocity))
            > self.recovery_stability_tolerance / self.recovery_settle_time
        ):
            self.human_margin_waiting_for_data = True
            self.human_margin_block_reason = "ROBOT_STILL_MOVING"
            self.invalidate_path()
            return "WAITING_FOR_ROBOT_SETTLE"
        try:
            self._set_human_report(checker.human_collision_report(self.current_q))
            state = checker.human_margin_state(self.current_q)
            if state is None:
                raise ValueError("Cannot establish a fresh, non-contact retreat state")
            if state["status"] == "FAR":
                active = self._stop_required() or self.pending_action == "RELEASE"
                self.invalidate_path()
                return "HUMAN_RETREAT_CLEAR" if active else None
            if self._stop_required():
                # Re-evaluate both measurements against the SAME new geometry;
                # obstacle motion alone must not be confused with robot motion.
                previous = checker.human_margin_state(self.human_margin_previous_q)
                if previous is None or state["pairs"].keys() != previous["pairs"].keys():
                    raise ValueError("Cannot certify the measured retreat progress")
                if any(
                    value < min(previous["pairs"][pair], checker.human_safety_margin) - 1e-9
                    for pair, value in state["pairs"].items()
                ):
                    raise ValueError("Measured robot motion reduced human clearance")
            if (
                self.current_path is None
                or checker.human_margin_state(self.current_path[-1]) is None
                or not self.profiler.call(
                    "retreat_guard_validation", checker.is_human_margin_transition_valid,
                    self.current_q, self.current_path[-1]
                )
            ):
                raise ValueError("Retreat is no longer safe in the latest geometry")
        except Exception as error:
            self._record_error("human margin retreat validation", error)
            self.human_margin_waiting_for_data = True
            self.invalidate_path()
            return "HUMAN_RETREAT_UNSAFE"
        self.human_margin_previous_q = self.current_q.copy()
        return None

    def update_joint_state(self, joints, velocities=None):
        joints = np.asarray(joints, dtype=float)

        if (
            joints.shape != (5,)
            or not np.isfinite(joints).all()
        ):
            return False

        now = time.monotonic()
        if velocities is not None:
            velocities = np.asarray(velocities, dtype=float)
            if velocities.shape != (5,) or not np.isfinite(velocities).all():
                return False
        elif self.current_q is not None and self.feedback_time is not None:
            elapsed = now - self.feedback_time
            if elapsed > 0:
                velocities = (joints - self.current_q) / elapsed

        previous = self.current_q if self.feedback_ready() else None
        self._advance_execution_progress(previous, joints)
        self.current_q = joints.copy()
        self.current_velocity = None if velocities is None else velocities.copy()
        self.feedback_time = now

        return True

    def update_target(self, target_base, target_world):
        target_base = np.asarray(target_base, dtype=float)
        target_world = np.asarray(target_world, dtype=float)

        if target_base.shape != (3,) or target_world.shape != (3,):
            raise ValueError("Invalid target position")

        change = self.set_planning_target(
            target_base, target_world, self.failure_reason,
            lambda world: self.planner.update_obstacle("target", np.asarray(world, dtype=float)))
        if change == TargetChange.UNCHANGED:
            return False

        self.rrt_path_rejected = False
        self.graph_search_deadline = None
        self.graph_using_dijkstra = self.graph_algorithm == 'dijkstra'
        self._cancel_rrt_refresh('TARGET_CHANGED')
        self.last_graph_failure = None

        if not self.safe_recovery_active:
            self.recovery_blocked = False
            self.safe_recovery_attempted = False

        if change == TargetChange.RESUME_AFTER_FAULT:
            self.recovery_start_q = None
            self.recovery_start_time = None
            self.failed_execution_path = None
            self.last_execution_path = None

        if self.safe_recovery_active:
            self.safe_recovery_active = False

        self.safe_position_active = False
        self.human_retry_count = 0
        self.safe_position_attempted_revision = None
        self.invalidate_path()
        return True

    def update_obstacles(self, obstacles):
        updates = {}

        for name, position, quaternion, removed in obstacles:
            if name in updates:
                raise ValueError(f"Duplicate obstacle: {name}")

            position = np.asarray(position, dtype=float)
            quaternion = np.asarray(quaternion, dtype=float)

            if (
                position.shape != (3,)
                or quaternion.shape != (4,)
                or not np.isfinite(position).all()
                or not np.isfinite(quaternion).all()
            ):
                raise ValueError(f"Invalid obstacle pose: {name}")

            norm = float(np.linalg.norm(quaternion))

            if not np.isfinite(norm) or norm < 1e-8:
                raise ValueError(f"Invalid obstacle rotation: {name}")

            updates[name] = (
                position.copy(),
                quaternion / norm,
                bool(removed),
            )

        if (
            self.last_obstacles
            and set(updates) != set(self.last_obstacles)
        ):
            raise ValueError("Obstacle set changed unexpectedly")

        changed_names = []

        for name, (position, quaternion, removed) in updates.items():
            previous = self.last_obstacles.get(name)

            if previous is None:
                changed_names.append(name)
                continue

            old_position, old_quaternion, old_removed = previous

            changed = (
                old_removed != removed
                or not np.allclose(
                    position,
                    old_position,
                    atol=1e-6,
                    rtol=0.0,
                )
                or abs(
                    float(np.dot(quaternion, old_quaternion))
                ) <= 1.0 - 1e-8
            )

            if changed:
                changed_names.append(name)

        for name in changed_names:
            position, quaternion, removed = updates[name]

            if removed:
                self.planner.remove_obstacle(name)
            else:
                self.planner.update_obstacle(
                    name,
                    position,
                    quaternion,
                )

        self.last_obstacles = updates
        self.obstacles_ready = True
        self.obstacle_time = time.monotonic()

        if changed_names:
            self._cancel_rrt_refresh('OBSTACLES_CHANGED')
            self.safe_recovery_attempted = False
            self.recovery_blocked = False

            if not self.fault and not self.recovery_pending:
                self.recovery_attempted = False

            if (self.current_path is not None and not self.planning_required
                    and self.path_source in ('GNG_ASTAR', 'GNG_DIJKSTRA', 'RRT_CONNECT')
                    and not self.safe_recovery_active and not self.safe_position_active
                    and not self.human_margin_recovery_active):
                self.obstacle_validation_pending = True
            else:
                self.invalidate_path()

        return bool(changed_names)

    def update_failure_reason(self, reason):
        self.failure_reason = str(reason)

        if (
            self.motion_status == "CONTROL_ERROR"
            and self.failure_reason != "NONE"
        ):
            self._classify_motion_error()

    def _classify_motion_error(self):
        recoverable = can_recover_motion_error(
            self.motion_status or "", self.failure_reason, self.recovery_attempted, self.execute_path)

        self.awaiting_failure_reason_since = None

        if recoverable:
            self.recovery_pending = True
            self.recovery_attempted = True
            self.recovery_start_q = None
            self.recovery_start_time = None
        else:
            self.fault = True
            self.recovery_pending = False

    def update_motion_status(self, status):
        self.profiler.command_response(self.pending_action, status)
        response = self.receive_motion_status(status, self.failure_reason)

        if response in (MotionResponse.ERROR, MotionResponse.AWAIT_FAILURE_REASON):
            self.failed_execution_path = (
                None
                if self.last_execution_path is None
                else self.last_execution_path.copy()
            )

            self.invalidate_path()
            self.safe_recovery_active = False

            if response == MotionResponse.AWAIT_FAILURE_REASON:
                self.awaiting_failure_reason_since = time.monotonic()
            else:
                self._classify_motion_error()

            return

        if response in (MotionResponse.STOP_ACKNOWLEDGED, MotionResponse.EXTERNAL_STOP):
            # Feedback received before STOPPED can describe the moving arm.
            self.feedback_time = None

            if response == MotionResponse.EXTERNAL_STOP:
                self.safe_recovery_active = False
                self._cancel_graph_search('EXTERNAL_STOP')
                self.invalidate_path()

            return

        if response == MotionResponse.RELEASED:
            self.recovery_pending = False
            if self.resume_after_fault and self.rrt_fallback_enabled:
                self.feedback_time = None
            self.resume_after_fault = False
            return

        if response == MotionResponse.EXECUTION_COMPLETED:
            self.last_execution_path = None
            self.failed_execution_path = None
            self.recovery_attempted = False

            if self.safe_position_active:
                self.safe_position_active = False
                self.human_retry_count = 0
                self.invalidate_path()

            if self.human_margin_recovery_active:
                self.invalidate_path()
                self.human_retry_count = 0

            if self.safe_recovery_active:
                self.safe_recovery_active = False
                self.invalidate_path()
                self.recovery_blocked = False

    def _recovery_step(self, now):
        if (
            not self.feedback_ready()
            or not self.obstacle_data_ready()
        ):
            return self._decision(
                status="RECOVERY_WAITING_FOR_FEEDBACK"
            )

        if self.target_base is None:
            self.fault = True
            return self._decision(status="RECOVERY_NO_TARGET")

        if self.recovery_start_q is None:
            self.recovery_start_q = self.current_q.copy()
            self.recovery_start_time = now

            return self._decision(status="RECOVERY_SETTLING")

        movement = float(
            np.max(
                np.abs(
                    self.current_q - self.recovery_start_q
                )
            )
        )

        if movement > self.recovery_stability_tolerance:
            self.recovery_start_q = self.current_q.copy()
            self.recovery_start_time = now

            return self._decision(status="RECOVERY_SETTLING")

        if now - self.recovery_start_time < self.recovery_settle_time:
            return self._decision(status="RECOVERY_SETTLING")

        if not self.planner.collision_filter.is_state_valid(
            self.current_q
        ):
            self.fault = True
            return self._decision(status="RECOVERY_UNSAFE")

        self.planning_required = False

        try:
            goal = self.planner.select_goal(
                self.target_base,
                self.goal_tolerance,
                self.target_clearance,
            )

            planned = goal is not None and self.planner.plan(self.current_q.copy(), goal)
            if (
                not planned and goal is not None
                and self.planner.last_plan_failure == "NO_GRAPH_PATH"
            ):
                goal = self.planner.find_alternative_goal_path(
                    self.current_q.copy(), self.target_base, goal,
                    self.goal_tolerance, self.target_clearance,
                )
                planned = goal is not None
            if not planned:
                self.fault = True
                return self._decision(status="RECOVERY_NO_PATH")

            path = self.planner.prepare_execution_path(
                self.planner.current_path
            )

            if not self.feedback_ready() or not self.obstacle_data_ready():
                return self._decision(status="RECOVERY_WAITING_FOR_FEEDBACK")

            old = self.failed_execution_path

            if (
                old is not None
                and len(old) == len(path)
                and np.allclose(
                    path[1:],
                    old[1:],
                    atol=0.02,
                    rtol=0.0,
                )
            ):
                self.fault = True
                return self._decision(status="RECOVERY_SAME_PATH")

            self.goal_q = np.asarray(goal, dtype=float).copy()
            self.current_path = self.planner.current_path.copy()
            self.path_sent = False
            self.stop_owned = True

            return self._send(
                "RELEASE",
                "WAITING_FOR_RELEASE",
            )

        except Exception as error:
            self._record_error("recovery planning", error)
            self.fault = True
            return self._decision(
                status="RECOVERY_PLANNING_ERROR"
            )

    def _prepare_safe_recovery(self):
        # Contact retreat has not been validated for human obstacles.
        if self.human_avoidance_enabled:
            return False

        if self.safe_recovery_attempted or not self.execute_path:
            return False

        self.safe_recovery_attempted = True

        find_path = getattr(
            self.planner,
            "find_safe_recovery_path",
            None,
        )

        if find_path is None:
            return False

        path = find_path(self.current_q.copy())

        if path is None:
            return False

        path = np.asarray(path, dtype=float)

        if (
            path.ndim != 2
            or path.shape[1] != 5
            or len(path) < 2
            or not np.isfinite(path).all()
            or np.max(np.abs(path[0] - self.current_q)) > 0.01
        ):
            return False

        checker = self.planner.collision_filter
        revision = checker.environment_revision
        state = checker.recovery_contact_state(path[0])

        if state is None:
            return False

        for start, goal in zip(path[:-1], path[1:]):
            if not checker.is_recovery_transition_valid(
                start,
                goal,
                state,
            ):
                return False

            state = checker.recovery_contact_state(goal)

            if state is None:
                return False

        if (
            checker.environment_revision != revision
            or not checker.is_state_valid(path[-1])
        ):
            return False

        self.current_path = path.copy()
        self.goal_q = None
        self.path_sent = False

        self.safe_recovery_active = True
        self.safe_recovery_revision = revision
        self.safe_recovery_initial_state = (
            checker.recovery_contact_state(path[0])
        )

        self.recovery_blocked = False
        return True

    def _prepare_safe_position(self):
        """Find a collision-free staging move from a valid joint state."""
        if (
            not self.execute_path or not self.feedback_ready() or not self.obstacle_data_ready()
            or not self.planner.human_data_ready()
        ):
            return False

        checker = self.planner.collision_filter
        revision = checker.environment_revision
        if self.safe_position_attempted_revision == revision:
            return False

        try:
            if not checker.is_state_valid(self.current_q):
                # A contact retreat must be validated separately.
                return False

            candidates = np.asarray(self.planner.joint_q, dtype=float)
            if candidates.ndim != 2 or candidates.shape[1] != 5:
                return False

            distances = np.max(np.abs(candidates - self.current_q), axis=1)
            max_delta = float(self.planner.max_joint_delta)
            indices = np.where((distances > 0.05) & (distances <= max_delta))[0]
            indices = indices[np.argsort(distances[indices])]

            for index in indices[:40]:
                if (
                    not self.feedback_ready() or not self.obstacle_data_ready()
                    or not self.planner.human_data_ready()
                ):
                    return False
                goal = candidates[index]
                if not checker.is_state_valid(goal):
                    continue
                if not checker.is_edge_valid(self.current_q, goal):
                    continue
                path = np.vstack((self.current_q.copy(), goal.copy()))
                prepared = self.planner.prepare_execution_path(path)
                if not checker.is_path_valid(prepared):
                    continue
                if (
                    checker.environment_revision != revision
                    or not self.feedback_ready() or not self.obstacle_data_ready()
                    or not self.planner.human_data_ready()
                ):
                    return False
                self.current_path = path
                self.goal_q = goal.copy()
                self.path_sent = False
                self.planning_required = False
                self.safe_position_active = True
                self.safe_position_attempted_revision = revision
                self.human_replan_blocked = False
                self.recovery_blocked = False
                return True
            if (
                checker.environment_revision == revision
                and self.feedback_ready() and self.obstacle_data_ready()
                and self.planner.human_data_ready()
            ):
                self.safe_position_attempted_revision = revision
        except Exception as error:
            self._record_error("safe-position search", error)
            return False
        return False

    def invalidate_path(self):
        self.obstacle_validation_pending = False
        self.rrt_primary_attempt = None
        self._cancel_graph_search('CONTEXT_INVALIDATED')
        self._cancel_rrt_refresh('CONTEXT_INVALIDATED')
        self.rrt_fallback_pending = False
        self.rrt_fallback_attempt = self.rrt_fallback_result = None
        self.path_source = None
        self.segment_progress = None
        self.segment_progress_path = None
        self.goal_q = None
        self.current_path = None
        self.planning_required = True
        self.path_sent = False
        self.human_margin_recovery_active = False
        self.human_margin_previous_q = None
        self.safe_position_active = False
        self.human_paused_execution = False

    def feedback_ready(self):
        return self.runtime_feedback_ready(self.current_q is not None, time.monotonic())

    def obstacle_data_ready(self):
        return self.runtime_obstacles_ready(time.monotonic())

    def _decision(self, action="NONE", status=None, path=None):
        if status is not None:
            self.status = status

        return PlanningDecision(
            action=action,
            status=self.status,
            path=path,
        )

    def _send(self, action, status, path=None):
        now = time.monotonic()
        self.record_motion_command(action, now)
        self.profiler.command_sent(action, now)

        if action == "EXECUTE":
            if self.human_margin_recovery_active:
                self.path_source = 'HUMAN_RETREAT'
            elif self.safe_recovery_active:
                self.path_source = 'SAFE_RECOVERY'
            elif self.safe_position_active:
                self.path_source = 'SAFE_POSITION'
            self.segment_progress = None
            self.segment_progress_path = None
            self.execution_path_id += 1
            self.execution_progress_reason = "COMMAND_SENT"
            self.failure_reason = "NONE"
            self.execution_next_waypoint = 1

        return self._decision(
            action=action,
            status=status,
            path=path,
        )

    def _stop_required(self):
        return self.motion_stop_required()

    def rrt_human_ready(self):
        checker = self.planner.collision_filter
        return self.runtime_rrt_human_ready(
            time.monotonic(), checker.human_obstacles_enabled, checker.human_data_ready)

    def _search_motion_context(self):
        return SearchMotionContext(
            self.motion_status or "", self.motion_active,
            self.pending_action is not None, self.stop_owned)

    def _graph_context_reason(self):
        job = self.graph_search
        if job is None:
            return None
        recovery_or_fault = (
            self.fault or self.recovery_pending or self.safe_recovery_active
            or self.safe_position_active or self.human_margin_recovery_active
        )
        return graph_search_context_issue(
            recovery_or_fault, self.target_generation == job.generation,
            self.current_q, job.start, self._search_motion_context(),
            self.feedback_ready, self.obstacle_data_ready, self.planner.human_data_ready)

    def _cancel_graph_search(self, reason):
        if self.graph_search is not None:
            self.last_graph_search = self.graph_search.statistics(reason)
            self.graph_search.close()
            self.graph_search = None
            self.last_graph_failure = None
            self.planning_required = True

    def advance_graph_search(self):
        """One timer slice only searches; normal step() owns every command."""
        reason = self._graph_context_reason()
        if reason is not None:
            self._cancel_graph_search(reason)
        elif (self.graph_search is not None and
              (self.graph_search_deadline is None or time.monotonic() < self.graph_search_deadline)):
            self.graph_search.advance()

    def _rrt_attempt_context(self):
        return self.rrt_primary_attempt or self.last_graph_failure

    def _switch_to_dijkstra(self, reason):
        self._cancel_graph_search(reason)
        if self.last_graph_search is not None:
            self.last_graph_search['reason'] = reason
        self.graph_search_deadline = None
        self.graph_using_dijkstra = True
        self.planning_required = True
        return self._decision(status='DIJKSTRA_FALLBACK')

    def _handle_graph_timeout(self, dijkstra_available, rrt_available):
        rule = graph_timeout_fallback(
            self.astar_config, self.graph_algorithm, self.graph_using_dijkstra,
            dijkstra_available, rrt_available)
        if rule is None:
            return None

        now = time.monotonic()
        if self.graph_search_deadline is None:
            self.graph_search_deadline = now + rule.budget_s
        if now < self.graph_search_deadline:
            return None

        job = self.graph_search
        if job is not None and job.done:
            if rule.accept_late_result or job.completed_at is None:
                return None
            if job.completed_at < self.graph_search_deadline:
                return None

        if rule.planner == 'dijkstra':
            return self._switch_to_dijkstra(rule.reason)
        return self._handoff_graph_to_rrt(rule.reason)

    def _handoff_graph_to_rrt(self, reason):
        self._cancel_graph_search(reason)
        self.planning_required = False
        if self.last_graph_search is not None:
            self.last_graph_search['reason'] = reason
        if not self.rrt_human_ready():
            self._remember_human_block()
            return self._decision(status='RRT_HUMAN_VISION_UNKNOWN')
        goal = self.profiler.call(
            'goal_selection', self.planner.select_goal, self.target_base,
            self.goal_tolerance, self.target_clearance)
        if goal is None:
            self._remember_human_block()
            return self._decision(status=('GOAL_UNREACHABLE' if self.rrt_human_ready()
                                          else 'RRT_HUMAN_VISION_UNKNOWN'))
        if reason == 'GRAPH_PATH_REJECTED':
            self.rrt_path_rejected = False
        return self._start_primary_rrt(goal, trigger=reason)

    def _start_primary_rrt(self, goal, trigger='PRIMARY_RRT'):
        """Start RRT from freshly checked endpoints without a completed graph failure."""
        checker = self.planner.collision_filter
        revision = checker.environment_revision
        if not self.rrt_human_ready():
            self.rrt_block_reason = 'HUMAN_VISION_UNKNOWN'
            self._remember_human_block()
            return self._decision(status='RRT_HUMAN_VISION_UNKNOWN')
        if not checker.is_state_valid(self.current_q):
            self.rrt_block_reason = 'START_INVALID'
            self._remember_human_block()
            return self._decision(status='START_INVALID')
        if not checker.is_state_valid(goal):
            self.rrt_block_reason = 'GOAL_INVALID'
            self._remember_human_block()
            return self._decision(status='GOAL_UNREACHABLE')
        if checker.environment_revision != revision:
            self.planning_required = True
            return self._decision(status='RRT_REPLANNING')
        self.rrt_primary_attempt = dict(
            sequence=self.graph_attempt_sequence, target_generation=self.target_generation,
            start=self.current_q.copy(), goal=np.asarray(goal).copy(), trigger=trigger)
        if self._request_rrt_fallback():
            return self._rrt_pending_decision()
        if self._defer_rrt_for_inputs():
            return self._rrt_refresh_wait()
        self.rrt_primary_attempt = None
        self._remember_human_block()
        return self._decision(status='RRT_NOT_READY')

    def _rrt_admission_reason(self):
        recovery_active = (
            self.recovery_pending or self.resume_after_fault or self.safe_recovery_active
            or self.safe_position_active or self.human_margin_recovery_active
        )
        return rrt_admission_issue(
            self.planner_mode, self.rrt_fallback_enabled, self.execute_path,
            self._rrt_attempt_context() is not None, self.fault, recovery_active,
            self._search_motion_context(), self.rrt_human_ready,
            self.feedback_ready, self.obstacle_data_ready)

    def _request_rrt_fallback(self, deadline=None):
        self.rrt_block_reason = self._rrt_admission_reason()
        if self.rrt_block_reason is not None:
            return False
        now = time.monotonic()
        deadline = min(now + self.rrt_wait_timeout, deadline) if deadline is not None \
            else now + self.rrt_wait_timeout
        if now >= deadline:
            self.rrt_block_reason = 'HANDOFF_EXPIRED'
            return False
        self.rrt_fallback_attempt = dict(
            self._rrt_attempt_context(), deadline=deadline)
        if now < self.rrt_retry_not_before:
            # The search budget starts on admission, not while waiting for
            # the previous search's retry interval. Waiting itself is bounded.
            self.rrt_fallback_attempt.update(
                waiting_retry=True, deadline=self.rrt_retry_not_before + self.rrt_wait_timeout)
        self.rrt_trigger = self.rrt_fallback_attempt.get(
            'trigger', 'PRIMARY_RRT' if self.planner_mode == 'rrt' else 'NO_GRAPH_PATH')
        self.rrt_fallback_attempt['trigger'] = self.rrt_trigger
        self.rrt_refresh_attempt = None
        self.rrt_fallback_pending = True
        self.rrt_fallback_result = None
        self.rrt_last_reason = ('WAITING_RETRY' if self.rrt_fallback_attempt.get('waiting_retry')
                                else 'WAITING')
        self.rrt_handoff_validation = None
        self.current_path = self.goal_q = None
        self.path_source = None
        # New human frames may be used for validation, not automatic duplicate
        # primary attempts while this one request is still pending.
        self.human_replan_blocked = False
        self.planning_required = False
        self.graph_search_deadline = None
        return True

    def _rrt_pending_decision(self):
        waiting = self.rrt_fallback_attempt.get('waiting_retry', False)
        self.rrt_last_reason = 'WAITING_RETRY' if waiting else 'WAITING'
        return self._decision(status='RRT_WAITING_RETRY' if waiting else 'RRT_SEARCHING')

    def _defer_rrt_for_inputs(self):
        if self.rrt_block_reason not in ('FEEDBACK_STALE', 'OBSTACLES_STALE'):
            return False
        self.rrt_refresh_attempt = dict(
            self._rrt_attempt_context(), deadline=time.monotonic() + self.rrt_wait_timeout)
        self.current_path = self.goal_q = None
        self.path_source = None
        self.path_sent = False
        self.planning_required = self.human_replan_blocked = False
        self.rrt_last_reason = 'WAITING_FOR_INPUT_REFRESH'
        return True

    def _cancel_rrt_refresh(self, reason):
        if self.rrt_refresh_attempt is not None:
            self.rrt_refresh_attempt = None
            self.rrt_primary_attempt = None
            self.rrt_block_reason = reason
            self.rrt_last_reason = 'CANCELLED_' + reason
            self.planning_required = True

    def _rrt_refresh_context_reason(self, now):
        attempt = self.rrt_refresh_attempt
        if attempt is None:
            return None
        if now >= attempt['deadline']:
            return 'HANDOFF_EXPIRED'
        if self.target_base is None or attempt['target_generation'] != self.target_generation:
            return 'TARGET_CHANGED'
        if self.current_q is None or rrt_start_moved(self.current_q, attempt['start']):
            return 'START_MOVED'
        # Expired input may wait; recovery, faults and external motion cannot.
        reason = self._rrt_admission_reason()
        return None if reason in (None, 'FEEDBACK_STALE', 'OBSTACLES_STALE') else reason

    def _rrt_refresh_wait(self):
        reason = self._rrt_admission_reason()
        self.rrt_block_reason = reason
        if reason not in ('FEEDBACK_STALE', 'OBSTACLES_STALE'):
            self._cancel_rrt_refresh(reason or 'CONTEXT_CHANGED')
            return self._decision(status='RRT_REPLANNING')
        self.planning_required = False
        self.rrt_last_reason = 'WAITING_FOR_INPUT_REFRESH'
        return self._decision(status=('RRT_WAITING_FOR_FEEDBACK' if reason == 'FEEDBACK_STALE'
                                      else 'RRT_WAITING_FOR_OBSTACLES'))

    def _poll_rrt_refresh(self):
        attempt = self.rrt_refresh_attempt
        reason = self._rrt_refresh_context_reason(time.monotonic())
        if reason is not None:
            self._cancel_rrt_refresh(reason)
            return self._decision(status='RRT_REPLANNING')
        if not self.feedback_ready() or not self.obstacle_data_ready():
            return self._rrt_refresh_wait()
        checker = self.planner.collision_filter
        revision = checker.environment_revision
        try:
            start_valid = checker.is_state_valid(self.current_q)
            goal_valid = start_valid and checker.is_state_valid(attempt['goal'])
        except Exception as error:
            self._record_error('RRT input refresh validation', error)
            start_valid = goal_valid = False
        if not start_valid or not goal_valid:
            reason = 'START_INVALID' if not start_valid else 'GOAL_INVALID'
        elif checker.environment_revision != revision:
            reason = 'ENVIRONMENT_CHANGED'
        else:
            reason = self._rrt_refresh_context_reason(time.monotonic())
        if reason is not None:
            self._cancel_rrt_refresh(reason)
            return self._decision(status='RRT_REPLANNING')
        # This is a new search on current input, not reuse of a path certificate.
        # Its original handoff deadline is retained even after fresh callbacks.
        if self._request_rrt_fallback(deadline=attempt['deadline']):
            return self._rrt_pending_decision()
        if self.rrt_block_reason in ('FEEDBACK_STALE', 'OBSTACLES_STALE'):
            return self._rrt_refresh_wait()
        self._cancel_rrt_refresh(self.rrt_block_reason or 'CONTEXT_CHANGED')
        return self._decision(status='RRT_REPLANNING')

    def offer_rrt_result(self, result):
        """Mailbox only. The regular manager step owns adoption and commands."""
        if not isinstance(result, dict) or not isinstance(result.get('reason'), str):
            return False
        request = self.rrt_fallback_attempt
        if (not self.rrt_fallback_pending or request is None
                or result.get('sequence') != request['sequence']
                or result.get('target_generation') != self.target_generation
                or self.rrt_fallback_result is not None):
            return False
        self.rrt_fallback_result = deepcopy(result)
        if result.get('reason') == 'NONE':
            required = {'expires_at', 'scene_revision', 'prepared_path', 'start'}
            try:
                expiry = float(result['expires_at'])
                if not required.issubset(result) or not np.isfinite(expiry):
                    raise ValueError('Incomplete worker certificate')
                self.rrt_fallback_result['expires_at'] = expiry
            except (KeyError, TypeError, ValueError):
                self.rrt_fallback_result = dict(
                    sequence=request['sequence'], target_generation=self.target_generation,
                    reason='INVALID_WORKER_PATH')
        return True

    def _rrt_target_matches(self, request):
        return self.target_base is not None and request['target_generation'] == self.target_generation

    def _rrt_inputs_ready(self):
        return self.rrt_human_ready() and self.feedback_ready() and self.obstacle_data_ready()

    def _rrt_motion_allows_handoff(self):
        return (not self._stop_required() and self.pending_action is None and not self.fault
                and not self.safe_recovery_active and not self.safe_position_active
                and not self.human_margin_recovery_active and not self.recovery_pending
                and rrt_motion_idle(self.motion_status or "", self.stop_owned))

    def _rrt_retry_allowed(self, request):
        return (time.monotonic() < request['deadline']
                and self._rrt_inputs_ready()
                and self._rrt_target_matches(request)
                and self._rrt_motion_allows_handoff()
                and not self.resume_after_fault
                and np.max(np.abs(self.current_q - request['start'])) <= .01)

    def _poll_rrt_fallback(self):
        request = self.rrt_fallback_attempt
        result = self.rrt_fallback_result
        now = time.monotonic()
        if result is None and now < request['deadline']:
            return self._rrt_pending_decision()
        retry_candidate = None
        reason = 'TIME_BUDGET_EXHAUSTED' if result is None else result['reason']
        if reason == 'NONE':
            checker = self.planner.collision_filter
            context_issue = rrt_candidate_context_issue(
                now, request['deadline'], result['expires_at'], self._rrt_target_matches(request),
                self._rrt_inputs_ready, self._rrt_motion_allows_handoff)
            if context_issue is not None:
                reason = context_issue
            else:
                try:
                    path = np.asarray(result['prepared_path'], dtype=float)
                    start = np.asarray(result['start'], dtype=float)
                    if path.ndim != 2 or path.shape[1] != 5 or start.shape != (5,):
                        detail = 'INVALID_SHAPE'
                    else:
                        detail = rrt_prepared_path_issue(
                            path, start, request['goal'], checker.lower, checker.upper,
                            self.planner.max_segment_delta)
                        if detail is None and (
                            rrt_start_moved(self.current_q, start)
                            or rrt_start_moved(self.current_q, request['start'])
                        ):
                            reason = 'START_MOVED'
                except (TypeError, ValueError, KeyError):
                    detail = 'MALFORMED_RESULT'
                if detail is not None:
                    reason = 'INVALID_WORKER_PATH'
                    self.rrt_handoff_validation = dict(reason=reason, detail=detail)
            if reason == 'NONE':
                retry_candidate = path.copy()
                if result['scene_revision'] != checker.environment_revision:
                    reason, path = self._revalidate_rrt_candidate(request, result, path)
        action = choose_rrt_manager_action(
            reason, self.rrt_session_repair_enabled and retry_candidate is not None,
            lambda: self._rrt_retry_allowed(request))
        if action in (RrtManagerAction.REPAIR, RrtManagerAction.REVALIDATE):
            request['validation_feedback'] = dict(
                reason=reason, candidate=retry_candidate,
                failure=deepcopy(getattr(checker, 'last_path_validation_failure', None)))
            self.rrt_fallback_result = None
            self.rrt_last_reason = ('REPAIRING' if action == RrtManagerAction.REPAIR else 'REVALIDATING')
            return self._decision(status='RRT_' + self.rrt_last_reason)
        self.rrt_fallback_pending = False
        self.rrt_fallback_attempt = self.rrt_fallback_result = None
        self.rrt_primary_attempt = None
        self.rrt_last_reason = reason
        if action == RrtManagerAction.ACCEPT:
            self.current_path = path.copy()
            self.goal_q = request['goal'].copy()
            self.planner.current_path = path.copy()
            self.planner.goal_q = self.goal_q.copy()
            self.planner.last_plan_failure = 'NONE'
            selector = getattr(self.planner, 'goal_selector', None)
            if selector is not None:
                selector.remember(self.goal_q)
            self.path_source = 'RRT_CONNECT'
            self.graph_using_dijkstra = self.graph_algorithm == 'dijkstra'
            self.path_sent = False
            self.human_retry_count = 0
            self.human_replan_blocked = self.recovery_blocked = False
            self.last_graph_failure = None
            return self._decision(status='RRT_PATH_READY')
        if action == RrtManagerAction.REPLAN:
            self.invalidate_path()
            return self._decision(status='RRT_REPLANNING')
        self._remember_human_block()
        if self.planner_mode != 'rrt' and self._prepare_safe_position():
            return self._decision(status='SAFE_POSITION_READY')
        return self._decision(status='RRT_FAILED')

    def _revalidate_rrt_candidate(self, request, result, path):
        """Certify an RRT candidate on the manager's current scene, not its old revision.

        This runs in the serialized Planning callback. A native collision query
        cannot be preempted; the budget is a soft bound checked after preparation.
        No late, stale or changed-scene result may become an executable path.
        """
        checker = self.planner.collision_filter
        revision = checker.environment_revision
        began = time.monotonic()
        deadline = min(request['deadline'], result['expires_at'],
                       began + self.rrt_validation_budget)
        reason = 'NONE'
        original_step = checker.max_joint_step
        checker.last_path_validation_failure = None
        try:
            # Retain the worker's finer RRT edge sampling during certification.
            checker.max_joint_step = min(.01, original_step)
            candidate = path.copy()
            candidate[0] = self.current_q.copy()
            prepared = self.profiler.call(
                'rrt_handoff_validation', self.planner.prepare_execution_path, candidate)
        except Exception as error:
            self._record_error('RRT candidate revalidation', error)
            reason = 'VALIDATION_FAILED'
            prepared = None
        finally:
            checker.max_joint_step = original_step
        context_issue = rrt_revalidation_context_issue(
            time.monotonic(), deadline, self._rrt_inputs_ready,
            lambda: checker.environment_revision == revision,
            lambda: self._rrt_target_matches(request),
            lambda: rrt_start_moved(self.current_q, result['start']),
            lambda: not self.resume_after_fault and self._rrt_motion_allows_handoff())
        if context_issue is not None:
            reason = context_issue
        self.rrt_handoff_validation = dict(
            reason=reason, from_revision=result['scene_revision'], to_revision=revision,
            detail=validation_detail(checker.last_path_validation_failure),
            elapsed_ms=round((time.monotonic() - began) * 1000., 3))
        return reason, prepared

    def _plan_requested_route(self):
        """Find or collect a candidate route once the motion context allows it."""
        if self._stop_required():
            return self._send("STOP", "WAITING_FOR_STOP")

        if self.pending_action == "RELEASE":
            return self._decision(status="WAITING_FOR_RELEASE")

        self.planning_required = False
        if self.graph_search is None:
            self.graph_attempt_sequence += 1
            self.last_graph_failure = None
            self.rrt_primary_attempt = None
            self.rrt_trigger = None

        try:
            self.planner.goal_seed = self.current_q.copy()
            self.planner.goal_empty_until = (self.human_empty_until
                                             if self.human_status == 'EMPTY' else None)
            if self.rrt_path_rejected:
                return self._handoff_graph_to_rrt('GRAPH_PATH_REJECTED')
            if self.graph_workspace is not None:
                if self.motion_status == 'STOPPED' and not self.stop_owned:
                    self.planning_required = True
                    return self._decision(status='STOPPED')
                dijkstra_available = can_switch_to_dijkstra(
                    self.planner_mode, self.graph_algorithm, self.graph_using_dijkstra)
                rrt_available = (self.planner_mode == 'combined' and self.execute_path
                                 and self.rrt_fallback_enabled)
                timeout_decision = self._handle_graph_timeout(dijkstra_available, rrt_available)
                if timeout_decision is not None:
                    return timeout_decision
                if self.graph_search is None:
                    self.current_path = None
                    self.goal_q = None
                    self.path_source = None
                    self.path_sent = False
                    self.graph_search = GraphSearch(
                        self.graph_workspace, self.planner.collision_filter,
                        self.current_q, self.target_base, self.target_generation,
                        self.goal_tolerance, self.target_clearance, self.astar_config,
                        search_graph=self.planner_mode != 'rrt',
                        algorithm='dijkstra' if self.graph_using_dijkstra else 'astar')
                job = self.graph_search
                if not job.done:
                    self.planning_required = True
                    return self._decision(status=('GOAL_SEARCHING' if self.planner_mode == 'rrt'
                                                  else f'{job.algorithm.upper()}_SEARCHING'))
                self.graph_search = None
                self.last_graph_search = job.statistics()
                if job.error is not None:
                    raise job.error
                self.planner.goal_selector.adopt(job.planner.goal_selector)
                if self.planner_mode == 'rrt' and job.goal is not None:
                    return self._start_primary_rrt(job.goal)
                # A stale snapshot cannot establish failure in the live scene.
                # Successful routes retain the snapshot revision and go through
                # the existing live guard and execution validation before Motion.
                retry = (job.retry_reason(self.planner.collision_filter)
                         if not job.planned else None)
                if retry is not None:
                    self.planning_required = True
                    self.last_graph_search['reason'] = retry
                    return self._decision(status=f'{job.algorithm.upper()}_REPLANNING')
                goal, planned = job.goal, job.planned
                if (not planned and job.planner.last_plan_failure == 'NO_GRAPH_PATH'
                        and dijkstra_available and not rrt_available):
                    return self._switch_to_dijkstra('NO_GRAPH_PATH')
                if goal is None:
                    self.graph_search_deadline = None
                    self._remember_human_block()
                    return self._decision(status='GOAL_UNREACHABLE')
                self.planner.last_plan_failure = job.planner.last_plan_failure
                self.planner.current_path = (None if job.planner.current_path is None
                                             else job.planner.current_path.copy())
                self.planner.goal_q = np.asarray(goal).copy()
                self.planner.path_revision = job.planner.path_revision
            else:
                goal = self.profiler.call(
                    "goal_selection", self.planner.select_goal,
                    self.target_base,
                    self.goal_tolerance,
                    self.target_clearance,
                )

                if goal is None:
                    self._remember_human_block()
                    return self._decision(
                        status=(
                            "GOAL_UNREACHABLE" if self.planner.human_data_ready()
                            else "HUMAN_VISION_UNKNOWN"
                        )
                    )

                if self.planner_mode == 'rrt':
                    return self._start_primary_rrt(goal)
                planned = self.profiler.call(
                    "path_search", self.planner.plan, self.current_q.copy(), goal)
                if not planned and self.planner.last_plan_failure == "NO_GRAPH_PATH":
                    alternative = self.profiler.call(
                        "alternative_goal_search", self.planner.find_alternative_goal_path,
                        self.current_q.copy(), self.target_base, goal,
                        self.goal_tolerance, self.target_clearance,
                    )
                    if alternative is not None:
                        goal, planned = alternative, True
            if not planned:
                return self._handle_graph_plan_failure(goal)

            self.graph_search_deadline = None
            self.human_retry_count = 0
            self.goal_q = np.asarray(goal, dtype=float).copy()
            self.current_path = self.planner.current_path.copy()
            self.path_source = 'GNG_DIJKSTRA' if self.graph_using_dijkstra else 'GNG_ASTAR'
            self.graph_using_dijkstra = self.graph_algorithm == 'dijkstra'

            self.path_sent = False
            self.human_replan_blocked = False
            self.recovery_blocked = False
            return self._decision(status="PATH_READY")

        except Exception as error:
            self._cancel_graph_search('PLANNING_ERROR')
            self._record_error("planning", error)
            self.current_path = None
            self.goal_q = None

            return self._decision(status="PLANNING_ERROR")

    def _handle_graph_plan_failure(self, goal):
        """Choose fallback or recovery for a completed graph failure."""
        failure = self.planner.last_plan_failure
        if failure == "NO_GRAPH_PATH":
            self.last_graph_failure = {
                "sequence": self.graph_attempt_sequence,
                "target_generation": self.target_generation,
                "start": self.current_q.copy(), "goal": np.asarray(goal).copy(),
            }
        self.human_retry_count += 1
        self._remember_human_block()
        if failure == "HUMAN_VISION_UNKNOWN":
            return self._decision(status="HUMAN_VISION_UNKNOWN")
        if failure == "START_INVALID":
            if self._prepare_safe_recovery():
                return self._decision(status="SAFE_RECOVERY_READY")

            self.recovery_blocked = True
            return self._decision(status="RECOVERY_BLOCKED")

        if failure == "NO_GRAPH_PATH":
            if self._request_rrt_fallback():
                return self._rrt_pending_decision()
            if self._defer_rrt_for_inputs():
                return self._rrt_refresh_wait()
            # One failed batch already exhausted all configured goal
            # alternatives. Waiting for an identical second batch
            # conflicts with the unchanged-environment retry cache.
            if self._prepare_safe_position():
                return self._decision(status="SAFE_POSITION_READY")
            if not self.feedback_ready() or not self.obstacle_data_ready():
                self.planning_required = True
                return self._decision(status=(
                    "WAITING_FOR_FEEDBACK" if not self.feedback_ready()
                    else "WAITING_FOR_OBSTACLES"
                ))
            if not self.planner.human_data_ready():
                self._remember_human_block()
                return self._decision(status="HUMAN_VISION_UNKNOWN")
        self.graph_search_deadline = None
        self.graph_using_dijkstra = self.graph_algorithm == 'dijkstra'
        return self._decision(status="NO_PATH")

    @profiled("manager_step", new_cycle=True)
    def step(self):
        return run_planning_cycle(self)

    def _dispatch_ready_path(self):
        return dispatch_planning_path(self)
