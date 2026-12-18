#!/usr/bin/env python3

from collections import OrderedDict
import time

from cra_planning_native import (
    ContactState, EdgeStatus, MarginState, ObstacleScene, capture_obstacle_snapshot, check_contact_transition, check_edge,
    certify_robot_state, check_margin_transition, describe_arm_model, human_observation_fresh,
    geometry_local_box, initialize_collision_margins, parse_human_snapshot,
    restore_obstacle_snapshot, robot_contacts, robot_geometry_key, robot_human_collision,
    set_joint_configuration,
)

import mujoco
import numpy as np

import cra_planning_native as path_validation
from simulation.frame_transform import FrameTransform


def native_margin_state(report):
    if report is None:
        return None
    return MarginState(report["status"], report["clearance"], report["pairs"])


def native_contact_state(report):
    if report is None:
        return None
    return ContactState(report.get("status", ""), list(report["pairs"].items()),
                        report.get("min_distance", 0.))


class CollisionFilter:
    def __init__(
        self,
        model_path,
        joint_names,
        safety_margin=0.005,
        max_joint_step=0.02,
        human_safety_margin=0.10,
        human_data_timeout=0.5,
        human_report_cache_size=256,
    ):
        if (
            isinstance(human_report_cache_size, bool)
            or not isinstance(human_report_cache_size, int)
            or human_report_cache_size < 0
        ):
            raise ValueError("human_report_cache_size must be a non-negative integer")
        for name, value, minimum in (
            ("safety_margin", safety_margin, 0.0),
            ("max_joint_step", max_joint_step, 0.0),
            ("human_safety_margin", human_safety_margin, 0.0),
            ("human_data_timeout", human_data_timeout, 0.0),
        ):
            if not np.isfinite(value) or value < minimum or (
                name in ("max_joint_step", "human_data_timeout")
                and value == 0
            ):
                raise ValueError(f"Invalid {name}")

        self.model = mujoco.MjModel.from_xml_path(str(model_path))
        self.data = mujoco.MjData(self.model)

        self.safety_margin = float(safety_margin)
        self.max_joint_step = float(max_joint_step)
        self.human_safety_margin = float(human_safety_margin)
        self.human_data_timeout = float(human_data_timeout)
        self.environment_revision = 0
        self.last_state_validation_failure = None
        self.last_state_validation_clearance = None
        self.last_edge_validation_failure = None
        self.last_path_validation_failure = None
        self.human_report_cache_size = human_report_cache_size
        self._human_report_cache = OrderedDict()
        self.human_report_cache_hits = 0
        self.human_report_cache_misses = 0

        self.human_obstacles_enabled = False
        self.human_status = "UNKNOWN"
        self.human_capsules = ()
        self.human_received_at = None
        self.human_expires_at = None

        self.joint_names = list(joint_names)
        arm = describe_arm_model(self.model._address, self.joint_names)
        self.joint_ids = arm.joint_ids
        self.qpos_addresses = np.asarray(arm.qpos_addresses, dtype=int)
        self.lower = np.asarray(arm.lower, dtype=float)
        self.upper = np.asarray(arm.upper, dtype=float)
        self.limited = np.asarray(arm.limited, dtype=bool)
        self.base_id = arm.base_id
        self.robot_geoms = set(arm.robot_geoms)

        self.robot_human_boxes = {
            geom: geometry_local_box(self.model, geom)
            for geom in sorted(self.robot_geoms)
        }

        self._obstacle_scene = ObstacleScene(self.model._address)
        self.obstacle_geoms = self._obstacle_scene.obstacles

        initialize_collision_margins(self.model._address, self.data._address, self.safety_margin)

    def enable_human_obstacles(self, enabled):
        enabled = bool(enabled)

        if enabled != self.human_obstacles_enabled:
            self.human_obstacles_enabled = enabled
            self.environment_revision += 1
            self._human_report_cache.clear()

    def set_human_capsules(self, snapshot):
        """Store a validated HumanSnapshot, not a raw ROS message."""

        # A new observation boundary never inherits geometric results, even
        # when a stationary human produces exactly the same capsule values.
        self._human_report_cache.clear()
        status, capsules = parse_human_snapshot(snapshot)

        changed = (
            status != self.human_status
            or capsules != self.human_capsules
        )

        self.human_status = status
        self.human_capsules = capsules

        self.human_received_at = (
            time.monotonic()
            if status == "OBSERVED"
            else None
        )
        self.human_expires_at = getattr(snapshot, "expires_at", None)

        if changed and self.human_obstacles_enabled:
            self.environment_revision += 1

        return status == "OBSERVED"

    def human_data_ready(self):
        return human_observation_fresh(
            self.human_status, self.human_received_at, self.human_expires_at,
            time.monotonic(), self.human_data_timeout)

    def _human_collision_after_forward(self, include_pairs=False):
        if not self.human_data_ready():
            return {"status": "UNKNOWN", "clearance": None, "reason": "HUMAN_DATA_UNKNOWN"}
        revision = self.environment_revision
        geom_ids = sorted(self.robot_geoms)
        key = None
        cached = None
        geometry_key = None
        if self.human_report_cache_size:
            geometry_key = robot_geometry_key(
                self.model._address, self.data._address, self.base_id,
                geom_ids, self.robot_human_boxes)
        if geometry_key is not None:
            key = (
                revision, self.human_capsules, self.human_safety_margin, include_pairs,
                FrameTransform.ROBOT_FROM_MUJOCO_BASE.tobytes(), geometry_key,
            )
            cached = self._human_report_cache.get(key)
            if cached is not None:
                self._human_report_cache.move_to_end(key)
                self.human_report_cache_hits += 1
        if cached is not None:
            report = self._copy_human_report(cached)
        else:
            self.human_report_cache_misses += 1
            report = robot_human_collision(
                self.model, self.data, self.base_id, geom_ids, self.robot_human_boxes,
                self.human_capsules, self.human_safety_margin, include_pairs=include_pairs,
                robot_from_mujoco=FrameTransform.ROBOT_FROM_MUJOCO_BASE,
            )
        if not self.human_data_ready():
            return {"status": "UNKNOWN", "clearance": None, "reason": "HUMAN_DATA_UNKNOWN"}
        if self.environment_revision != revision:
            return {"status": "UNKNOWN", "clearance": None, "reason": "ENVIRONMENT_CHANGED"}
        if key is not None and cached is None and report["status"] in ("FAR", "NEAR"):
            self._human_report_cache[key] = self._copy_human_report(report)
            while len(self._human_report_cache) > self.human_report_cache_size:
                self._human_report_cache.popitem(last=False)
        return report

    @staticmethod
    def _copy_human_report(report):
        """Keep callers from mutating cached diagnostics or retreat pair data."""
        copied = report.copy()
        if "pairs" in copied:
            copied["pairs"] = copied["pairs"].copy()
        return copied

    def human_collision_report(self, joints):
        if not self.human_data_ready():
            return {
                "status": "UNKNOWN",
                "clearance": None,
                "reason": "HUMAN_DATA_UNKNOWN",
            }

        if not self._set_joint_configuration(joints):
            return {
                "status": "UNKNOWN",
                "clearance": None,
                "reason": "INVALID_JOINTS",
            }

        return self._human_collision_after_forward()

    def diagnose_state(self, joints):
        """Explain why a state is rejected; intended for on-demand debugging.

        This does not replace the fast boolean validity check used by A*.
        """
        if self.human_obstacles_enabled and not self.human_data_ready():
            return {"valid": False, "reason": "HUMAN_DATA_UNKNOWN"}

        if not self._set_joint_configuration(joints):
            return {"valid": False, "reason": "INVALID_JOINTS"}

        contacts = self.contact_report(joints)["contacts"]
        if contacts:
            closest = min(contacts, key=lambda item: item["distance"])
            return {
                "valid": False,
                "reason": "MUJOCO_CONTACT",
                "geom1": closest["geom1"],
                "geom2": closest["geom2"],
                "distance": closest["distance"],
            }

        if self.human_obstacles_enabled:
            human = self._human_collision_after_forward()
            if human["status"] != "FAR":
                return {
                    "valid": False,
                    "reason": "HUMAN_COLLISION" if human["status"] == "NEAR"
                    else "HUMAN_GEOMETRY_UNKNOWN",
                    "human": human,
                }

        return {"valid": True, "reason": "VALID"}

    def _set_joint_configuration(self, joints):
        joints = np.asarray(joints, dtype=np.float64)
        if joints.shape != (5,):
            return False
        # Read handles at call time because snapshot jobs replace model and data.
        return set_joint_configuration(self.model._address, self.data._address, joints,
                                       self.qpos_addresses, self.lower, self.upper,
                                       self.limited.tolist())

    def capture_obstacles(self):
        return capture_obstacle_snapshot(self.model._address, self.data._address)

    def restore_obstacles(self, snapshot):
        restore_obstacle_snapshot(snapshot, self.model._address, self.data._address)

    def set_obstacle_pose(self, name, position, quaternion=None, size=None):
        if name not in self.obstacle_geoms:
            raise ValueError(f"Unknown obstacle: {name}")
        position = np.asarray(position, dtype=float)
        rotation = np.asarray([1., 0., 0., 0.] if quaternion is None else quaternion, dtype=float)
        dimensions = None if size is None else np.asarray(size, dtype=float)
        if position.shape != (3,):
            raise ValueError("Position must contain three finite values")
        if rotation.shape != (4,):
            raise ValueError("Quaternion must contain four finite values")
        if dimensions is not None and dimensions.shape != (3,):
            raise ValueError("Size must contain positive dimensions")

        self._obstacle_scene.set_pose(
            self.model._address, self.data._address, name, position, rotation, dimensions)
        self.environment_revision += 1
        self._human_report_cache.clear()

    def remove_obstacle(self, name):
        self._obstacle_scene.remove(self.model._address, self.data._address, name)
        self.environment_revision += 1
        self._human_report_cache.clear()

    @staticmethod
    def _diagnostic_joints(joints):
        try:
            values = np.asarray(joints, dtype=float)
        except (TypeError, ValueError, OverflowError):
            return None
        return values.tolist() if values.shape == (5,) and np.isfinite(values).all() else None

    def _state_validation_failed(self, joints, reason, **details):
        """Retain the already computed rejection; do not run geometry again."""
        self.last_state_validation_failure = {
            "reason": reason, "q": self._diagnostic_joints(joints),
            "revision": self.environment_revision, **details,
        }
        return False

    def record_path_validation_failure(self, path, revision, check, failure,
                                       point_index=None, edge_index=None):
        """Describe the first rejected check in waypoint-then-edge traversal."""
        shaped = path.ndim == 2 and path.shape[1] == 5
        report = {
            "check": check, "failure": failure,
            "traversal": "WAYPOINTS_THEN_EDGES",
            "path_points": len(path) if shaped else None,
            "revision_before": revision, "revision_after": self.environment_revision,
            "point_index": point_index, "edge_index": edge_index,
        }
        if point_index is not None:
            report["point_q"] = self._diagnostic_joints(path[point_index])
        if edge_index is not None:
            report["edge_start_q"] = self._diagnostic_joints(path[edge_index])
            report["edge_goal_q"] = self._diagnostic_joints(path[edge_index + 1])
        self.last_path_validation_failure = report
        return False

    def is_state_valid(self, joints):
        self.last_state_validation_failure = None
        self.last_state_validation_clearance = None
        reason, clearance, details = certify_robot_state(
            self.model._address, self.data._address, joints, self.qpos_addresses,
            self.lower, self.upper, self.limited.tolist(), sorted(self.robot_geoms),
            self.safety_margin, self.human_obstacles_enabled, self.human_data_ready,
            self._human_collision_after_forward)
        self.last_state_validation_clearance = clearance
        if reason is None:
            return True
        return self._state_validation_failed(joints, reason, **(details or {}))

    def contact_report(self, joints):
        """Report MuJoCo contacts only; not a global distance query."""

        if not self._set_joint_configuration(joints):
            return {
                "status": "INVALID_INPUT",
                "contacts": [],
            }

        contacts = []

        for contact in robot_contacts(self.data._address, sorted(self.robot_geoms),
                                      self.safety_margin, False):
            contacts.append({
                "geom1": mujoco.mj_id2name(
                    self.model, mujoco.mjtObj.mjOBJ_GEOM, contact.geom1),
                "geom2": mujoco.mj_id2name(
                    self.model, mujoco.mjtObj.mjOBJ_GEOM, contact.geom2),
                "distance": contact.distance,
                "geom_ids": (contact.geom1, contact.geom2),
                "position": np.asarray(contact.position, dtype=float),
                "normal": np.asarray(contact.normal, dtype=float),
            })

        if any(
            item["distance"] < 0
            for item in contacts
        ):
            status = "PENETRATION"

        elif any(
            item["distance"] <= 0
            for item in contacts
        ):
            status = "CONTACT"

        elif contacts:
            status = "SAFETY_MARGIN"

        else:
            status = "CLEAR"

        return {
            "status": status,
            "contacts": contacts,
        }

    def recovery_contact_state(self, joints):
        report = self.contact_report(joints)

        if report["status"] in (
            "INVALID_INPUT",
            "JOINT_LIMIT",
        ):
            return None

        pairs = {}

        for contact in report["contacts"]:
            key = tuple(
                sorted(contact["geom_ids"])
            )

            pairs[key] = min(
                pairs.get(
                    key,
                    float("inf"),
                ),
                contact["distance"],
            )

        return {
            "status": report["status"],
            "pairs": pairs,
            "min_distance": min(
                pairs.values(),
                default=self.safety_margin,
            ),
        }

    def human_margin_state(self, joints):
        """Describe a non-contact state, including every robot/human pair.

        Margin retreat may leave an existing human safety buffer. It never
        permits penetration of either the human approximation or MuJoCo geoms.
        """
        if not self.human_obstacles_enabled or not self.human_data_ready():
            return None
        revision = self.environment_revision
        if self.contact_report(joints)["status"] != "CLEAR":
            return None
        report = self._human_collision_after_forward(include_pairs=True)
        if (
            report["status"] == "UNKNOWN" or report["clearance"] <= 0.0
            or not self.human_data_ready() or self.environment_revision != revision
        ):
            return None
        return report

    def is_human_margin_transition_valid(self, start, goal):
        """Certify non-worsening clearance for ALL initially close pairs.

        Pairs outside the margin must stay outside. Initially close pairs
        must never get closer and must not re-enter the buffer after exiting.
        Ordinary is_state_valid/is_edge_valid retain the original margins.
        """
        start = np.asarray(start, dtype=float)
        goal = np.asarray(goal, dtype=float)
        if (
            start.shape != (5,) or goal.shape != (5,)
            or not np.isfinite(start).all() or not np.isfinite(goal).all()
        ):
            return False
        revision = self.environment_revision
        return check_margin_transition(
            start, goal, min(self.max_joint_step, .005), self.human_safety_margin,
            lambda q: native_margin_state(self.human_margin_state(np.asarray(q))),
            lambda: self.environment_revision == revision, self.human_data_ready,
        )

    def is_recovery_transition_valid(
        self,
        start,
        goal,
        initial_state=None,
    ):
        # Contact retreat is not validated around moving humans.
        if self.human_obstacles_enabled:
            return False

        start = np.asarray(
            start,
            dtype=float,
        )

        goal = np.asarray(
            goal,
            dtype=float,
        )

        if (
            start.shape != (5,)
            or goal.shape != (5,)
            or not np.isfinite(start).all()
            or not np.isfinite(goal).all()
        ):
            return False

        revision = self.environment_revision
        return check_contact_transition(
            start, goal, min(self.max_joint_step, .005), self.safety_margin,
            native_contact_state(initial_state),
            lambda q: native_contact_state(self.recovery_contact_state(np.asarray(q))),
            lambda: self.environment_revision == revision,
        )

    def is_edge_valid(self, start, goal):
        self.last_edge_validation_failure = None
        start = np.asarray(start, dtype=np.float64)
        goal = np.asarray(goal, dtype=np.float64)
        if start.shape != (5,) or goal.shape != (5,):
            return False

        revision = self.environment_revision
        check = check_edge(start, goal, self.max_joint_step, self.is_state_valid,
                           lambda: self.environment_revision == revision)
        if check.status == EdgeStatus.STATE_INVALID:
            self.last_edge_validation_failure = {
                "sample_index": check.index, "sample_count": check.count,
                "fraction": check.fraction, "state": self.last_state_validation_failure,
            }
        elif check.status == EdgeStatus.SCENE_CHANGED:
            self.last_edge_validation_failure = {"reason": "ENVIRONMENT_CHANGED"}
        return check.status == EdgeStatus.CLEAR

    def is_path_valid(self, joint_path):
        return path_validation.complete(path_validation.is_path_valid_steps(joint_path, self))
