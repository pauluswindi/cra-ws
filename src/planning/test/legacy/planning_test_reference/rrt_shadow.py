"""Observation coordinator using the isolated C++ RRT worker.

This adapter keeps ROS payloads on the timer thread. Search, clearance selection,
scene ownership, cancellation and progress snapshots are implemented in C++.
"""
import time

import numpy as np
from cra_planning_native import NativeRrtWorker, RrtCoordinatorState, rrt_scene_expiry
from simulation.frame_transform import FrameTransform


def scene_expiry(checker, scene):
    """Keep the original capture deadline, including a certified EMPTY scene."""
    return rrt_scene_expiry(
        scene.get('human_valid_until'), scene.get('human_received_at'),
        scene.get('human_expires_at') or None, checker.human_data_timeout)


def capture_scene(checker):
    """Copy all mutable obstacle arrays and retain original freshness times."""
    return {
        'revision': checker.environment_revision,
        'obstacles': checker.capture_obstacles(),
        'human_obstacles_enabled': checker.human_obstacles_enabled,
        'human_status': checker.human_status,
        'human_capsules': checker.human_capsules,
        'human_received_at': checker.human_received_at,
        'human_expires_at': checker.human_expires_at,
    }


class ShadowRRTObserver(RrtCoordinatorState):
    """One in-flight job, no backlog, no live checker mutation or command API.

    Human geometry may change during search: validate a candidate on a NEW
    snapshot in the same native worker. A change during validation rejects
    its report as current; there is no repeated validation loop or auto-resume.
    """

    def __init__(self, model_path, joint_names, checker_options, *,
                 search_budget=.5, selection_budget=2., preference_search_budget=.8,
                 validation_budget=.5, preferred_clearance=.07, retry_interval=3.,
                 executor=None, projection_bodies=('base_link', 'end_effector'),
                 visualization=None, step_size=.15, backward_first=False):
        super().__init__()
        if not isinstance(backward_first, bool):
            raise ValueError('RRT backward_first must be boolean')
        self.backward_first = backward_first
        settings = dict(step_size=step_size, search_budget=search_budget, selection_budget=selection_budget,
                        preference_search_budget=preference_search_budget,
                        validation_budget=validation_budget,
                        preferred_clearance=preferred_clearance, retry_interval=retry_interval)
        if any(isinstance(value, bool) or not np.isfinite(value) or value <= 0
               for value in settings.values()):
            raise ValueError('Shadow budgets, preference and retry interval must be positive')
        if preferred_clearance < checker_options['human_safety_margin']:
            raise ValueError('Shadow preference cannot reduce mandatory human margin')
        self.settings = settings
        self.sample_step = min(.01, checker_options['max_joint_step'])
        from planning.visualization.rrt_animation import visualization_settings
        self.visualization_settings = visualization_settings(visualization)
        # An executor is only injected by coordinator tests. Production uses
        # one native worker and never creates a Python child process or queue.
        self.executor = executor
        self.worker_arguments = (str(model_path), list(joint_names), checker_options,
                                 FrameTransform.ROBOT_FROM_MUJOCO_BASE)
        self.native_worker = NativeRrtWorker(*self.worker_arguments) if executor is None else None
        self.future = None
        self.job = None
        self.attempt = None
        self.disabled = False
        self.last_skip = None
        self.projection_bodies = tuple(projection_bodies)
        self.visualization_requested = False
        self.visualization_result = None
        self.live_packets_received = 0

    @staticmethod
    def _context_reason(manager, attempt, start):
        if (manager.target_base is None
                or manager.target_generation != attempt['target_generation']):
            return 'TARGET_CHANGED'
        latest = manager.last_graph_failure
        if latest is None or latest['sequence'] != attempt['sequence']:
            return 'PLANNING_ATTEMPT_SUPERSEDED'
        if (manager.fault or manager.motion_active or manager.pending_action is not None
                or manager.motion_status not in ('IDLE', 'COMPLETED', 'STOPPED')
                or manager.safe_recovery_active or manager.safe_position_active
                or manager.human_margin_recovery_active):
            return 'MOTION_CONTEXT_CHANGED'
        if not manager.feedback_ready():
            return 'FEEDBACK_STALE'
        if not manager.obstacle_data_ready():
            return 'OBSTACLES_STALE'
        if np.max(np.abs(manager.current_q - start)) > .01:
            return 'START_MOVED'
        checker = manager.planner.collision_filter
        if not checker.human_obstacles_enabled or not checker.human_data_ready():
            return 'HUMAN_VISION_UNKNOWN'
        return None

    def _submit(self, job):
        if job['kind'] == 'search':
            job.update(step_size=self.settings['step_size'],
                       backward_first=self.backward_first,
                       projection_bodies=self.projection_bodies,
                       persistent=getattr(self, 'persistent', False),
                       visualization_settings=self.visualization_settings,
                       visual_attempt=self.attempt['sequence'],
                       visual_generation=self.attempt['target_generation'])
        self.job = job
        if self.executor is None:
            self.future = self.native_worker.submit(job)
        else:
            self.future = self.executor.submit(self._execute_native_job, job)

    def _execute_native_job(self, job):
        """Support injected executors without restoring a Python search backend."""
        worker = NativeRrtWorker(*self.worker_arguments)
        worker.submit(job)
        while not worker.done():
            time.sleep(.001)
        return worker.result()

    def tick(self, manager):
        """Poll in a short ROS callback. Returned dicts are diagnostics only."""
        if self.disabled:
            return None
        try:
            return self._tick(manager)
        except Exception as error:
            # A broken worker cannot change live Planning/Motion decisions.
            self.disabled = True
            return {'event': 'DISABLED', 'reason': 'WORKER_ERROR',
                    'error': f'{type(error).__name__}: {error}', 'observation_only': True}

    def _tick(self, manager):
        now = time.monotonic()
        if self.future is not None:
            reason = self._context_reason(manager, self.attempt, self.job['start'])
            if self.discard_reason is None:
                self.discard_reason = reason
            if not self.future.done():
                return None
            result = self.future.result()
            self.future = None
            visualization = result.pop('visualization', None)
            if visualization is not None:
                result['visualization_summary'] = dict(
                    projected_nodes=sum(len(n) for n in visualization['trees'].values()),
                    recorded_events=len(visualization['events']),
                    projection_s=visualization['projection_s'],
                    dropped_nodes=visualization['dropped_nodes'],
                    dropped_events=visualization['dropped_events'])
            if visualization is not None and self.discard_reason is None:
                self.visualization_result = dict(
                    visualization, target_generation=self.attempt['target_generation'])
            path = result.pop('path', None)
            event = dict(result, event='RESULT', attempt=self.attempt['sequence'],
                         observation_only=True, candidate_points=0 if path is None else len(path),
                         capture_to_result_s=now - self.job['captured_at'],
                         feedback_age_s=now - manager.feedback_time
                         if manager.feedback_time is not None else None)
            event['human_age_at_capture_s'] = (
                self.job['captured_at'] - self.job['scene']['human_received_at'])
            event['human_age_at_result_s'] = now - self.job['scene']['human_received_at']
            if self.discard_reason:
                event.update(event='DISCARDED', disposition=self.discard_reason)
            elif result['kind'] == 'search' and result['reason'] == 'NONE' and path is not None:
                if not (np.array_equal(path[0], self.job['start'])
                        and np.array_equal(path[-1], self.job['goal'])):
                    event.update(event='DISCARDED', disposition='ENDPOINT_MISMATCH')
                    return event
                # Do not reuse the old search scene or refresh its expiry.
                scene = capture_scene(manager.planner.collision_filter)
                self._submit(dict(kind='validate', scene=scene,
                                  captured_at=now, sample_step=self.sample_step,
                                  start=manager.current_q.copy(), path=path,
                                  max_segment_delta=manager.planner.max_segment_delta,
                                  total_budget=self.settings['validation_budget']))
                event['event'] = 'LATEST_VALIDATION_SUBMITTED'
            elif result['kind'] == 'validate':
                checker = manager.planner.collision_filter
                if result['reason'] != 'NONE':
                    event['disposition'] = 'LATEST_VALIDATION_FAILED'
                elif checker.environment_revision != self.job['scene']['revision']:
                    event['disposition'] = 'ENVIRONMENT_CHANGED_AFTER_VALIDATION'
                elif np.max(np.abs(manager.current_q - self.job['start'])) > 1e-9:
                    event['disposition'] = 'START_CHANGED_AFTER_VALIDATION'
                elif now >= min(self.job['scene']['human_received_at']
                                + checker.human_data_timeout,
                                self.job['scene']['human_expires_at'] or float('inf')):
                    event['disposition'] = 'VALIDATION_SNAPSHOT_EXPIRED'
                else:
                    event['disposition'] = 'VALID_FOR_CURRENT_SCENE_NO_DISPATCH'
            return event

        attempt = manager.last_graph_failure
        if (attempt is None or attempt['sequence'] <= self.last_sequence
                or now - self.last_started < self.settings['retry_interval']):
            return None
        reason = self._context_reason(manager, attempt, attempt['start'])
        if reason:
            skip = (attempt['sequence'], reason)
            if self.last_skip != skip:
                self.last_skip = skip
                return {'event': 'SKIPPED', 'attempt': attempt['sequence'],
                        'reason': reason, 'observation_only': True}
            return None
        self.attempt = dict(attempt)
        self.last_sequence = attempt['sequence']
        self.mark_submitted(now)
        self._submit(dict(kind='search', scene=capture_scene(manager.planner.collision_filter),
                          captured_at=now, sample_step=self.sample_step,
                          start=manager.current_q.copy(), goal=attempt['goal'].copy(),
                          seed=attempt['sequence'],
                          visualize=self.visualization_requested,
                          projection_bodies=self.projection_bodies,
                          total_budget=self.settings['search_budget']
                          + self.settings['selection_budget'], **self.settings))
        return {'event': 'SEARCH_SUBMITTED', 'attempt': attempt['sequence'],
                'observation_only': True, 'scene_revision': self.job['scene']['revision']}

    def live_progress(self):
        if (self.native_worker is not None and self.future is self.native_worker
                and self.job['kind'] == 'search'):
            packet = self.native_worker.progress()
            if (packet is not None and self.discard_reason is None
                    and self.attempt is not None
                    and packet['attempt'] == self.attempt['sequence']):
                self.live_packets_received += 1
                return packet
            return None
        return None

    def close(self):
        self.disabled = True
        if self.native_worker is not None:
            self.native_worker.cancel()
        if self.future is not None:
            self.future.cancel()
        if self.executor is not None:
            self.executor.shutdown(wait=False, cancel_futures=True)
