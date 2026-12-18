"""Historical callback job fixture for regression tests, never imported by runtime.

Kept while worker tests are converted to owned native CollisionContext scenes.
"""
import os
import queue
import time
from cra_planning_native import (RrtSessionStore, prepare_rrt_handoff, project_configuration,
    rrt_result_failure, rrt_scene_expiry, rrt_scene_ready, run_rrt_job)
from clearance_test_adapter import ClearancePathPreference
from rrt_test_adapter import RRTConnectPlanner, RRTConnectSession
from planning_test_reference.collision_filter import CollisionFilter
from planning.visualization.rrt_trace import SearchTrace
from planning_test_reference.rrt_shadow import capture_scene, scene_expiry
from simulation.frame_transform import FrameTransform

_PROGRESS = None
_SESSION = None
_SESSION_STORE = RrtSessionStore()


def scene_ready(checker, scene):
    kind = scene.get('human_data_kind', 'OBSERVED')
    if kind in ('EMPTY', 'SIMULATION_CAMERA_OPTIONAL'):
        enabled = scene['human_obstacles_enabled']
        expires_at = scene_expiry(checker, scene)
    else:
        enabled = checker.human_obstacles_enabled
        expires_at = float('-inf')
    return rrt_scene_ready(kind, enabled, bool(scene['human_capsules']), expires_at,
                           time.monotonic, checker.human_data_ready)


def _restore(checker, scene):
    checker.restore_obstacles(scene['obstacles'])
    for field in ('human_obstacles_enabled', 'human_status', 'human_capsules',
                  'human_received_at', 'human_expires_at'):
        setattr(checker, field, scene[field])
    checker.environment_revision = scene['revision']
    checker._human_report_cache.clear()


def run_job(job, checker):
    """Run only in the worker (optional checker permits deterministic tests)."""
    began = time.perf_counter()
    trace = None
    search = None
    result = {'kind': job['kind'], 'worker_pid': os.getpid(), 'reason': 'WORKER_ERROR',
              'path': None, 'scene_revision': job['scene']['revision']}

    def ready():
        return scene_ready(checker, job['scene'])

    def elapsed():
        return time.perf_counter() - began

    deadline = job.get('request_deadline', float('inf'))

    def restore():
        _restore(checker, job['scene'])
        checker.max_joint_step = job['sample_step']

    def search_candidate(remaining):
        global _SESSION
        nonlocal trace, search
        visual = job.get('visualization_settings', {})
        last_progress = [float('-inf')]

        def progress(record):
            # Cumulative bounded snapshots tolerate dropped packets. Never
            # wait for RViz or perform FK/collision queries in this hook.
            now = time.perf_counter()
            if _PROGRESS is None or now - last_progress[0] < 1. / visual['publish_rate_hz']:
                return
            last_progress[0] = now
            packet = dict(trees=record.trees, events=record.events,
                          rejected=record.rejected, path=[],
                          dropped_events=record.dropped_events,
                          dropped_nodes=record.dropped_nodes,
                          attempt=job['visual_attempt'], session_id=job['visual_attempt'],
                          target_generation=job['visual_generation'],
                          scene_revision=job['scene']['revision'],
                          expires_at=scene_expiry(checker, job['scene']),
                          human_data_kind=job['scene'].get('human_data_kind', 'OBSERVED'),
                          reason='SEARCHING', live_partial=True)
            try:
                # Copy before the queue feeder serializes mutable lists.
                import copy
                _PROGRESS.put_nowait(copy.deepcopy(packet))
            except (queue.Full, OSError, ValueError):
                pass

        trace = (SearchTrace(
            max_nodes=visual.get('max_nodes_per_tree', 256),
            max_events=visual.get('max_events', 512),
            progress=progress if visual.get('mode') == 'live' else None)
            if job.get('visualize', False) else None)
        project_position = None
        if job.get('backward_first', False):
            base, eof = job.get('projection_bodies', ('base_link', 'end_effector'))
            base_id, eof_id = checker.model.body(base).id, checker.model.body(eof).id

            def project_position(q):
                return project_configuration(
                    checker.model, checker.data, checker.qpos_addresses, base_id, eof_id, q,
                    FrameTransform.ROBOT_FROM_MUJOCO_BASE)

        if job.get('persistent', False):
            new_session = _SESSION_STORE.select(job['visual_attempt'], job['visual_generation'])
            if new_session or _SESSION is None:
                _SESSION = None
                _SESSION = RRTConnectSession(
                    checker, step_size=job.get('step_size', .15), trace=trace,
                    project_position=project_position, session_factory=_SESSION_STORE.open)
            search = _SESSION
            if job.get('repair', False):
                search.request_repair()
            trace = search.trace
            search.time_budget = min(job['search_budget'], remaining)
            baseline = search.plan_slice(job['start'], job['goal'], seed=job['seed'])
        else:
            search = RRTConnectPlanner(
                checker, step_size=job.get('step_size', .15),
                time_budget=min(job['search_budget'], remaining), trace=trace,
                project_position=project_position)
            baseline = search.plan(job['start'], job['goal'], seed=job['seed'])
        result.update(reason=search.last_plan_failure, search=search.last_statistics)
        if baseline is not None and not job.get('use_preference', True):
            result['path'] = baseline
        elif baseline is not None:
            preference = ClearancePathPreference(
                checker, preferred_clearance=job['preferred_clearance'],
                time_budget=job['selection_budget'],
                search_budget=job['preference_search_budget'])
            selected = preference.improve(baseline, seed=job['seed'])
            result.update(reason=preference.last_plan_failure, path=selected,
                          preference=preference.last_statistics)
        return result['reason']

    def validate_candidate():
        prepared = prepare_rrt_handoff(
            job['path'], job['start'], job['max_segment_delta'], checker)
        result.update(reason='NONE', points=len(prepared))
        if job.get('return_prepared', False):
            result['prepared_path'] = prepared

    try:
        gate_failure, ran_job = run_rrt_job(
            job['kind'], deadline, restore, ready, search_candidate, validate_candidate,
            lambda: job['total_budget'], elapsed, time.monotonic)
        if gate_failure is not None:
            result['reason'] = gate_failure
            if ran_job:
                result.update(path=None, prepared_path=None)
    except Exception as error:
        result.update(reason='VALIDATION_FAILED' if job['kind'] == 'validate'
                      else 'WORKER_ERROR', error=f'{type(error).__name__}: {error}')
        result['failure'] = checker.last_path_validation_failure if checker else None
        gate_failure = rrt_result_failure(
            ready if checker is not None else lambda: True, False, True,
            job.get('total_budget', float('inf')), deadline, elapsed, time.monotonic)
        if gate_failure is not None:
            result['reason'] = gate_failure
    finally:
        result['elapsed_s'] = time.perf_counter() - began
        if trace is not None:
            # Projection happens after search/selection, in this worker's private data.
            # A visualization error must never change the search result.
            try:
                base, eof = job.get('projection_bodies', ('base_link', 'end_effector'))
                projected = trace.project(lambda q: project_configuration(
                    checker.model, checker.data, checker.qpos_addresses,
                    checker.model.body(base).id, checker.model.body(eof).id, q,
                    FrameTransform.ROBOT_FROM_MUJOCO_BASE))
                result['visualization'] = dict(
                    projected, session_id=job.get('visual_attempt'),
                    scene_revision=job['scene']['revision'],
                    expires_at=scene_expiry(checker, job['scene']),
                    human_data_kind=job['scene'].get('human_data_kind', 'OBSERVED'),
                    reason=search.last_plan_failure, search_elapsed_s=result['elapsed_s'],
                    projection_s=time.perf_counter() - began
                    - result['elapsed_s'])
            except Exception as error:
                result['visualization_error'] = f'{type(error).__name__}: {error}'
    return result


