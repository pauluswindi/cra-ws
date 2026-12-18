"""Bounded simulation fallback coordinator; commands belong to PlanningManager.

Reuse the shadow worker/model and real path preparation. Search output is a
candidate only; a second job certifies it on a fresh snapshot before delivery.
"""

from cra_planning_native import (
    capture_fallback_scene as fallback_scene, poll_rrt_fallback, rrt_fallback_context_issue,
)

import numpy as np

from planning_test_reference.rrt_shadow import ShadowRRTObserver


def rrt_settings(planning_config, robot_mode, override=''):
    """Resolve modes before node/model creation, retaining legacy shadow YAML."""
    settings = dict(planning_config.get('rrt', planning_config.get('rrt_shadow', {})))
    enabled = settings.pop('enabled', False)
    visible = settings.pop('visualization_enabled', True)
    if not isinstance(enabled, bool) or not isinstance(visible, bool):
        raise ValueError('RRT enabled and visualization_enabled must be boolean')
    configured = settings.pop('mode', 'shadow' if enabled else 'off')
    mode = override or configured
    if mode not in ('off', 'shadow', 'fallback'):
        raise ValueError('planning.rrt.mode must be off, shadow or fallback')
    budget = settings.pop('fallback_budget', 1.5)
    if mode != 'fallback':
        settings.pop('worker_validation_budget', None)
        settings.pop('manager_validation_budget', None)
    if mode == 'fallback':
        if robot_mode != 'simulation':
            raise ValueError('RRT fallback is simulation-only')
        settings['fallback_budget'] = budget
    return mode, visible, settings


class RRTFallbackCoordinator(ShadowRRTObserver):
    """One job, one result mailbox, one total deadline and no Motion publishers."""

    def __init__(self, *args, fallback_budget=1.2, worker_validation_budget=None,
                 manager_validation_budget=.5, **kwargs):
        if (isinstance(fallback_budget, bool) or not np.isfinite(fallback_budget)
                or fallback_budget <= 0.):
            raise ValueError('fallback_budget must be positive and finite')
        super().__init__(*args, **kwargs)
        self.fallback_budget = float(fallback_budget)
        self.delivery = None
        self.persistent = True
        self.worker_validation_budget = (self.settings['validation_budget']
                                         if worker_validation_budget is None
                                         else worker_validation_budget)
        self.manager_validation_budget = manager_validation_budget
        for value in (self.worker_validation_budget, manager_validation_budget):
            if isinstance(value, bool) or not np.isfinite(value) or value <= 0.:
                raise ValueError('Validation budgets must be positive and finite')
        self.candidate = None

    @staticmethod
    def context_reason(manager, attempt, start):
        return rrt_fallback_context_issue(manager, attempt, start)

    def _failure(self, reason):
        self.delivery = dict(sequence=self.attempt['sequence'],
                             target_generation=self.attempt['target_generation'], reason=reason)
        return dict(event='FALLBACK_REJECTED', mode='fallback', observation_only=False,
                    reason=reason, attempt=self.attempt['sequence'])

    def tick(self, manager):
        manager.rrt_session_repair_enabled = True
        if self.disabled:
            if manager.rrt_fallback_pending:
                self.attempt = dict(manager.rrt_fallback_attempt)
                return self._failure('WORKER_DISABLED')
            return None
        try:
            return self._poll(manager)
        except Exception as error:
            self.disabled = True
            if self.attempt is None:
                self.attempt = dict(manager.rrt_fallback_attempt)
            event = self._failure('WORKER_ERROR')
            event['error'] = f'{type(error).__name__}: {error}'
            return event

    def _poll(self, manager):
        return poll_rrt_fallback(self, manager)
