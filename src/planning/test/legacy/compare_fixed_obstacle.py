#!/usr/bin/env python3
"""Compare A*, Dijkstra, and RRT on fixed synthetic human geometry in MuJoCo."""

import argparse
from collections import Counter
import contextlib
from dataclasses import asdict, replace
import io
import json
import math
from pathlib import Path
import statistics
import time
from unittest.mock import patch

import numpy as np

from benchmark_rrt_connect import CONFIG, GRAPH, HUMAN, make_scenes, planner, recertify
from cra_planning_native import GraphAlgorithm
from cra_planning_native import RoadmapPlanner
from rrt_test_adapter import RRTConnectPlanner


def compare(scene, budget, repetitions):
    name, snapshot, start, goal = scene
    rows = []
    for seed in range(repetitions):
        methods = ('astar', 'dijkstra', 'rrt')
        for method in methods[seed % 3:] + methods[:seed % 3]:
            p = planner(snapshot)
            checker = p.collision_filter
            if not checker.is_state_valid(start) or not checker.is_state_valid(goal):
                raise ValueError(f'{name}: start and goal must be valid')
            direct = checker.is_edge_valid(start, goal)
            checker._human_report_cache.clear()

            if method == 'dijkstra':
                p.planner = RoadmapPlanner(p.joint_q, p.joint_edges, p.joint_costs,
                                            checker, max_joint_delta=p.max_joint_delta, algorithm=GraphAlgorithm.DIJKSTRA)
            elif method == 'rrt':
                search = RRTConnectPlanner(checker, step_size=.20, time_budget=budget)

            began = time.perf_counter()
            deadline = began + budget
            if method == 'rrt':
                path = search.plan(start, goal, seed)
                reason = search.last_plan_failure
                work = search.last_statistics
            else:
                with contextlib.redirect_stdout(io.StringIO()):
                    with contextlib.closing(p.plan_steps(start, goal)) as steps:
                        while time.perf_counter() < deadline:
                            try:
                                next(steps)
                            except StopIteration:
                                break
                path = p.current_path
                reason = p.last_plan_failure
                work = {'candidate_paths': p.planner.last_candidate_count}
            elapsed = time.perf_counter() - began
            if elapsed > budget:
                path, reason = None, 'TIME_BUDGET_EXHAUSTED'
            row = dict(method=method, seed=seed, elapsed_s=elapsed, reason=reason,
                       valid=False, work=work)
            if path is not None:
                try:
                    row.update(recertify(p, snapshot, path, start, goal))
                except (AssertionError, ValueError, RuntimeError) as error:
                    row.update(reason='RECERTIFICATION_FAILED', detail=str(error))
                else:
                    row['valid'] = True
            rows.append(row)
            print(f'{name:8} {method:8} run={seed + 1} {row["reason"]:24} '
                  f'valid={row["valid"]} search={elapsed:.3f}s', flush=True)
    return dict(name=name, capsule_snapshot=asdict(snapshot), start=start.tolist(),
                goal=goal.tolist(), direct_edge_valid=direct, runs=rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--budget', type=float, default=5.)
    parser.add_argument('--repetitions', type=int, default=5)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not math.isfinite(args.budget) or args.budget <= 0 or args.repetitions < 1:
        parser.error('budget and repetitions must be positive')
    with patch('time.monotonic', return_value=100.):
        _, blocked, start, goal = make_scenes()[1]
        capsule = blocked.capsules[0]
        offset = np.array([.25, 0., 0.])
        shifted = replace(blocked, capsules=(replace(
            capsule, start=tuple(np.asarray(capsule.start) + offset),
            end=tuple(np.asarray(capsule.end) + offset)),))
        results = [compare((name, snapshot, start, goal), args.budget, args.repetitions)
                   for name, snapshot in [('blocked', blocked), ('shifted', shifted)]]
    for scene in results:
        print(f'{scene["name"]}: direct_edge_valid={scene["direct_edge_valid"]}')
        for method in ('astar', 'dijkstra', 'rrt'):
            runs = [row for row in scene['runs'] if row['method'] == method]
            print(f'  {method}: {sum(row["valid"] for row in runs)}/{len(runs)} valid, '
                  f'median={statistics.median(row["elapsed_s"] for row in runs):.3f}s, '
                  f'{dict(Counter(row["reason"] for row in runs))}')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(dict(
        scope='Synthetic frozen capsule, offline fixed joint goal, no Motion commands',
        graph=str(GRAPH), config=str(CONFIG), budget_s=args.budget,
        human_safety_margin_m=HUMAN['safety_margin'], scenes=results), indent=2) + '\n')


if __name__ == '__main__':
    main()
