#!/usr/bin/env python3

import argparse
from pathlib import Path

import numpy as np

from planning.algorithms.roadmap_search import RoadmapPlanner


class AStarPlanner(RoadmapPlanner):
    log_label = "A*"

    def _priority(self, cost, configuration, goal):
        return cost + float(np.linalg.norm(configuration - goal))


def main():
    import yaml

    from planning.algorithms.collision_filter import CollisionFilter

    parser = argparse.ArgumentParser(
        description="Offline CRA joint-space A* test"
    )

    parser.add_argument("--graph", type=Path, required=True)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--start-index", type=int, required=True)
    parser.add_argument("--goal-index", type=int, required=True)

    args = parser.parse_args()

    with args.config.open(encoding="utf-8") as file:
        config = yaml.safe_load(file)

    with np.load(args.graph, allow_pickle=False) as graph:
        joints = graph["joint_q"].copy()
        edges = graph["joint_edges"].copy()
        costs = graph["joint_costs"].copy()

    if not (
        0 <= args.start_index < len(joints)
        and 0 <= args.goal_index < len(joints)
    ):
        parser.error("Invalid start or goal index")

    checker = CollisionFilter(
        model_path=args.model,
        joint_names=list(config["robot"]["joints"]),
        safety_margin=float(
            config["planning"]["obstacle_safety_margin"]
        ),
    )

    planner = AStarPlanner(
        joint_q=joints,
        joint_edges=edges,
        joint_costs=costs,
        collision_filter=checker,
        max_joint_delta=float(
            config["planning"]["joint_graph"]["max_joint_delta"]
        ),
    )

    print("CRA Joint-Space A* Test")
    print(f"Joint nodes: {len(joints)}")
    print(f"Joint edges: {len(edges)}")

    path = planner.plan(
        joints[args.start_index],
        joints[args.goal_index],
    )

    if path is None:
        print("No collision-free path found")
        return

    distance = float(
        np.linalg.norm(
            np.diff(path, axis=0), axis=1
        ).sum()
    )

    print("\nPath found")
    print(f"Waypoints: {len(path)}")
    print(f"Joint distance: {distance:.4f} rad")
    print(
        f"Local connections used: "
        f"{planner.last_used_local_connections}"
    )


if __name__ == "__main__":
    main()
