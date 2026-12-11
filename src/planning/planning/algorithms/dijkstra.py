"""Dijkstra search on the CRA joint roadmap."""

from planning.algorithms.roadmap_search import RoadmapPlanner


class DijkstraPlanner(RoadmapPlanner):
    log_label = "Dijkstra"

    def _priority(self, cost, configuration, goal):
        return cost
