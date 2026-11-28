"""Deterministic four-connected A* with footprint inflation and separate costs."""

import hashlib
import heapq
import json
from math import floor, hypot
import random

from nudge_core.contracts import Plan
from nudge_core.fields import inside
from nudge_core.information import RobotPlanningView


class PlanningError(ValueError):
    pass


class GridPlanner:
    def __init__(self, robot_view, radius, resolution=0.25, seed=0):
        if not isinstance(robot_view, RobotPlanningView):
            raise TypeError("GridPlanner accepts only a RobotPlanningView")
        self.robot_view, self.radius, self.resolution, self.seed = robot_view, radius, resolution, seed
        xmin, ymin, xmax, ymax = robot_view.geometry.bounds
        self.origin = (xmin, ymin)
        self.shape = (floor((xmax - xmin) / resolution) + 1, floor((ymax - ymin) / resolution) + 1)
        if self.shape[0] * self.shape[1] > 250000:
            raise PlanningError("grid exceeds 250000 cells; increase grid_resolution")
        self._edges = {}

    def point(self, cell):
        return tuple(self.origin[i] + cell[i] * self.resolution for i in range(2))

    def anchor(self, point):
        candidates = []
        base = tuple(round((point[i] - self.origin[i]) / self.resolution) for i in range(2))
        for dx in range(-2, 3):
            for dy in range(-2, 3):
                cell = (base[0] + dx, base[1] + dy)
                p = self.point(cell)
                if self.valid(cell) and self.robot_view.geometry.segment_clear(point, p, self.radius):
                    candidates.append((hypot(p[0] - point[0], p[1] - point[1]), cell))
        if not candidates:
            raise PlanningError("no collision-free grid anchor near start or goal; use a finer grid")
        return min(candidates)[1]

    def valid(self, cell):
        return (all(0 <= cell[i] < self.shape[i] for i in range(2)) and
                not self.robot_view.geometry.collides(*self.point(cell), self.radius + 0.02))

    def edge_clear(self, a, b):
        key = tuple(sorted((a, b)))
        if key not in self._edges:
            self._edges[key] = self.robot_view.geometry.segment_clear(self.point(a), self.point(b), self.radius)
        return self._edges[key]

    def plan(self, start, goal, objective):
        source, target = self.anchor(start), self.anchor(goal.pose[:2])
        directions = [(1, 0), (0, 1), (-1, 0), (0, -1)]
        random.Random(self.seed).shuffle(directions)  # Seeded tie breaking, no global RNG.
        serial = 0
        queue = [(0.0, serial, source)]
        costs, parents = {source: 0.0}, {}
        closed = set()
        while queue:
            _, _, current = heapq.heappop(queue)
            if current in closed:
                continue
            if current == target:
                cells = [current]
                while current in parents:
                    current = parents[current]
                    cells.append(current)
                points = [tuple(start)] + [self.point(c) for c in reversed(cells)] + [tuple(goal.pose[:2])]
                points = tuple(p for i, p in enumerate(points) if i == 0 or p != points[i - 1])
                totals = {name: 0.0 for name in objective.feature_set}
                for a, b in zip(points, points[1:]):
                    for name, value in objective.segment_features(a, b).items():
                        totals[name] += value
                contributions = objective.path_contributions(points)
                cost = sum(contributions.values())
                regions = tuple(r.id for r in self.robot_view.fields.regions
                                if any(inside(p, r.polygon) for p in points))
                plan_id = hashlib.sha256(json.dumps([goal.id, points, objective.weights, contributions], sort_keys=True).encode()).hexdigest()[:12]
                return Plan(plan_id, goal.id, points, cost, totals, regions, contributions)
            closed.add(current)
            for dx, dy in directions:
                other = current[0] + dx, current[1] + dy
                if other in closed or not self.valid(other) or not self.edge_clear(current, other):
                    continue
                tentative = costs[current] + objective.segment_cost(self.point(current), self.point(other))
                if tentative < costs.get(other, float("inf")):
                    costs[other], parents[other] = tentative, current
                    serial += 1
                    heuristic = objective.weights.get("distance", 0) * hypot(
                        self.point(other)[0] - goal.pose[0], self.point(other)[1] - goal.pose[1])
                    heapq.heappush(queue, (tentative + heuristic, serial, other))
        raise PlanningError(f"no route to goal '{goal.id}'")
