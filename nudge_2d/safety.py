"""Simulation-engine safety guard. World truth is never passed to planning."""

from math import ceil


class SimulationSafetyFilter:
    def __init__(self, world, footprint_radius):
        self._world = world
        self._radius = footprint_radius

    def blocks(self, state, command, dt, integrate, forbidden=()):
        count = max(1, ceil(abs(command.v) * dt / 0.02), ceil(abs(command.omega) * dt / 0.05))
        margin = abs(command.v) * dt / count / 2
        for i in range(1, count + 1):
            sample = integrate(state, command, dt * i / count)
            if self._world.geometry.collides(sample.x, sample.y, self._radius + margin):
                return True
            if forbidden:
                from nudge_core.fields import WorldGeometry
                constraints = WorldGeometry(self._world.geometry.bounds, tuple(forbidden))
                if constraints.collides(sample.x, sample.y, self._radius + margin):
                    return True
        return False
