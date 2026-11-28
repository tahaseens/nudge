"""Independent spatial layers and semantic metadata; confidence is not occupancy."""

from dataclasses import dataclass
from math import hypot, ceil


Point = tuple[float, float]


def segment_distance(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) /
                         (dx * dx + dy * dy))) if dx or dy else 0.0
    return hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def inside(point, polygon):
    x, y = point
    result = False
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        if segment_distance(point, a, b) < 1e-10:
            return True
        if (a[1] > y) != (b[1] > y):
            if x < (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) + a[0]:
                result = not result
    return result


@dataclass(frozen=True)
class Region:
    id: str
    polygon: tuple[Point, ...]
    semantic_type: str
    fields: dict[str, float]
    properties: dict


@dataclass(frozen=True)
class SemanticObject:
    id: str
    category: str
    position: Point
    influence_radius: float
    properties: dict

    def feature_values(self):
        """Hand-defined property mapping, independent of task weights.

        Categories alone imply no cost. An irrelevant survey marker remains
        visible without becoming relevant to every objective.
        """
        if self.properties.get("active", True) is False:
            return {}
        mapping = {"soft_ground": "soft_ground", "standing_water": "waterlogged", "heat": "heat_source"}
        return {name: 1.0 for name, prop in mapping.items() if self.properties.get(prop) is True}


@dataclass(frozen=True)
class WorldGeometry:
    """Physical collision truth, deliberately independent of the epistemic map."""
    bounds: tuple[float, float, float, float]
    obstacles: tuple[tuple[Point, ...], ...]

    def collides(self, x, y, radius=0.0):
        xmin, ymin, xmax, ymax = self.bounds
        if x - radius <= xmin or x + radius >= xmax or y - radius <= ymin or y + radius >= ymax:
            return True
        for polygon in self.obstacles:
            if inside((x, y), polygon) or any(
                segment_distance((x, y), a, b) <= radius
                for a, b in zip(polygon, polygon[1:] + polygon[:1])
            ):
                return True
        return False

    def segment_clear(self, a, b, radius, spacing=0.04):
        # Inflate by half a sample interval to conservatively cover the gaps.
        length = hypot(b[0] - a[0], b[1] - a[1])
        count = max(1, ceil(length / spacing))
        margin = length / count / 2
        return all(not self.collides(a[0] + (b[0] - a[0]) * i / count,
                                     a[1] + (b[1] - a[1]) * i / count, radius + margin)
                   for i in range(count + 1))


@dataclass(frozen=True)
class SpatialFields:
    """Robot's supplied estimates; no sensor model or automatic knowledge update.

    Later regions override earlier regions per field, not per whole cell.
    Semantic feature influences combine by max and never modify occupancy.
    """
    defaults: dict[str, float]
    regions: tuple[Region, ...]
    objects: tuple[SemanticObject, ...]

    def at(self, name, x, y):
        value = self.defaults[name]
        for region in self.regions:
            if name in region.fields and inside((x, y), region.polygon):
                value = region.fields[name]
        for obj in self.objects:
            if hypot(x - obj.position[0], y - obj.position[1]) <= obj.influence_radius:
                value = max(value, obj.feature_values().get(name, 0.0))
        return value


@dataclass(frozen=True)
class EnvironmentState:
    truth: WorldGeometry
    robot_fields: SpatialFields
