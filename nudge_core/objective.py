"""Hand-defined feature registry shared by any backend that supplies fields."""

from dataclasses import dataclass
from math import isfinite, hypot


@dataclass(frozen=True)
class Feature:
    id: str
    semantic_category: str
    required_fields: tuple[str, ...]
    units: str = "metres * normalized density [0, 1]"
    compatible_environments: tuple[str, ...] = ("usar_site", "silt_crossing", "control_grid")
    compatible_tasks: tuple[str, ...] = ("reconnaissance", "terrain_survey", "point_navigation")
    default_active: bool = False

    def density(self, fields, x, y):
        if not self.required_fields:
            return 1.0
        value = fields.at(self.required_fields[0], x, y)
        return 1.0 - value if self.id in ("knowledge", "traversability") else value


FEATURES = {
    "distance": Feature("distance", "efficiency", (), "metres", default_active=True),
    "risk": Feature("risk", "safety", ("risk",)),
    "traversability": Feature("traversability", "terrain", ("traversability",)),
    "knowledge": Feature("knowledge", "epistemic", ("environmental_confidence",)),
    "context": Feature("context", "context", ("context_cost",)),
    "nudge": Feature("nudge", "corrective_objective", ("nudge_cost",)),
    "soft_ground": Feature("soft_ground", "semantic_terrain", ("soft_ground",), compatible_environments=("silt_crossing",)),
    "standing_water": Feature("standing_water", "semantic_terrain", ("standing_water",), compatible_environments=("silt_crossing",)),
    "heat": Feature("heat", "semantic_hazard", ("heat",)),
}

FIELD_DEFAULTS = {"risk": 0.0, "traversability": 1.0, "environmental_confidence": 1.0,
                  "context_cost": 0.0, "nudge_cost": 0.0, "soft_ground": 0.0, "standing_water": 0.0, "heat": 0.0}


class Objective:
    def __init__(self, feature_set, weights, fields, environment_id, task_id, modifications=()):
        self.feature_set = tuple(feature_set)
        self.fields = fields
        self.modifications = tuple(modifications)
        for name in self.feature_set:
            if name not in FEATURES:
                raise ValueError(f"objective.feature_set: unknown feature '{name}'")
            feature = FEATURES[name]
            if environment_id not in feature.compatible_environments or task_id not in feature.compatible_tasks:
                raise ValueError(f"objective.feature_set: feature '{name}' incompatible with {environment_id}/{task_id}")
            for required in feature.required_fields:
                if required not in fields.defaults:
                    raise ValueError(f"feature '{name}' requires spatial field '{required}'")
        self.weights = {}
        self.set_weights(weights)

    def set_weights(self, weights):
        if set(weights) != set(self.feature_set):
            raise ValueError("objective.weights must contain exactly the active feature_set")
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not isfinite(v) or v < 0 for v in weights.values()):
            raise ValueError("objective.weights must be finite nonnegative numbers")
        self.weights = dict(weights)

    def segment_features(self, a, b):
        ds = hypot(b[0] - a[0], b[1] - a[1])
        x, y = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
        return {name: ds * FEATURES[name].density(self.fields, x, y) for name in self.feature_set}

    def segment_cost(self, a, b):
        return sum(self.segment_contributions(a, b).values())

    def segment_contributions(self, a, b):
        contributions = {k: self.weights[k] * v for k, v in self.segment_features(a, b).items()}
        ds = hypot(b[0] - a[0], b[1] - a[1])
        for modification in self.modifications:
            if modification.kind != "constraint":
                contributions[f"corrective:{modification.id}"] = ds * modification.density((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
        return contributions

    def path_contributions(self, points):
        result = {}
        for a, b in zip(points, points[1:]):
            for name, value in self.segment_contributions(a, b).items():
                result[name] = result.get(name, 0.0) + value
        return result
