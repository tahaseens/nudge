"""Explicit information ownership and debug contributions, independent of ROS.

Only RobotPlanningView crosses the navigation-planner boundary. Evaluator data
and private human estimates are deliberately absent from that contract.
"""

from copy import deepcopy
from dataclasses import asdict, dataclass, field, replace
from math import isfinite

from .fields import Region, SemanticObject, SpatialFields, WorldGeometry, inside
from .objective import FIELD_DEFAULTS


CONDITIONS = ("both_informed", "robot_only", "human_only", "both_uncertain",
              "robot_inaccurate", "incorrect_correction")


@dataclass(frozen=True)
class FeatureProvenance:
    source: str
    confidence: float = 0.0
    timestamp_s: float = 0.0
    communicated_to: tuple[str, ...] = ()
    reason: str = "scenario-defined estimate"


@dataclass(frozen=True)
class FeatureRecord:
    id: str
    feature: str
    value: object
    scope: str
    provenance: FeatureProvenance


@dataclass(frozen=True)
class RobotPlanningView:
    geometry: WorldGeometry  # Robot-estimated occupancy, never physical truth.
    fields: SpatialFields
    revision: int = 0

    def constrained(self, polygons):
        return replace(self, geometry=WorldGeometry(self.geometry.bounds, self.geometry.obstacles + tuple(polygons)))


@dataclass(frozen=True)
class WorldGroundTruth:
    geometry: WorldGeometry
    fields: SpatialFields
    records: tuple[FeatureRecord, ...] = ()

    def at(self, name, x, y):
        return float(self.geometry.collides(x, y)) if name == "occupancy" else self.fields.at(name, x, y)


@dataclass(frozen=True)
class EnvironmentalAnnotation:
    id: str
    kind: str
    polygon: tuple
    values: dict
    properties: dict
    provenance: FeatureProvenance


@dataclass
class AgentKnowledge:
    owner: str
    geometry: WorldGeometry
    fields: SpatialFields
    records: list[FeatureRecord]
    annotations: list[EnvironmentalAnnotation] = field(default_factory=list)
    revision: int = 0

    def at(self, name, x, y):
        if name == "occupancy":
            return float(self.geometry.collides(x, y) or any(a.kind == "obstacle" and inside((x, y), a.polygon) for a in self.annotations))
        return self._composed_fields().at(name, x, y)

    def _composed_fields(self):
        if not self.annotations:
            return self.fields
        regions = list(self.fields.regions)
        for a in self.annotations:
            values = dict(a.values)
            if a.properties.get("active", True):
                for name, prop in {"soft_ground": "soft_ground", "standing_water": "waterlogged", "heat": "heat_source"}.items():
                    if a.properties.get(prop) is True:
                        values[name] = 1.0
            regions.append(Region(a.id, a.polygon, a.kind, values, dict(a.properties)))
        return SpatialFields(self.fields.defaults, tuple(regions), self.fields.objects)

    def planning_view(self):
        obstacles = self.geometry.obstacles + tuple(a.polygon for a in self.annotations if a.kind == "obstacle")
        return RobotPlanningView(WorldGeometry(self.geometry.bounds, obstacles),
                                 deepcopy(self._composed_fields()),
                                 self.revision)

    def add_annotation(self, annotation):
        if any(a.id == annotation.id for a in self.annotations) or any(r.scope == annotation.id for r in self.records):
            raise ValueError(f"duplicate annotation ID or existing feature scope '{annotation.id}'")
        self.annotations.append(deepcopy(annotation))
        values = {**annotation.values, **{"semantic_properties": annotation.properties}}
        if annotation.kind == "obstacle":
            values["occupancy"] = 1.0
        self.records.extend(FeatureRecord(f"{annotation.id}:{name}", name, deepcopy(value), annotation.id,
                                          annotation.provenance) for name, value in values.items())
        self.revision += 1

    def remove_annotation(self, annotation_id):
        if not any(a.id == annotation_id for a in self.annotations):
            raise ValueError(f"unknown annotation ID '{annotation_id}'")
        self.annotations = [a for a in self.annotations if a.id != annotation_id]
        self.records = [r for r in self.records if r.scope != annotation_id]
        self.revision += 1


@dataclass
class RobotKnowledge(AgentKnowledge):
    pass


@dataclass
class HumanKnowledge(AgentKnowledge):
    pass


@dataclass(frozen=True)
class PlanningModification:
    id: str
    kind: str  # avoid, prefer, or constraint; none are factual observations.
    polygon: tuple
    magnitude: float
    provenance: FeatureProvenance
    expires_at_s: float | None = None

    def density(self, x, y):
        contained = inside((x, y), self.polygon)
        return self.magnitude * (not contained if self.kind == "prefer" else contained)


@dataclass
class SharedPlanningState:
    robot_objective_weights: dict
    assumed_goal_id: str
    operator_context: str
    human_weight_overrides: dict = field(default_factory=dict)
    modifications: list[PlanningModification] = field(default_factory=list)
    communications: list[dict] = field(default_factory=list)
    correction_interpretation: dict | None = None
    authority_state: str = "AUTONOMOUS"
    requested_authority: str | None = None
    active_plan: object = None
    autonomous_plan: object = None
    robot_assumed_goal_id: str | None = None

    def __post_init__(self):
        if self.robot_assumed_goal_id is None:
            self.robot_assumed_goal_id = self.assumed_goal_id

    @property
    def effective_weights(self):
        return {**self.robot_objective_weights, **self.human_weight_overrides}


def provenance(value, owner, defaults=None):
    settings = {"source": f"scenario_{owner}", "confidence": 0.0, "timestamp_s": 0.0,
                "communicated_to": [], "reason": "scenario-defined estimate", **(defaults or {}), **value}
    if not isinstance(settings["source"], str) or not settings["source"]:
        raise ValueError("feature provenance source must be a nonempty string")
    for name in ("confidence", "timestamp_s"):
        number = settings[name]
        if isinstance(number, bool) or not isinstance(number, (int, float)) or not isfinite(number) or number < 0:
            raise ValueError(f"feature provenance {name} must be finite and nonnegative")
    if settings["confidence"] > 1:
        raise ValueError("feature provenance confidence must be in [0, 1]")
    if any(agent not in ("robot", "human") for agent in settings["communicated_to"]):
        raise ValueError("communicated_to must contain robot and/or human")
    return FeatureProvenance(**{**settings, "communicated_to": tuple(settings["communicated_to"])})


def validate_polygon(polygon, bounds):
    if not isinstance(polygon, (list, tuple)) or len(polygon) < 3 or any(not isinstance(p, (list, tuple)) or len(p) != 2 for p in polygon):
        raise ValueError("annotation polygon requires at least three [x, y] points")
    xmin, ymin, xmax, ymax = bounds
    if any(not all(isinstance(v, (int, float)) and not isinstance(v, bool) and isfinite(v) for v in p)
           or not (xmin <= p[0] <= xmax and ymin <= p[1] <= ymax) for p in polygon):
        raise ValueError("annotation polygon must be finite and inside bounds")
    if abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(polygon, polygon[1:] + polygon[:1]))) < 1e-9:
        raise ValueError("annotation polygon must have nonzero area")
    return tuple(map(tuple, polygon))


def build_map(config, bounds, owner):
    """No truth fallback: caller supplies a complete estimate or legacy copy."""
    obstacles = tuple(validate_polygon(p, bounds) for p in config["obstacles"])
    defaults = {**FIELD_DEFAULTS, "environmental_confidence": 0.0, **config.get("field_defaults", {})}
    regions, records = [], []
    default_metadata = config.get("provenance", {})
    if "occupancy" in defaults or any("occupancy" in r["fields"] for r in config["regions"]):
        raise ValueError("occupancy is configured with obstacle polygons, independently of scalar fields")
    records.append(FeatureRecord("default:occupancy", "occupancy", 0.0, "default", provenance({}, owner, default_metadata)))
    for name, value in defaults.items():
        records.append(FeatureRecord(f"default:{name}", name, value, "default",
            provenance(config.get("feature_provenance", {}).get(name, {}), owner, default_metadata)))
    for i, polygon in enumerate(obstacles):
        records.append(FeatureRecord(f"obstacle:{i}", "occupancy", 1.0, f"obstacle:{i}",
                                     provenance({}, owner, default_metadata)))
    for region in config["regions"]:
        polygon = validate_polygon(region["polygon"], bounds)
        if set(region["fields"]) - set(defaults):
            raise ValueError(f"region.{region['id']}: custom fields require field_defaults")
        regions.append(Region(region["id"], polygon, region.get("semantic_type", ""),
                              deepcopy(region["fields"]), deepcopy(region.get("properties", {}))))
        for name, value in {**region["fields"], "semantic_properties": region.get("properties", {})}.items():
            records.append(FeatureRecord(f"{region['id']}:{name}", name, deepcopy(value), region["id"],
                provenance(region.get("feature_provenance", {}).get(name, {}), owner, default_metadata)))
    objects = tuple(SemanticObject(o["id"], o["category"], tuple(o["position"]), o["influence_radius"], deepcopy(o["properties"]))
                    for o in config["objects"])
    for properties in [r.properties for r in regions] + [o.properties for o in objects]:
        for key in ("active", "soft_ground", "waterlogged", "heat_source", "electronic"):
            if key in properties and not isinstance(properties[key], bool):
                raise ValueError(f"{owner}: semantic property '{key}' must be boolean")
    for obj, definition in zip(objects, config["objects"]):
        if not (bounds[0] <= obj.position[0] <= bounds[2] and bounds[1] <= obj.position[1] <= bounds[3]):
            raise ValueError(f"object.{obj.id}: position outside bounds")
        records.append(FeatureRecord(f"object:{obj.id}", "semantic_properties",
                                     {"category": obj.category, **obj.properties}, obj.id,
                                     provenance(definition.get("provenance", {}), owner, default_metadata)))
    for group in (regions, objects):
        if len({item.id for item in group}) != len(group):
            raise ValueError(f"{owner}: duplicate region or object ID")
    return WorldGeometry(tuple(bounds), obstacles), SpatialFields(defaults, tuple(regions), objects), records


@dataclass
class InformationState:
    world: WorldGroundTruth
    robot: RobotKnowledge
    human: HumanKnowledge
    shared: SharedPlanningState
    condition: str
    debug_presets: list

    def snapshot(self):
        return asdict(self)


def build_information(data, legacy_fields):
    env, info = data["environment"], data.get("information")
    bounds = tuple(env["bounds"])
    legacy = {"obstacles": deepcopy(env["obstacles"]), "regions": deepcopy(env["regions"]),
              "objects": deepcopy(env.get("objects", [])), "field_defaults": deepcopy(legacy_fields.defaults),
              "provenance": {"source": "legacy_scenario", "confidence": 1.0}}
    if info is None:
        # v1 migration is a one-time, independently copied known-map assumption.
        info = {"condition": "both_informed", "world_ground_truth": legacy,
                "robot_knowledge": legacy, "human_knowledge": legacy}
        info["world_ground_truth"] = deepcopy(legacy)
        info["world_ground_truth"]["field_defaults"]["environmental_confidence"] = 1.0
        for region in info["world_ground_truth"]["regions"]:
            region["fields"].pop("environmental_confidence", None)
    world_geom, world_fields, world_records = build_map(info["world_ground_truth"], bounds, "simulator")
    robot_geom, robot_fields, robot_records = build_map(info["robot_knowledge"], bounds, "robot")
    human_geom, human_fields, human_records = build_map(info["human_knowledge"], bounds, "human")
    shared_config = info.get("shared_planning", {})
    shared = SharedPlanningState(deepcopy(data["objective"]["weights"]),
                                 shared_config.get("assumed_goal_id", data["task"]["assumed_goal"]),
                                 data["trial"]["operator_context"], deepcopy(shared_config.get("human_weight_overrides", {})),
                                 robot_assumed_goal_id=data["task"]["assumed_goal"])
    if shared.assumed_goal_id not in {g["id"] for g in data["goals"]}:
        raise ValueError("shared_planning.assumed_goal_id must reference a candidate goal")
    if set(shared.human_weight_overrides) - set(shared.robot_objective_weights):
        raise ValueError("shared_planning weights must reference active objective features")
    for value in shared_config.get("modifications", []):
        shared.modifications.append(parse_modification(value, bounds, 0))
    if len({m.id for m in shared.modifications}) != len(shared.modifications):
        raise ValueError("shared_planning: duplicate modification ID")
    return InformationState(WorldGroundTruth(world_geom, world_fields, tuple(world_records)),
                            RobotKnowledge("robot", robot_geom, robot_fields, robot_records),
                            HumanKnowledge("human", human_geom, human_fields, human_records), shared,
                            info["condition"], deepcopy(info.get("debug_contributions", [])))


def parse_modification(value, bounds, now):
    if value["kind"] not in ("avoid", "prefer", "constraint"):
        raise ValueError("planning modification kind must be avoid, prefer, or constraint")
    magnitude = value.get("magnitude", 1.0)
    duration = value.get("duration_s")
    if isinstance(magnitude, bool) or not isinstance(magnitude, (int, float)) or not isfinite(magnitude) or magnitude < 0:
        raise ValueError("planning modification magnitude must be finite and nonnegative")
    if duration is not None and (isinstance(duration, bool) or not isinstance(duration, (int, float)) or not isfinite(duration) or duration <= 0):
        raise ValueError("duration_s must be finite and positive")
    return PlanningModification(value["id"], value["kind"], validate_polygon(value["polygon"], bounds), magnitude,
                                provenance(value.get("provenance", {}), "human"),
                                now + duration if duration is not None else None)
