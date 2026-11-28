"""Versioned JSON/YAML scenarios with structural and capability validation."""

from copy import deepcopy
from dataclasses import dataclass, replace
from importlib.resources import files
import json
from math import isfinite
from pathlib import Path

from jsonschema import Draft202012Validator
import yaml

from .contracts import Goal, RobotState
from .fields import EnvironmentState, Region, SemanticObject, SpatialFields, WorldGeometry
from .objective import FIELD_DEFAULTS, Objective
from .profiles import ENVIRONMENTS, ROBOTS, TASKS, PAYLOADS, PHYSICS, PhysicsProfile
from .information import InformationState, build_information


class ScenarioError(ValueError):
    pass


def _finite(value, path="scenario"):
    if value is not None and not isinstance(value, (dict, list, str, int, float, bool)):
        raise ScenarioError(f"{path}: expected JSON-compatible data, got {type(value).__name__}")
    if isinstance(value, float) and not isfinite(value):
        raise ScenarioError(f"{path}: numbers must be finite")
    if isinstance(value, dict):
        for key, child in value.items():
            if not isinstance(key, str):
                raise ScenarioError(f"{path}: object keys must be strings")
            _finite(child, f"{path}.{key}")
    if isinstance(value, list):
        for i, child in enumerate(value):
            _finite(child, f"{path}[{i}]")


def _profile(registry, name, path):
    if name not in registry:
        raise ScenarioError(f"{path}: unknown profile '{name}'; supported: {', '.join(registry)}")
    return registry[name]


@dataclass(frozen=True)
class Scenario:
    data: dict
    environment: EnvironmentState
    information: InformationState

    @property
    def id(self):
        return self.data["scenario_id"]

    @property
    def robot_profile(self):
        return replace(ROBOTS[self.data["robot"]["profile"]], **self.data["robot"].get("parameters", {}))

    @property
    def initial_state(self):
        return RobotState(*self.data["robot"]["initial_pose"])

    @property
    def goals(self):
        return tuple(Goal(g["id"], tuple(g["pose"])) for g in self.data["goals"])

    @property
    def assumed_goal(self):
        return next(g for g in self.goals if g.id == self.data["task"]["assumed_goal"])

    @property
    def physics(self):
        return PhysicsProfile(**self.data["simulation"]["physics_profile"])

    def objective(self):
        o = self.data["objective"]
        return Objective(o["feature_set"], o["weights"], self.environment.robot_fields,
                         self.data["environment"]["profile"], self.data["task"]["profile"])

    def to_dict(self):
        return deepcopy(self.data)

    @classmethod
    def from_dict(cls, value):
        data = deepcopy(value)
        # YAML anchors may describe matching estimates, but owners must never
        # share mutable configuration objects after loading or serialization.
        if isinstance(data, dict) and isinstance(data.get("information"), dict):
            info = data["information"]
            maps = [info] + list(info.get("variants", {}).values()) if isinstance(info.get("variants", {}), dict) else [info]
            for condition in maps:
                if isinstance(condition, dict):
                    for owner in ("world_ground_truth", "robot_knowledge", "human_knowledge"):
                        if owner in condition:
                            condition[owner] = deepcopy(condition[owner])
        _finite(data)
        schema = json.loads(files("nudge_core").joinpath("scenario.schema.json").read_text(encoding="utf-8"))
        error = next(Draft202012Validator(schema).iter_errors(data), None)
        if error:
            path = ".".join(str(part) for part in error.absolute_path) or "scenario"
            raise ScenarioError(f"{path}: {error.message}")
        env = data["environment"]
        ep = _profile(ENVIRONMENTS, env["profile"], "environment.profile")
        rp = replace(_profile(ROBOTS, data["robot"]["profile"], "robot.profile"), **data["robot"].get("parameters", {}))
        tp = _profile(TASKS, data["task"]["profile"], "task.profile")
        if not ep.implemented:
            raise ScenarioError(f"environment.profile: '{ep.id}' is reserved for future expansion")
        if not tp.implemented:
            raise ScenarioError(f"task.profile: '{tp.id}' is reserved for future expansion")
        if rp.footprint_radius < ROBOTS[rp.id].footprint_radius:
            raise ScenarioError("robot.parameters.footprint_radius_m: must enclose the nominal robot body")
        _profile(PAYLOADS, data["payload"]["profile"], "payload.profile")
        if ep.id not in tp.environments or rp.embodiment not in tp.embodiments or tp.id not in rp.supported_tasks:
            raise ScenarioError(f"task.profile: '{tp.id}' incompatible with {rp.id}/{ep.id}")
        if data["payload"]["profile"] not in tp.payloads or data["payload"].get("properties"):
            raise ScenarioError("payload: only the unmodified 'none' payload is implemented")
        sim = data["simulation"]
        supported = PHYSICS.get((sim["fidelity"], sim["backend"]), {})
        physics = sim["physics_profile"]
        if physics["id"] not in supported:
            raise ScenarioError(f"simulation.physics_profile: unsupported {sim['fidelity']}/{sim['backend']}/{physics['id']}")
        unsupported = set(physics["properties"]) - supported[physics["id"]]
        if unsupported:
            raise ScenarioError(f"simulation.physics_profile.properties: unsupported by {physics['id']}: {sorted(unsupported)}")
        if sim["backend"] != "lightweight" and sim.get("backend_config"):
            raise ScenarioError("simulation.backend_config: 2D integration/planner options cannot configure Gazebo; use backend_metadata")
        xmin, ymin, xmax, ymax = env["bounds"]
        if xmin >= xmax or ymin >= ymax:
            raise ScenarioError("environment.bounds: expected [xmin, ymin, xmax, ymax] with positive area")
        for polygon in env["obstacles"] + [r["polygon"] for r in env["regions"]]:
            area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(polygon, polygon[1:] + polygon[:1]))
            if abs(area) < 1e-9:
                raise ScenarioError("environment: polygons must have nonzero area")
            if any(not (xmin <= x <= xmax and ymin <= y <= ymax) for x, y in polygon):
                raise ScenarioError("environment: polygon outside bounds")
        for group in (data["goals"], env["regions"], env.get("objects", [])):
            if len({item["id"] for item in group}) != len(group):
                raise ScenarioError("scenario: duplicate goal, region, or object ID")
        ids = {g["id"] for g in data["goals"]}
        for key in ("assumed_goal", "ground_truth_goal"):
            if data["task"][key] not in ids:
                raise ScenarioError(f"task.{key}: must reference a candidate goal")
        truth = WorldGeometry(tuple(env["bounds"]), tuple(tuple(map(tuple, p)) for p in env["obstacles"]))
        if "information" not in data:
            for label, pose in [("robot.initial_pose", data["robot"]["initial_pose"])] + [(f"goal.{g['id']}", g["pose"]) for g in data["goals"]]:
                if truth.collides(*pose[:2], rp.footprint_radius + 0.02):
                    raise ScenarioError(f"{label}: outside bounds or colliding with the robot footprint")
        defaults = dict(FIELD_DEFAULTS)
        defaults.update(env.get("field_defaults", {}))
        regions = tuple(Region(r["id"], tuple(map(tuple, r["polygon"])), r.get("semantic_type", ""),
                               dict(r["fields"]), r.get("properties", {})) for r in env["regions"])
        for region in regions:
            if set(region.fields) - set(defaults):
                raise ScenarioError(f"region.{region.id}.fields: new fields require a field_defaults entry")
        objects = tuple(SemanticObject(o["id"], o["category"], tuple(o["position"]), o["influence_radius"], o["properties"])
                        for o in env.get("objects", []))
        for obj in objects:
            if not (xmin <= obj.position[0] <= xmax and ymin <= obj.position[1] <= ymax):
                raise ScenarioError(f"object.{obj.id}: position outside bounds")
            for key in ("active", "soft_ground", "waterlogged", "heat_source", "electronic"):
                if key in obj.properties and not isinstance(obj.properties[key], bool):
                    raise ScenarioError(f"object.{obj.id}.properties.{key}: expected boolean")
        fields = SpatialFields(defaults, regions, objects)
        try:
            information = build_information(data, fields)
            for label, pose in [("robot.initial_pose", data["robot"]["initial_pose"])] + [(f"goal.{g['id']}", g["pose"]) for g in data["goals"]]:
                if information.world.geometry.collides(*pose[:2], rp.footprint_radius + 0.02):
                    raise ValueError(f"{label}: colliding with world ground truth")
        except ValueError as exc:
            raise ScenarioError(str(exc)) from exc
        scenario = cls(data, EnvironmentState(information.world.geometry, information.robot.fields), information)
        try:
            scenario.objective()
        except ValueError as exc:
            raise ScenarioError(str(exc)) from exc
        return scenario


def load_scenario(path, information_condition=None):
    try:
        data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        if information_condition is not None:
            info = data.get("information", {})
            variants = info.get("variants", {})
            if information_condition not in variants:
                raise ScenarioError(f"unknown scenario-defined information condition '{information_condition}'")
            data["information"] = {**deepcopy(variants[information_condition]), "condition": information_condition,
                                   "variants": variants}
        return Scenario.from_dict(data)
    except (yaml.YAMLError, OSError) as exc:
        raise ScenarioError(f"{path}: {exc}") from exc
