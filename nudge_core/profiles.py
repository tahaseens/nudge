"""Profiles describe capabilities; adapters implement them, never the reverse."""

from dataclasses import dataclass, field
from math import hypot


@dataclass(frozen=True)
class EnvironmentProfile:
    id: str
    description: str
    coordinates: str = "metres, right-handed x/y, heading radians CCW from +x"
    implemented: bool = True


@dataclass(frozen=True)
class RobotProfile:
    id: str
    embodiment: str
    state_space: tuple[str, ...]
    action_space: tuple[str, ...]
    dimensions_m: tuple[float, float, float]
    mass_kg: float
    max_linear_mps: float
    max_angular_rps: float
    sensors: tuple[str, ...]
    planners: tuple[str, ...]
    controllers: tuple[str, ...]
    supported_tasks: tuple[str, ...]
    acceleration_limits: tuple[float, float] | None = None
    wheel_radius_m: float = 0.08
    wheel_separation_m: float = 0.30
    footprint_radius_m: float | None = None

    @property
    def footprint_radius(self):
        # Conservative circle around the nominal body, independent of heading.
        return self.footprint_radius_m or hypot(*self.dimensions_m[:2]) / 2

    def wheel_angular_rates(self, v, omega):
        return ((v - omega * self.wheel_separation_m / 2) / self.wheel_radius_m,
                (v + omega * self.wheel_separation_m / 2) / self.wheel_radius_m)


@dataclass(frozen=True)
class TaskProfile:
    id: str
    environments: tuple[str, ...]
    embodiments: tuple[str, ...]
    payloads: tuple[str, ...]
    suggested_features: tuple[str, ...]
    implemented: bool = True


@dataclass(frozen=True)
class PayloadProfile:
    id: str
    properties: dict = field(default_factory=dict)


@dataclass(frozen=True)
class PhysicsProfile:
    id: str
    properties: dict = field(default_factory=dict)

    def to_dict(self):
        return {"id": self.id, "properties": dict(self.properties)}


ENVIRONMENTS = {
    "usar_site": EnvironmentProfile("usar_site", "USAR Site: damaged corridors, rubble and uncertain reconnaissance routes"),
    "silt_crossing": EnvironmentProfile("silt_crossing", "Silt Crossing: soft ground, waterlogged terrain and uncertain surfaces"),
    "control_grid": EnvironmentProfile("control_grid", "Control Grid: geometric navigation experiments"),
    "service_bay": EnvironmentProfile("service_bay", "Service Bay: future industrial equipment environment", implemented=False),
    "cargo_yard": EnvironmentProfile("cargo_yard", "Cargo Yard: future constrained transport environment", implemented=False),
}

ROBOTS = {
    "nudge_ugv": RobotProfile(
        "nudge_ugv", "differential_drive", ("x", "y", "heading", "v", "omega"),
        ("v", "omega"), (0.45, 0.32, 0.16), 11.0, 0.8, 1.5,
        ("lidar_2d", "optional_imu"), ("grid_astar", "nav2"),
        ("rotate_translate", "nav2"), ("reconnaissance", "terrain_survey", "point_navigation"),
    ),
}

TASKS = {
    "reconnaissance": TaskProfile(
        "reconnaissance", ("usar_site", "silt_crossing"), ("differential_drive",), ("none",),
        ("distance", "risk", "traversability", "knowledge")),
    "terrain_survey": TaskProfile(
        "terrain_survey", ("silt_crossing",), ("differential_drive",), ("none",),
        ("distance", "risk", "traversability", "knowledge", "soft_ground", "standing_water")),
    "point_navigation": TaskProfile(
        "point_navigation", ("usar_site", "silt_crossing", "control_grid"), ("differential_drive",), ("none",),
        ("distance", "knowledge")),
    "equipment_delivery": TaskProfile(
        "equipment_delivery", ("service_bay", "cargo_yard"), ("differential_drive",), ("none",),
        ("distance", "risk"), implemented=False),
    "fragile_transport": TaskProfile(
        "fragile_transport", ("cargo_yard",), ("differential_drive",), (),
        ("distance", "risk"), implemented=False),
}
PAYLOADS = {"none": PayloadProfile("none")}

# Only implemented capabilities are accepted. Future engine parameters must be
# negotiated by that adapter; metadata is never silently treated as physics.
PHYSICS = {
    ("2d", "lightweight"): {"kinematic_default": frozenset()},
    # Describes the existing Gazebo baseline, without promising parameter parity
    # or a scenario-to-SDF generator. Its launch/config still belongs to ROS.
    ("3d", "gazebo"): {"gazebo_harmonic_default": frozenset()},
}
