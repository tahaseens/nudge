"""Planar adapter contracts. Other embodiments must define their own state/action."""

from dataclasses import dataclass, field
from typing import Protocol

from .information import RobotKnowledge, RobotPlanningView, SharedPlanningState


@dataclass(frozen=True)
class PlanarCommand:
    v: float = 0.0
    omega: float = 0.0


@dataclass(frozen=True)
class RobotState:
    x: float
    y: float
    heading: float
    v: float = 0.0
    omega: float = 0.0


@dataclass(frozen=True)
class Goal:
    id: str
    pose: tuple[float, float, float]


@dataclass(frozen=True)
class Plan:
    id: str
    goal_id: str
    points: tuple[tuple[float, float], ...]
    cost: float
    feature_totals: dict[str, float]
    region_ids: tuple[str, ...]
    cost_contributions: dict[str, float] = field(default_factory=dict)


class NavigationBackend(Protocol):
    """Only the differential-drive navigation slice; no universal actuator API."""

    robot_knowledge: RobotKnowledge
    shared_planning: SharedPlanningState
    autonomous_command: PlanarCommand
    executed_command: PlanarCommand

    @property
    def robot_planning_view(self) -> RobotPlanningView: ...

    @property
    def state(self) -> RobotState: ...

    @property
    def candidate_goals(self) -> tuple[Goal, ...]: ...

    @property
    def current_plan(self) -> Plan: ...

    def step(self, command: PlanarCommand | None = None) -> RobotState: ...

    def replan(self, weights: dict[str, float] | None = None) -> Plan: ...
