"""Headless stepping adapter with exact constant-twist differential-drive motion."""

from copy import deepcopy
from math import atan2, cos, hypot, isfinite, sin

from nudge_core.contracts import Plan, PlanarCommand, RobotState
from nudge_core.run_logging import RunLogger, route_record
from nudge_core.objective import Objective
from .safety import SimulationSafetyFilter
from .planner import GridPlanner, PlanningError


def angle(value):
    return atan2(sin(value), cos(value))


def integrate(state, command, dt):
    if not isfinite(dt) or dt <= 0 or not all(isfinite(v) for v in (command.v, command.omega)):
        raise ValueError("integration requires finite commands and positive finite dt")
    yaw = state.heading + command.omega * dt
    if abs(command.omega) < 1e-10:
        x, y = state.x + command.v * dt * cos(state.heading), state.y + command.v * dt * sin(state.heading)
    else:
        radius = command.v / command.omega
        x = state.x + radius * (sin(yaw) - sin(state.heading))
        y = state.y - radius * (cos(yaw) - cos(state.heading))
    return RobotState(x, y, angle(yaw), command.v, command.omega)


class Simulator:
    def __init__(self, scenario, weights=None, mode="debug"):
        if (scenario.data["simulation"]["fidelity"], scenario.data["simulation"]["backend"]) != ("2d", "lightweight"):
            raise ValueError("Simulator requires the lightweight 2d backend; Gazebo is executed through ROS 2")
        if scenario.data["trial"]["control_condition"] != "AUTO":
            raise ValueError("2D v0.1 executes AUTO only; semantic/manual/blend conditions are metadata contracts for future adapters")
        if mode not in ("debug", "evaluation", "trial"):
            raise ValueError("mode must be debug, evaluation, or trial")
        self.mode = mode
        self._scenario = scenario
        self._information = deepcopy(scenario.information)
        self.robot_knowledge = self._information.robot
        self._human_knowledge = self._information.human
        self.shared_planning = self._information.shared
        self.profile = scenario.robot_profile
        self.config = {"grid_resolution": 0.25, "integration_step": 0.1,
                       "goal_tolerance": 0.04, "heading_tolerance": 0.03,
                       **scenario.data["simulation"].get("backend_config", {})}
        self.state = scenario.initial_state
        if weights is not None:
            self.shared_planning.robot_objective_weights.update(weights)
        self.initial_autonomous_weights = deepcopy(self.shared_planning.robot_objective_weights)
        self._safety = SimulationSafetyFilter(self._information.world, self.profile.footprint_radius)
        self.time_s = 0.0
        self.complete = False
        self.closed = False
        self.logger = None
        self.safety_override_active = False
        self.autonomous_command = PlanarCommand()
        self.executed_command = PlanarCommand()
        self.human_command = PlanarCommand()
        self._motion_until = 0.0
        self._queued_motion = PlanarCommand()
        self._motion_replan_pending = False
        self._motion_before = None
        self._injected_command_pending = False
        self.debug_interventions = False
        self.planning_error = None
        self.current_plan = self.replan()
        self.initial_autonomous_plan = self.autonomous_plan
        from .contributions import DebugContributionInterface
        self.debug = DebugContributionInterface(self)

    @property
    def scenario(self):
        self._require_evaluator()
        return self._scenario

    @property
    def scenario_id(self):
        return self._scenario.id

    @property
    def environment(self):
        """Legacy evaluator-only initial snapshot; never passed to a planner."""
        self._require_evaluator()
        return self._scenario.environment

    def _require_evaluator(self):
        if self.mode == "trial":
            raise PermissionError("ground truth and comparative information require debug/evaluation mode")

    def inspect(self, owner):
        if owner in ("ground_truth", "difference"):
            self._require_evaluator()
        if owner == "ground_truth":
            return deepcopy(self._information.world)
        if owner == "robot":
            return deepcopy(self.robot_knowledge)
        if owner == "human":
            return deepcopy(self._human_knowledge)
        if owner == "difference":
            return deepcopy((self.robot_knowledge, self._human_knowledge))
        if owner == "shared":
            return deepcopy(self.shared_planning)
        raise ValueError(f"unknown information view '{owner}'")

    def _information_snapshot(self):
        return self._information.snapshot()

    @property
    def candidate_goals(self):
        return self._scenario.goals

    @property
    def assumed_goal(self):
        return next(g for g in self.candidate_goals if g.id == self.shared_planning.assumed_goal_id)

    @property
    def environmental_confidence(self):
        return self.robot_knowledge.at("environmental_confidence", self.state.x, self.state.y)

    @property
    def robot_planning_view(self):
        return self.robot_knowledge.planning_view()

    def start_logging(self, root="runs", git_commit=None):
        if self.logger or self.closed or self.time_s:
            raise ValueError("logging must start once, before stepping")
        self.logger = RunLogger(root, self._scenario, self.objective, self.current_plan, git_commit, self.config)
        self.logger.manifest.update(information_schema_version=1, run_mode=self.mode,
                                    information_state=self._information_snapshot(),
                                    initial_autonomous_weights=self.initial_autonomous_weights,
                                    autonomous_route=route_record(self.autonomous_plan),
                                    debug_interventions_applied=self.debug_interventions)
        self.logger.flush_manifest()
        self.logger.telemetry(0, self.state, PlanarCommand(), PlanarCommand(), self.environmental_confidence,
                              self.assumed_goal.id, self.current_plan.id)
        return self.logger.path

    def replan(self, weights=None):
        if self.closed:
            raise ValueError("simulator is closed")
        if self.mode == "trial" and weights is not None:
            raise PermissionError("runtime debug weight editing is disabled in trial mode")
        before = dict(self.shared_planning.robot_objective_weights)
        try:
            if weights is not None:
                self.shared_planning.robot_objective_weights = {**before, **weights}
            view = self.robot_knowledge.planning_view()
            config = self._scenario.data
            autonomous_objective, effective = self._objectives(view)
            planner = GridPlanner(view, self.profile.footprint_radius, self.config["grid_resolution"], config["seed"])
            start = (self.state.x, self.state.y)
            robot_goal = next(g for g in self.candidate_goals if g.id == self.shared_planning.robot_assumed_goal_id)
            autonomous_error = None
            try:
                autonomous_plan = planner.plan(start, robot_goal, autonomous_objective)
            except PlanningError as exc:
                autonomous_error = exc
                autonomous_plan = Plan("unavailable", robot_goal.id, (start,), 0, {}, ())
            constraints = [m.polygon for m in self.shared_planning.modifications if m.kind == "constraint"]
            if constraints:
                planner = GridPlanner(view.constrained(constraints), self.profile.footprint_radius,
                                      self.config["grid_resolution"], config["seed"])
            if not self.shared_planning.modifications and effective.weights == autonomous_objective.weights and self.assumed_goal == robot_goal:
                if autonomous_error:
                    raise autonomous_error
                plan = autonomous_plan
            else:
                plan = planner.plan(start, self.assumed_goal, effective)
        except ValueError:
            self.shared_planning.robot_objective_weights = before
            raise
        self.objective, self.autonomous_objective = effective, autonomous_objective
        self.planner, self.autonomous_plan = planner, autonomous_plan
        self.shared_planning.active_plan = plan
        self.shared_planning.autonomous_plan = autonomous_plan
        self.current_plan, self._waypoint = plan, 1
        self.planning_error = None
        self.complete = False
        if self.logger:
            if before != self.shared_planning.robot_objective_weights:
                self.logger.event(self.time_s, "PLAN_COST_UPDATED", objective_weights_before=before,
                                  objective_weights_after=self.objective.weights)
            self.logger.event(self.time_s, "GLOBAL_REPLAN", selected_route=route_record(plan),
                              objective_weights_after=self.objective.weights)
            self.logger.manifest.update(selected_route=route_record(plan),
                                        final_objective_feature_weights=dict(self.objective.weights))
            self.logger.flush_manifest()
        return plan

    def _objectives(self, view):
        config = self._scenario.data
        args = (config["objective"]["feature_set"], self.shared_planning.robot_objective_weights,
                view.fields, config["environment"]["profile"], config["task"]["profile"])
        return (Objective(*args), Objective(args[0], self.shared_planning.effective_weights, *args[2:],
                                           modifications=self.shared_planning.modifications))

    def _controller(self):
        if self.planning_error:
            return PlanarCommand()
        points = self.current_plan.points
        tolerance = min(self.config["goal_tolerance"], self.config["grid_resolution"] / 10)
        while self._waypoint < len(points):
            x, y = points[self._waypoint]
            distance = hypot(x - self.state.x, y - self.state.y)
            if distance <= tolerance:
                self._waypoint += 1
                continue
            error = angle(atan2(y - self.state.y, x - self.state.x) - self.state.heading)
            if abs(error) > self.config["heading_tolerance"]:
                return PlanarCommand(0, max(-self.profile.max_angular_rps, min(self.profile.max_angular_rps,
                                               error / self.config["integration_step"])))
            return PlanarCommand(min(self.profile.max_linear_mps, distance / self.config["integration_step"]), 0)
        error = angle(self.assumed_goal.pose[2] - self.state.heading)
        if abs(error) > self.config["heading_tolerance"]:
            return PlanarCommand(0, max(-self.profile.max_angular_rps, min(self.profile.max_angular_rps,
                                           error / self.config["integration_step"])))
        return PlanarCommand()

    def step(self, command=None):
        if self.closed:
            raise ValueError("simulator is closed")
        if self.mode == "trial" and command is not None:
            raise PermissionError("unregistered command injection is disabled in AUTO trial mode")
        expired = [m for m in self.shared_planning.modifications if m.expires_at_s is not None and m.expires_at_s <= self.time_s]
        if expired:
            before = self.debug._planning_snapshot()
            self.shared_planning.modifications = [m for m in self.shared_planning.modifications if m not in expired]
            self._replan_after_information("temporary corrective field expired")
            self._record_information("CORRECTIVE_FIELD_EXPIRED", "temporary corrective field expired", debug_contribution=False,
                                     ids=[m.id for m in expired], planning_before=before, planning_after=self.debug._planning_snapshot())
        if self._motion_replan_pending and self.time_s >= self._motion_until:
            self._motion_replan_pending = False
            self._replan_after_information("motion correction ended")
            self._record_information("GLOBAL_REPLAN", "motion correction ended", planning_before=self._motion_before,
                                     planning_after=self.debug._planning_snapshot())
        if command is None and self._injected_command_pending:
            before = self.debug._planning_snapshot()
            self._injected_command_pending = False
            self._replan_after_information("adapter command injection ended")
            self._record_information("GLOBAL_REPLAN", "adapter command injection ended", planning_before=before,
                                     planning_after=self.debug._planning_snapshot())
        if self.complete:
            return self.state
        self.autonomous_command = self._controller()
        self.human_command = (self._queued_motion if self.time_s < self._motion_until else PlanarCommand()) if command is None else command
        requested = self.human_command if command is not None or self.time_s < self._motion_until else self.autonomous_command
        if not all(isfinite(v) for v in (requested.v, requested.omega)):
            raise ValueError("commands must be finite")
        human_active = command is not None or self.time_s < self._motion_until
        if command is not None:
            self._injected_command_pending = True
            self.debug_interventions = True
            self.shared_planning.correction_interpretation = {
                "correction_type": "UNKNOWN", "interpretation_source": "DEBUG_ADAPTER_COMMAND",
                "timestamp_s": self.time_s, "reason": "direct stepping API command injection"}
            if self.logger:
                self.logger.event(self.time_s, "DEBUG_COMMAND_INJECTED", reason="direct stepping API command injection",
                                  requested_command={"v": command.v, "omega": command.omega}, inferred_label="UNKNOWN")
                self.logger.manifest["debug_interventions_applied"] = True
        requested = PlanarCommand(max(-self.profile.max_linear_mps, min(self.profile.max_linear_mps, requested.v)),
                                  max(-self.profile.max_angular_rps, min(self.profile.max_angular_rps, requested.omega)))
        dt = self.config["integration_step"]
        blocked = self._safety.blocks(self.state, requested, dt, integrate,
                                     [m.polygon for m in self.shared_planning.modifications if m.kind == "constraint"])
        self.executed_command = PlanarCommand() if blocked else requested
        previous_override = self.safety_override_active
        self.safety_override_active = blocked
        self.state = integrate(self.state, self.executed_command, dt)
        self.time_s = round(self.time_s + dt, 10)
        gx, gy, heading = self.assumed_goal.pose
        self.complete = (hypot(self.state.x - gx, self.state.y - gy) <= self.config["goal_tolerance"] and
                         abs(angle(self.state.heading - heading)) <= self.config["heading_tolerance"])
        if self.complete:
            self.state = RobotState(self.state.x, self.state.y, self.state.heading)
            self.executed_command = PlanarCommand()
        if self.logger:
            if blocked and not previous_override:
                self.logger.event(self.time_s, "SAFETY_OVERRIDE", reason="physical_collision_or_bounds")
            self.logger.telemetry(self.time_s, self.state, self.autonomous_command, self.executed_command,
                                  self.environmental_confidence, self.assumed_goal.id, self.current_plan.id,
                                  human=self.human_command, human_active=human_active)
            if self.complete:
                self.logger.event(self.time_s, "TASK_COMPLETE", robot_assumed_goal=self.assumed_goal.id)
        return self.state

    def _replan_after_information(self, reason):
        """A report may leave no feasible route; stop rather than execute a stale path."""
        try:
            self.replan()
        except ValueError as exc:
            self.planning_error = str(exc)
            view = self.robot_planning_view
            self.autonomous_objective, self.objective = self._objectives(view)
            self.planner = GridPlanner(view, self.profile.footprint_radius, self.config["grid_resolution"], self._scenario.data["seed"])
            robot_goal = next(g for g in self.candidate_goals if g.id == self.shared_planning.robot_assumed_goal_id)
            try:
                self.autonomous_plan = self.planner.plan((self.state.x, self.state.y), robot_goal, self.autonomous_objective)
            except PlanningError:
                self.autonomous_plan = Plan("unavailable", robot_goal.id, ((self.state.x, self.state.y),), 0, {}, ())
            self.shared_planning.autonomous_plan = self.autonomous_plan
            self.current_plan = Plan("unavailable", self.assumed_goal.id, ((self.state.x, self.state.y),), 0, {}, ())
            self.shared_planning.active_plan = self.current_plan
            self._waypoint = 1
            if self.logger:
                self.logger.event(self.time_s, "GLOBAL_REPLAN", reason=reason, planning_error=self.planning_error)

    def _record_information(self, event_type, reason, debug_contribution=True, **values):
        self.debug_interventions |= debug_contribution
        if self.logger:
            self.logger.event(self.time_s, event_type, reason=reason, operator_context=self.shared_planning.operator_context,
                              robot_assumed_goal=self.assumed_goal.id, authority_state=self.shared_planning.authority_state,
                              information_state=self._information_snapshot(), **values)
            self.logger.manifest.update(final_information_state=self._information_snapshot(),
                                        selected_route=route_record(self.current_plan),
                                        debug_interventions_applied=self.debug_interventions)
            self.logger.flush_manifest()

    def close(self, status=None):
        if self.logger:
            self.logger.manifest.update(final_information_state=self._information_snapshot(),
                                        debug_interventions_applied=self.debug_interventions)
            self.logger.close(status or ("complete" if self.complete else "stopped"), self.time_s)
        self.closed = True

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, traceback):
        self.close("error" if exc_type else None)
