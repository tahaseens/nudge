"""Additive run-manifest v2 writer using the existing Nudge log contract."""

import csv
from dataclasses import asdict
from datetime import datetime, timedelta, timezone
import json
from pathlib import Path
import re


# Keep names/order identical to nudge_logging/src/run_directory.cpp.
TELEMETRY_FIELDS = (
    "timestamp,pose_x,pose_y,pose_yaw,velocity_linear,velocity_angular,"
    "human_linear,human_angular,autonomy_linear,autonomy_angular,executed_linear,"
    "executed_angular,autonomy_confidence,correction_confidence,"
    "environmental_confidence,authority_state,robot_assumed_goal,active_plan_id,"
    "human_input_active"
).split(",")


def route_record(plan):
    return {"plan_id": plan.id, "goal_id": plan.goal_id, "points": plan.points,
            "cost": plan.cost, "feature_totals": plan.feature_totals, "region_ids": plan.region_ids,
            "cost_contributions": plan.cost_contributions}


class RunLogger:
    def __init__(self, root, scenario, objective, plan, git_commit=None, backend_config=None):
        self.started = datetime.now(timezone.utc)
        stamp = self.started.strftime("%Y%m%dT%H%M%S%fZ")
        component = re.sub(r"[^A-Za-z0-9_-]", "_", scenario.id)
        self.path = Path(root) / f"{stamp}_{component}"
        self.path.mkdir(parents=True, exist_ok=False)
        (self.path / "rosbag2").mkdir()  # Compatibility placeholder; never claim a bag was recorded.
        data = scenario.to_dict()
        trial, env, sim, obj = data["trial"], data["environment"], data["simulation"], data["objective"]
        data["objective"]["weights"] = dict(objective.weights)
        if backend_config is not None:
            data["simulation"]["backend_config"] = dict(backend_config)
        self.manifest = {
            "manifest_schema_version": 2, "run_id": self.path.name,
            "timestamp": self.started.isoformat(), "git_commit": git_commit,
            "scenario_id": scenario.id, "control_condition": trial["control_condition"],
            "operator_context": trial["operator_context"],
            "robot_assumed_goal": data["task"]["assumed_goal"],
            "ground_truth_goal": data["task"]["ground_truth_goal"],
            "intended_correction_type": trial["intended_correction"],
            "objective_weights": dict(objective.weights),
            "confidence_thresholds": trial.get("confidence_thresholds", {}),
            "controller_config": trial.get("controller_config", {}), "map_id": env["layout"],
            "environment_profile_id": env["profile"], "environment_layout_id": env["layout"],
            "robot_profile_id": data["robot"]["profile"], "task_profile_id": data["task"]["profile"],
            "payload_profile_id": data["payload"]["profile"],
            "simulation_fidelity": sim["fidelity"], "simulation_backend": sim["backend"],
            "physics_profile_id": sim["physics_profile"]["id"], "physics_profile": scenario.physics.to_dict(),
            "scenario_schema_version": data["schema_version"], "random_seed": data["seed"],
            "objective_feature_set": list(objective.feature_set),
            "objective_feature_weights": dict(objective.weights),
            "representation_version": obj["representation_version"],
            "resolved_scenario": data, "selected_route": route_record(plan),
            "robot_profile": asdict(scenario.robot_profile),
            "run_status": "running", "rosbag_recorded": False,
        }
        self.flush_manifest()
        self._telemetry = (self.path / "telemetry.csv").open("w", newline="", encoding="utf-8")
        self.writer = csv.DictWriter(self._telemetry, fieldnames=TELEMETRY_FIELDS)
        self.writer.writeheader()
        self._events = (self.path / "events.jsonl").open("w", encoding="utf-8")
        self.event(0, "GLOBAL_REPLAN", selected_route=route_record(plan), objective_weights_after=objective.weights)

    def flush_manifest(self):
        (self.path / "manifest.json").write_text(json.dumps(self.manifest, indent=2, allow_nan=False) + "\n", encoding="utf-8")

    def event(self, time_s, event_type, **values):
        record = {"timestamp": (self.started + timedelta(seconds=time_s)).isoformat(),
                  "event_schema_version": 2, "event_type": event_type, "simulation_time_s": time_s, **values}
        self._events.write(json.dumps(record, allow_nan=False) + "\n")
        self._events.flush()

    def telemetry(self, time_s, state, autonomous, executed, confidence, goal_id, plan_id, human=None, human_active=False):
        row = dict(zip(TELEMETRY_FIELDS, (
            round(time_s, 9), state.x, state.y, state.heading, state.v, state.omega,
            human.v if human else 0.0, human.omega if human else 0.0, autonomous.v, autonomous.omega, executed.v, executed.omega,
            None, None, confidence, "AUTONOMOUS", goal_id, plan_id, human_active,
        )))
        self.writer.writerow(row)
        self._telemetry.flush()

    def close(self, status, time_s):
        if self._telemetry.closed:
            return
        self.manifest.update(run_status=status, duration_s=time_s)
        self.flush_manifest()
        self._telemetry.close()
        self._events.close()
