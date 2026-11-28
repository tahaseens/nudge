import csv
import json
from pathlib import Path
from types import SimpleNamespace as NS

from jsonschema import Draft202012Validator
from jsonschema.exceptions import ValidationError
import pytest

from nudge_core import load_scenario
from nudge_core.contracts import PlanarCommand
from nudge_core.ros_adapter import command_from_twist, command_to_twist, goal_to_pose_stamped, state_from_odometry
from nudge_core.run_logging import TELEMETRY_FIELDS
from nudge_2d import Simulator

ROOT = Path(__file__).resolve().parents[1]
SCHEMAS = ROOT / "ros2_ws/src/nudge_logging/schema"


def test_run_log_preserves_old_fields_and_records_new_provenance(tmp_path):
    scenario = load_scenario(ROOT / "scenarios/usar_site_route_choice_01.yaml")
    with Simulator(scenario) as sim:
        path = sim.start_logging(tmp_path, "test-revision")
        sim.replan({"knowledge": 0})
        for _ in range(5000):
            sim.step()
            if sim.complete:
                break
        assert sim.complete
    manifest = json.loads((path / "manifest.json").read_text())
    schema = json.loads((SCHEMAS / "manifest.schema.json").read_text())
    Draft202012Validator(schema).validate(manifest)
    assert all(key in manifest for key in schema["required"])
    assert manifest["manifest_schema_version"] == 2
    assert manifest["random_seed"] == 42
    assert manifest["environment_profile_id"] == "usar_site"
    assert manifest["physics_profile_id"] == "kinematic_default"
    assert manifest["run_status"] == "complete"
    assert manifest["objective_feature_weights"]["knowledge"] == 8
    assert manifest["final_objective_feature_weights"]["knowledge"] == 0
    assert "route_b_uncertain" in manifest["selected_route"]["region_ids"]
    assert manifest["git_commit"] == "test-revision"
    assert manifest["resolved_scenario"]["simulation"]["backend_config"]["heading_tolerance"] == 0.03
    assert manifest["robot_profile"]["embodiment"] == "differential_drive"
    assert (path / "rosbag2").is_dir()
    events = [json.loads(line) for line in (path / "events.jsonl").read_text().splitlines()]
    event_schema = Draft202012Validator(json.loads((SCHEMAS / "event.schema.json").read_text()))
    for record in events:
        event_schema.validate(record)
    assert {"PLAN_COST_UPDATED", "GLOBAL_REPLAN", "TASK_COMPLETE"} <= {e["event_type"] for e in events}
    with (path / "telemetry.csv").open(newline="") as stream:
        reader = csv.DictReader(stream)
        assert reader.fieldnames == TELEMETRY_FIELDS
        rows = list(reader)
    assert rows[-1]["autonomy_confidence"] == ""
    assert rows[-1]["correction_confidence"] == ""
    assert rows[-1]["authority_state"] == "AUTONOMOUS"
    assert float(rows[-1]["environmental_confidence"]) >= 0


def test_legacy_manifests_remain_valid():
    schema = json.loads((SCHEMAS / "manifest.schema.json").read_text())
    fields = {
        "run_id", "timestamp", "git_commit", "scenario_id", "control_condition",
        "operator_context", "robot_assumed_goal", "ground_truth_goal",
        "intended_correction_type", "objective_weights", "confidence_thresholds",
        "controller_config", "map_id",
    }
    assert set(schema["required"]) == fields
    legacy = {key: None for key in fields}
    Draft202012Validator(schema).validate(legacy)
    with pytest.raises(ValidationError):
        Draft202012Validator(schema).validate({**legacy, "manifest_schema_version": 2})


@pytest.mark.parametrize('filename', ['usar_site_route_choice_01', 'silt_crossing_route_choice_01'])
def test_both_domains_log_their_distinct_profiles(tmp_path, filename):
    scenario = load_scenario(ROOT / f'scenarios/{filename}.yaml')
    with Simulator(scenario) as sim:
        path = sim.start_logging(tmp_path)
    manifest = json.loads((path / 'manifest.json').read_text())
    Draft202012Validator(json.loads((SCHEMAS / 'manifest.schema.json').read_text())).validate(manifest)
    assert manifest['environment_profile_id'] == scenario.data['environment']['profile']
    assert manifest['task_profile_id'] == scenario.data['task']['profile']
    assert manifest['objective_feature_set'] == scenario.data['objective']['feature_set']


def test_ros_planar_conversions_without_ros_runtime():
    def vector():
        return NS(x=99, y=99, z=99)
    twist = NS(linear=vector(), angular=vector())
    command = PlanarCommand(0.3, -0.4)
    assert command_from_twist(command_to_twist(command, twist)) == command
    assert twist.linear.y == twist.angular.x == 0
    pose = NS(position=vector(), orientation=NS(x=0, y=0, z=0, w=1))
    stamped = NS(header=NS(frame_id=""), pose=pose)
    goal = load_scenario(ROOT / "scenarios/usar_site_route_choice_01.yaml").assumed_goal
    goal_to_pose_stamped(goal, stamped)
    odom = NS(pose=NS(pose=pose), twist=NS(twist=twist))
    state = state_from_odometry(odom)
    assert (state.x, state.y, state.heading, state.v, state.omega) == (11, 3, 0, 0.3, -0.4)
    assert stamped.header.frame_id == "map"
