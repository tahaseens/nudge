from copy import deepcopy
import json
from pathlib import Path

import pytest

from nudge_core import Scenario, ScenarioError, load_scenario
from nudge_core.profiles import PhysicsProfile
from nudge_2d import Simulator

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def data():
    return load_scenario(ROOT / "scenarios/usar_site_route_choice_01.yaml").to_dict()


def test_json_yaml_and_versioning(data, tmp_path):
    path = tmp_path / "scenario.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    assert load_scenario(path).to_dict() == data
    data["schema_version"] = 3
    with pytest.raises(ScenarioError, match="schema_version"):
        Scenario.from_dict(data)


@pytest.mark.parametrize("mutate,match", [
    (lambda d: d["robot"].update(profile="franka"), "robot.profile: unknown"),
    (lambda d: d["environment"].update(profile="kitchen"), "environment.profile: unknown"),
    (lambda d: d["task"].update(profile="coffee_transport"), "task.profile: unknown"),
    (lambda d: d["task"].update(profile="terrain_survey"), "incompatible"),
    (lambda d: d["payload"].update(profile="coffee"), "payload.profile: unknown"),
    (lambda d: d["task"].update(assumed_goal="missing"), "reference a candidate"),
    (lambda d: d["environment"]["regions"][0]["fields"].update(environmental_confidence=1.1), "environmental_confidence"),
    (lambda d: d["objective"]["weights"].update(distance=-1), "weights.distance"),
    (lambda d: d["objective"]["weights"].update(distance=float("nan")), "finite"),
    (lambda d: d["objective"]["weights"].update(riks=1), "exactly the active"),
    (lambda d: d["objective"]["feature_set"].append("learned"), "unknown feature"),
    (lambda d: d["simulation"]["physics_profile"]["properties"].update(friction_coefficient=0.7), "unsupported by"),
    (lambda d: d["simulation"].update(backend="steel"), "unsupported"),
    (lambda d: d["robot"].update(initial_pose=[5, 3, 0]), "colliding"),
    (lambda d: d["environment"].update(bounds=[0, 0, 0, 8]), "positive area"),
    (lambda d: d.pop("goals"), "required property"),
    (lambda d: d.update(typo=1), "Additional properties"),
    (lambda d: d["goals"].append(deepcopy(d["goals"][0])), "duplicate"),
])
def test_invalid_scenarios_fail_with_actionable_paths(data, mutate, match):
    mutate(data)
    with pytest.raises(ScenarioError, match=match):
        Scenario.from_dict(data)


def test_physics_round_trip_and_gazebo_boundary(data):
    scenario = Scenario.from_dict(data)
    assert PhysicsProfile(**scenario.physics.to_dict()) == scenario.physics
    data["simulation"] = {"fidelity": "3d", "backend": "gazebo", "physics_profile": {
        "id": "gazebo_harmonic_default", "properties": {}}}
    gazebo = Scenario.from_dict(data)
    assert gazebo.objective().weights == scenario.objective().weights
    with pytest.raises(ValueError, match="executed through ROS"):
        Simulator(gazebo)


def test_environment_switching_semantics_and_distractors():
    usar = load_scenario(ROOT / "scenarios/usar_site_route_choice_01.yaml")
    silt = load_scenario(ROOT / "scenarios/silt_crossing_route_choice_01.yaml")
    assert usar.robot_profile == silt.robot_profile
    assert usar.data["task"]["profile"] != silt.data["task"]["profile"]
    objects = {o.id: o for o in silt.environment.robot_fields.objects}
    assert objects["soft_silt_patch"].feature_values() == {"soft_ground": 1.0, "standing_water": 1.0}
    assert objects["surface_water"].feature_values() == {"standing_water": 1.0}
    assert objects["survey_marker_distractor"].feature_values() == {}
    assert silt.environment.robot_fields.at("soft_ground", 6, 1) == 1
    assert silt.environment.robot_fields.at("standing_water", 6, 6) == 1


def test_robot_knowledge_does_not_change_collision_truth(data):
    known = Scenario.from_dict(data)
    data["environment"]["regions"][1]["fields"]["environmental_confidence"] = 0.0
    unknown = Scenario.from_dict(data)
    assert known.environment.truth == unknown.environment.truth
    assert not unknown.environment.truth.collides(6, 6)
    assert unknown.environment.robot_fields.at("environmental_confidence", 6, 6) == 0
    assert unknown.environment.robot_fields.at("risk", 6, 6) == 0
    assert unknown.environment.robot_fields.at("traversability", 6, 6) == 0.95


def test_new_independent_field_and_region_override(data):
    data["environment"]["field_defaults"] = {"dust": 0.1, "risk": 0.0}
    data["environment"]["regions"][0]["fields"]["dust"] = 0.7
    scenario = Scenario.from_dict(data)
    assert scenario.environment.robot_fields.at("dust", 6, 1) == 0.7
    assert scenario.environment.robot_fields.at("dust", 1, 1) == 0.1
    assert scenario.environment.robot_fields.at("risk", 6, 1) == 0.5


def test_unimplemented_conditions_are_not_mislabeled_as_experiments(data):
    data["trial"]["control_condition"] = "NUDGE_IMPLICIT"
    with pytest.raises(ValueError, match="AUTO only"):
        Simulator(Scenario.from_dict(data))


def test_semantic_ground_truth_is_not_planner_input(data):
    from nudge_2d import Simulator
    original = Simulator(Scenario.from_dict(data)).current_plan
    data["trial"]["intended_correction"] = "GOAL"
    data["task"]["ground_truth_goal"] = "goal_b"
    with Simulator(Scenario.from_dict(data)) as sim:
        assert sim.current_plan == original


@pytest.mark.parametrize('profile', ['service_bay', 'cargo_yard'])
def test_reserved_environment_profiles_are_not_executable(data, profile):
    data['environment']['profile'] = profile
    with pytest.raises(ScenarioError, match='reserved for future expansion'):
        Scenario.from_dict(data)


@pytest.mark.parametrize('profile', ['equipment_delivery', 'fragile_transport'])
def test_reserved_tasks_are_not_executable(data, profile):
    data['task']['profile'] = profile
    with pytest.raises(ScenarioError, match='reserved for future expansion'):
        Scenario.from_dict(data)


def test_same_task_is_usable_across_the_two_domains():
    for filename in ('usar_site_route_choice_01', 'silt_crossing_route_choice_01'):
        data = load_scenario(ROOT / f'scenarios/{filename}.yaml').to_dict()
        data['task']['profile'] = 'reconnaissance'
        assert Scenario.from_dict(data).data['task']['profile'] == 'reconnaissance'


def test_control_grid_fixture_and_robot_task_compatibility(data, monkeypatch):
    from dataclasses import replace
    from nudge_core.profiles import ROBOTS
    data['environment']['profile'] = 'control_grid'
    data['task']['profile'] = 'point_navigation'
    with Simulator(Scenario.from_dict(data)) as sim:
        assert sim.current_plan.goal_id == 'goal_a'
    monkeypatch.setitem(ROBOTS, 'nudge_ugv', replace(ROBOTS['nudge_ugv'], embodiment='holonomic'))
    with pytest.raises(ScenarioError, match='incompatible'):
        Scenario.from_dict(data)


def test_configured_wheel_geometry_and_footprint(data):
    data['robot']['parameters'] = {'wheel_radius_m': 0.1, 'wheel_separation_m': 0.4, 'footprint_radius_m': 0.35}
    scenario = Scenario.from_dict(data)
    assert scenario.robot_profile.wheel_angular_rates(0.5, 1) == pytest.approx((3, 7))
    assert scenario.robot_profile.footprint_radius == 0.35
    assert Scenario.from_dict(scenario.to_dict()).robot_profile == scenario.robot_profile
    with Simulator(scenario) as sim:
        assert sim.planner.radius == 0.35
    data['robot']['parameters']['wheel_radius_m'] = 0
    with pytest.raises(ScenarioError, match='wheel_radius_m'):
        Scenario.from_dict(data)
