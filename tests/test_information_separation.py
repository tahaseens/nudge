from copy import deepcopy
from dataclasses import asdict, fields
import csv
import json
from pathlib import Path

from jsonschema import Draft202012Validator
import pytest

from nudge_core import Scenario, ScenarioError, load_scenario
from nudge_core.contracts import PlanarCommand
from nudge_core.information import CONDITIONS, RobotPlanningView
from nudge_2d import Simulator
from nudge_2d.planner import GridPlanner


ROOT = Path(__file__).resolve().parents[1]
UPPER = ((3, 5), (9, 5), (9, 8), (3, 8))
LOWER = ((3, 0), (9, 0), (9, 2), (3, 2))


@pytest.fixture
def scenario():
    return load_scenario(ROOT / 'scenarios/usar_site_information_01.yaml')


def test_schema_v2_requires_independent_maps_and_valid_metadata(scenario):
    data = scenario.to_dict()
    del data['information']['human_knowledge']
    with pytest.raises(ScenarioError, match='human_knowledge'):
        Scenario.from_dict(data)
    data = scenario.to_dict()
    data['information']['robot_knowledge']['provenance']['confidence'] = 1.1
    with pytest.raises(ScenarioError, match='confidence'):
        Scenario.from_dict(data)
    data = scenario.to_dict()
    data['information']['human_knowledge']['obstacles'][0][0] = [-1, 0]
    with pytest.raises(ScenarioError, match='inside bounds'):
        Scenario.from_dict(data)


@pytest.mark.parametrize('profile', ['usar_site', 'silt_crossing'])
@pytest.mark.parametrize('condition', CONDITIONS)
def test_scenario_defined_conditions_are_reproducible(profile, condition):
    path = ROOT / f'scenarios/{profile}_information_01.yaml'
    a, b = load_scenario(path, condition), load_scenario(path, condition)
    assert a.information.condition == condition
    assert a.information.robot is not a.information.human
    with Simulator(a) as first, Simulator(b) as second:
        assert first.current_plan == second.current_plan
        assert [first.step() for _ in range(30)] == [second.step() for _ in range(30)]


def test_planner_cannot_receive_truth_or_private_evaluator_state(scenario):
    assert {f.name for f in fields(RobotPlanningView)} == {'geometry', 'fields', 'revision'}
    with pytest.raises(TypeError, match='only a RobotPlanningView'):
        GridPlanner(scenario.environment, .3)
    data = scenario.to_dict()
    # A private human report, different physical terrain, and hidden labels may
    # affect evaluation/safety, but must not alter the generated plan.
    data['information']['world_ground_truth']['regions'][0]['fields']['risk'] = .99
    data['information']['world_ground_truth']['obstacles'].append([[2, 1], [2.3, 1], [2.3, 7], [2, 7]])
    data['information']['human_knowledge']['regions'][0]['fields']['risk'] = .01
    data['information']['condition'] = 'human_only'
    data['task']['ground_truth_goal'] = 'goal_b'
    data['trial']['intended_correction'] = 'AUTHORITY'
    with Simulator(scenario) as original, Simulator(Scenario.from_dict(data)) as altered:
        assert original.current_plan == altered.current_plan
        assert not hasattr(original.planner, 'environment')
        assert not hasattr(original.objective, 'scenario')


def test_legacy_known_map_migration_uses_independent_copies():
    scenario = load_scenario(ROOT / 'scenarios/usar_site_route_choice_01.yaml')
    robot = scenario.information.robot
    scenario.information.human.fields.defaults['risk'] = .7
    assert robot.fields.defaults['risk'] == 0
    assert scenario.information.world.fields.defaults['risk'] == 0


def test_private_report_requires_explicit_communication_and_keeps_provenance(scenario):
    with Simulator(scenario) as sim:
        before = asdict(sim.robot_knowledge)
        truth, plan = sim.inspect('ground_truth'), sim.current_plan
        annotation_id = sim.debug.annotate('hazard', UPPER, {'risk': .95}, confidence=.2, communicate=False,
                                           reason='operator uncertain hazard report')
        assert asdict(sim.robot_knowledge) == before
        assert sim.current_plan == plan
        assert sim.inspect('human').at('risk', 6, 6) == .95
        sim.debug.communicate(annotation_id)
        assert sim.robot_knowledge.at('risk', 6, 6) == .95
        assert sim.inspect('ground_truth') == truth
        record = next(r for r in sim.robot_knowledge.records if r.scope == annotation_id and r.feature == 'risk')
        assert record.provenance.source == 'debug_human_report'
        assert record.provenance.confidence == .2
        assert record.provenance.timestamp_s == 0
        assert record.provenance.communicated_to == ('robot',)
        assert sim.shared_planning.communications[-1]['recipient'] == 'robot'
        assert sim.shared_planning.human_weight_overrides == {}
        assert sim.shared_planning.modifications == []


def test_robot_can_communicate_a_more_confident_estimate_to_human(scenario):
    with Simulator(scenario) as sim:
        annotation_id = sim.debug.annotate('traversability', LOWER, {'traversability': .3}, owner='robot',
                                           confidence=.9, communicate=False)
        assert sim.inspect('human').at('traversability', 6, 1) != .3
        plan = sim.current_plan
        sim.debug.communicate(annotation_id, sender='robot')
        assert sim.inspect('human').at('traversability', 6, 1) == .3
        assert sim.current_plan == plan


def test_implicit_input_changes_costs_without_becoming_an_observation(scenario):
    with Simulator(scenario) as sim:
        robot, human, truth = asdict(sim.robot_knowledge), asdict(sim.inspect('human')), sim.inspect('ground_truth')
        original_weights, original_path = dict(sim.autonomous_objective.weights), sim.autonomous_plan
        before = sim.current_plan
        sim.debug.implicit_correction(UPPER, magnitude=10)
        assert sim.current_plan.points != before.points
        assert sim.autonomous_plan == original_path
        assert sim.autonomous_objective.weights == original_weights
        assert asdict(sim.robot_knowledge) == robot
        assert asdict(sim.inspect('human')) == human
        assert sim.inspect('ground_truth') == truth
        assert sim.shared_planning.correction_interpretation['correction_type'] == 'UNKNOWN'
        assert any(name.startswith('corrective:') for name in sim.current_plan.cost_contributions)
        assert sum(sim.current_plan.cost_contributions.values()) == pytest.approx(sim.current_plan.cost)


def test_weights_and_constraints_do_not_mutate_robot_baseline_or_facts(scenario):
    with Simulator(scenario) as sim:
        knowledge = asdict(sim.robot_knowledge)
        baseline = dict(sim.autonomous_objective.weights)
        sim.debug.set_preferences({'risk': 0})
        assert sim.autonomous_objective.weights == baseline
        assert sim.objective.weights['risk'] == 0
        sim.debug.add_preference('constraint', UPPER, reason='operator requires lower route')
        assert 'route_b_uncertain' not in sim.current_plan.region_ids
        assert asdict(sim.robot_knowledge) == knowledge
        sim.debug.clear_preferences()
        assert sim.objective.weights == baseline
        assert sim.current_plan.points == sim.autonomous_plan.points


def test_invalid_preference_rolls_back_and_no_path_report_stops_autonomy(scenario):
    with Simulator(scenario) as sim:
        plan = sim.current_plan
        with pytest.raises(ValueError):
            sim.debug.set_preferences({'risk': -1})
        assert sim.shared_planning.human_weight_overrides == {}
        assert sim.current_plan == plan
        wall = ((4, 0), (8, 0), (8, 8), (4, 8))
        report = sim.debug.annotate('obstacle', wall)
        assert sim.planning_error
        state = sim.state
        assert sim.step().x == state.x
        sim.debug.remove_annotation(report, owner='robot')
        assert sim.planning_error is None


def test_replan_uses_current_state_and_temporary_fields_expire(scenario):
    with Simulator(scenario) as sim:
        for _ in range(20):
            sim.step()
        state = sim.state
        assert state != scenario.initial_state
        sim.debug.implicit_correction(UPPER, duration_s=.2)
        assert sim.current_plan.points[0] == (state.x, state.y)
        for _ in range(4):
            sim.step()
        assert sim.shared_planning.modifications == []
        assert sim.time_s > 2


def test_human_goal_changes_shared_goal_without_overwriting_robot_assumption(scenario):
    with Simulator(scenario) as sim:
        sim.debug.change_goal('goal_b')
        assert sim.assumed_goal.id == 'goal_b'
        assert sim.autonomous_plan.goal_id == 'goal_a'
        assert sim.shared_planning.robot_assumed_goal_id == 'goal_a'


def test_preferences_and_motion_cannot_override_physical_safety(scenario):
    data = scenario.to_dict()
    data['information']['world_ground_truth']['obstacles'].append([[2, 0], [2.2, 0], [2.2, 8], [2, 8]])
    with Simulator(Scenario.from_dict(data)) as sim:
        # Physical obstacle is absent from the robot and human maps.
        assert not sim.planner.robot_view.geometry.collides(2.1, 3)
        sim.debug.queue_motion(100, 0, duration_s=5)
        blocked = False
        for _ in range(40):
            sim.step()
            blocked |= sim.safety_override_active
            assert sim.state.v <= sim.profile.max_linear_mps
            assert not sim.inspect('ground_truth').geometry.collides(sim.state.x, sim.state.y, sim.profile.footprint_radius)
        assert blocked
        assert sim.state.x < 2


def test_trial_mode_denies_private_views_and_debug_input(scenario):
    with Simulator(scenario, mode='trial') as sim:
        for view in ('ground_truth', 'difference'):
            with pytest.raises(PermissionError):
                sim.inspect(view)
        with pytest.raises(PermissionError):
            _ = sim.scenario
        with pytest.raises(PermissionError):
            sim.debug.implicit_correction(UPPER)
        with pytest.raises(PermissionError):
            sim.debug.apply_presets()
        with pytest.raises(PermissionError):
            sim.step(PlanarCommand(.2, 0))
        with pytest.raises(PermissionError):
            sim.replan({'risk': 0})
        assert sim.inspect('human').owner == 'human'
        sim.step()


def test_logs_preserve_evaluator_information_and_before_after_costs(scenario, tmp_path):
    with Simulator(scenario) as sim:
        path = sim.start_logging(tmp_path)
        sim.debug.annotate('uncertainty', LOWER, {'environmental_confidence': .2}, communicate=False)
        sim.debug.implicit_correction(UPPER)
        sim.debug.request_authority('HUMAN_DOMINANT')
        assert sim.shared_planning.authority_state == 'AUTONOMOUS'
    manifest = json.loads((path / 'manifest.json').read_text())
    assert manifest['information_schema_version'] == 1
    assert {'world', 'robot', 'human', 'shared'} <= manifest['information_state'].keys()
    assert manifest['run_mode'] == 'debug' and manifest['debug_interventions_applied']
    events = [json.loads(line) for line in (path / 'events.jsonl').read_text().splitlines()]
    schema = Draft202012Validator(json.loads((ROOT/'ros2_ws/src/nudge_logging/schema/event.schema.json').read_text()))
    for event in events:
        schema.validate(event)
    correction = next(e for e in events if e['event_type'] == 'CORRECTION_CLASSIFIED')
    assert correction['planning_before']['route']['points'] != correction['planning_after']['route']['points']
    assert correction['planning_after']['selected_path_effective_cost_contributions']
    assert correction['operator_context'] == 'REMOTE'
    assert correction['inferred_label'] == 'UNKNOWN'
    assert all(e['reason'] for e in events if e['event_type'] == 'KNOWLEDGE_UPDATED')


def test_incorrect_correction_condition_is_evaluator_defined_and_opt_in():
    scenario = load_scenario(ROOT/'scenarios/usar_site_information_01.yaml', 'incorrect_correction')
    with Simulator(scenario) as sim:
        original = sim.current_plan
        assert sim.shared_planning.modifications == []
        sim.debug.apply_presets()
        assert sim.current_plan.points != original.points
        assert sim.current_plan.cost >= sim.autonomous_plan.cost


def test_motion_end_replans_from_resulting_pose_and_zero_command_is_logged(scenario, tmp_path):
    with Simulator(scenario) as sim:
        path = sim.start_logging(tmp_path)
        sim.debug.queue_motion(.3, 0, duration_s=.2)
        sim.step()
        sim.step()
        resulting_pose = (sim.state.x, sim.state.y)
        sim.step()
        assert sim.current_plan.points[0] == resulting_pose
        assert sim.initial_autonomous_plan.points[0] == (scenario.initial_state.x, scenario.initial_state.y)
        sim.debug.queue_motion(0, 0, duration_s=.1)
        sim.step()
    with (path/'telemetry.csv').open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    assert rows[-1]['human_input_active'] == 'True'
    assert float(rows[-1]['executed_linear']) == 0
    events = [json.loads(line) for line in (path/'events.jsonl').read_text().splitlines()]
    ended = next(e for e in events if e.get('reason') == 'motion correction ended' and 'planning_before' in e)
    assert ended['planning_after']['route']['points'][0] == list(resulting_pose)


def test_scenario_shared_goal_and_duplicate_modification_validation(scenario):
    data = scenario.to_dict()
    data['information']['shared_planning'] = {'assumed_goal_id':'goal_b', 'human_weight_overrides':{'risk':0}}
    with Simulator(Scenario.from_dict(data)) as sim:
        assert sim.current_plan.goal_id == 'goal_b'
        assert sim.autonomous_plan.goal_id == 'goal_a'
        assert sim.shared_planning.robot_objective_weights['risk'] == 6
    modification = {'id':'same-id','kind':'avoid','polygon':[list(p) for p in UPPER],'magnitude':1}
    data['information']['shared_planning']['modifications'] = [modification, deepcopy(modification)]
    with pytest.raises(ScenarioError, match='duplicate modification'):
        Scenario.from_dict(data)


def test_goal_correction_can_recover_when_original_goal_is_believed_blocked(scenario):
    with Simulator(scenario) as sim:
        sim.debug.annotate('obstacle', ((10.5, 2.5), (11.5, 2.5), (11.5, 3.5), (10.5, 3.5)))
        assert sim.planning_error
        assert sim.autonomous_plan.id == 'unavailable'
        sim.debug.change_goal('goal_b')
        assert sim.planning_error is None
        assert sim.current_plan.goal_id == 'goal_b'
        assert sim.autonomous_plan.id == 'unavailable'


def test_displayed_semantic_fields_match_the_planner_snapshot():
    scenario = load_scenario(ROOT/'scenarios/silt_crossing_information_01.yaml')
    with Simulator(scenario) as sim:
        sim.debug.annotate('semantic', LOWER, {'soft_ground': 0}, owner='robot', communicate=False)
        view = sim.robot_planning_view
        # Existing semantic object influences retain the documented max policy.
        assert sim.robot_knowledge.at('soft_ground', 6, 1) == view.fields.at('soft_ground', 6, 1)


def test_report_ids_cannot_overwrite_initial_feature_provenance(scenario):
    with Simulator(scenario) as sim:
        robot_before = asdict(sim.robot_knowledge)
        human_before = asdict(sim.inspect('human'))
        with pytest.raises(ValueError, match='feature scope'):
            sim.debug.annotate('hazard', LOWER, {'risk': .9}, annotation_id='route_a_known')
        assert asdict(sim.robot_knowledge) == robot_before
        assert asdict(sim.inspect('human')) == human_before
