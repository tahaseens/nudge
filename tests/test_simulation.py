from math import pi
from pathlib import Path

import pytest

from nudge_core import Scenario, load_scenario
from nudge_core.contracts import PlanarCommand, RobotState
from nudge_2d import Simulator
from nudge_2d.planner import PlanningError
from nudge_2d.simulator import integrate

ROOT = Path(__file__).resolve().parents[1]


def test_exact_straight_and_arc_kinematics():
    state = RobotState(0, 0, 0)
    assert integrate(state, PlanarCommand(1, 0), 2).x == pytest.approx(2)
    arc = integrate(state, PlanarCommand(1, 1), pi / 2)
    assert (arc.x, arc.y, arc.heading) == pytest.approx((1, 1, pi / 2))
    reverse = integrate(state, PlanarCommand(-1, 0), 1)
    assert reverse.x == -1
    with pytest.raises(ValueError):
        integrate(state, PlanarCommand(float("inf"), 0), 1)


def test_knowledge_weight_changes_route_without_changing_truth():
    scenario = load_scenario(ROOT / "scenarios/usar_site_route_choice_01.yaml")
    with Simulator(scenario) as sim:
        assert "route_a_known" in sim.current_plan.region_ids
        previous = sim.current_plan
        alternate = sim.replan({"knowledge": 0})
        assert "route_b_uncertain" in alternate.region_ids
        assert alternate.points != previous.points
        assert sim.scenario.assumed_goal.id == "goal_a"
        assert sim.environment is scenario.environment
        assert sim.current_plan.feature_totals["knowledge"] > previous.feature_totals["knowledge"]


def test_silt_crossing_weight_changes_route_using_the_same_planner():
    scenario = load_scenario(ROOT / "scenarios/silt_crossing_route_choice_01.yaml")
    with Simulator(scenario) as sim:
        assert "route_b_uncertain_surface" in sim.current_plan.region_ids
        assert "route_a_soft_ground" in sim.replan({"knowledge": 8}).region_ids


@pytest.mark.parametrize("filename", ["usar_site_route_choice_01", "silt_crossing_route_choice_01"])
def test_headless_reaches_assumed_goal_collision_free(filename):
    with Simulator(load_scenario(ROOT / f"scenarios/{filename}.yaml")) as sim:
        for _ in range(5000):
            state = sim.step()
            assert not sim.environment.truth.collides(state.x, state.y, sim.profile.footprint_radius)
            assert not sim.safety_override_active
            if sim.complete:
                break
        assert sim.complete
        assert state.x == pytest.approx(sim.scenario.assumed_goal.pose[0], abs=0.04)
        assert state.y == pytest.approx(sim.scenario.assumed_goal.pose[1], abs=0.04)
        assert abs(state.heading) < 0.03
        assert state.v == 0


@pytest.mark.parametrize('filename', ['usar_site_route_choice_01', 'silt_crossing_route_choice_01'])
def test_seeded_repeated_execution_is_identical(filename):
    scenario = load_scenario(ROOT / f"scenarios/{filename}.yaml")
    traces = []
    for _ in range(2):
        with Simulator(scenario) as sim:
            traces.append((sim.current_plan, [sim.step() for _ in range(100)]))
    assert traces[0] == traces[1]


def test_limits_collision_filter_and_invalid_replan():
    with Simulator(load_scenario(ROOT / "scenarios/usar_site_route_choice_01.yaml")) as sim:
        state = sim.step(PlanarCommand(100, 100))
        assert state.v <= sim.profile.max_linear_mps
        assert state.omega <= sim.profile.max_angular_rps
        sim.state = RobotState(3.69, 3, 0)
        state = sim.step(PlanarCommand(0.8, 0))
        assert state.x == 3.69
        assert sim.safety_override_active
        before = dict(sim.objective.weights)
        with pytest.raises(ValueError, match="nonnegative"):
            sim.replan({"knowledge": -1})
        assert sim.objective.weights == before


def test_no_route_has_clear_error():
    data = load_scenario(ROOT / "scenarios/usar_site_route_choice_01.yaml").to_dict()
    data["environment"]["obstacles"] = [[[4, 0], [8, 0], [8, 8], [4, 8]]]
    with pytest.raises(PlanningError, match="no route"):
        Simulator(Scenario.from_dict(data))


def test_straight_goal_arrival_stops():
    data = load_scenario(ROOT / "scenarios/usar_site_route_choice_01.yaml").to_dict()
    data["robot"]["initial_pose"] = [9, 3, 0]
    with Simulator(Scenario.from_dict(data)) as sim:
        for _ in range(100):
            sim.step()
            if sim.complete:
                break
        assert sim.complete
        assert sim.state.v == sim.state.omega == 0
        assert sim.executed_command == PlanarCommand()
