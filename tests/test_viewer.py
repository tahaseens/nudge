"""Exercise the real Tk controls and canvas model without screenshot tooling."""

from pathlib import Path

import pytest

from nudge_core import load_scenario
from nudge_2d import Simulator


@pytest.mark.parametrize('filename,initial_region,alternate_region', [
    ('usar_site_route_choice_01', 'route_a_known', 'route_b_uncertain'),
    ('silt_crossing_route_choice_01', 'route_b_uncertain_surface', 'route_a_soft_ground'),
])
def test_tk_viewer_weight_replan_layers_and_step(filename, initial_region, alternate_region):
    tk = pytest.importorskip("tkinter")
    try:
        probe = tk.Tk()
        probe.withdraw()
        probe.destroy()
    except tk.TclError:
        pytest.skip("Tk display unavailable; headless API remains tested separately")
    from nudge_2d.visualization import DebugView
    root = Path(__file__).resolve().parents[1]
    scenario = load_scenario(root / f"scenarios/{filename}.yaml")
    sim = Simulator(scenario)
    view = DebugView(sim)
    try:
        view.root.withdraw()
        view.root.update()
        assert view.canvas.find_all()
        assert initial_region in sim.current_plan.region_ids
        for name, value in scenario.data['metadata']['alternate_weights'].items():
            view.weights[name].set(str(value))
        view.replan()
        assert alternate_region in sim.current_plan.region_ids
        for name in ("risk", "traversability", "environmental_confidence", "nudge_cost", "none"):
            view.layer.set(name)
            view.draw_world()
            assert view.canvas.find_withtag("robot")
        view.occupancy.set(False)
        view.draw_world()
        view.step()
        assert sim.time_s > 0
        assert "AUTONOMOUS" in view.status.get()
        assert "unimplemented" in view.detail.get()
    finally:
        view.close()


@pytest.mark.parametrize('mode', ['debug', 'trial'])
def test_information_views_and_debug_contribution_panel(mode):
    tk = pytest.importorskip('tkinter')
    try:
        probe = tk.Tk()
        probe.withdraw()
        probe.destroy()
    except tk.TclError:
        pytest.skip('Tk display unavailable')
    from nudge_2d.visualization import DebugView
    root = Path(__file__).resolve().parents[1]
    sim = Simulator(load_scenario(root/'scenarios/usar_site_information_01.yaml'), mode=mode)
    view = DebugView(sim)
    try:
        view.root.withdraw()
        view.root.update()
        if mode == 'trial':
            assert view.panel is None
            view.view_source.set('ground_truth')
            with pytest.raises(PermissionError):
                view.draw_world()
        else:
            assert view.panel is not None
            view.panel.communicate.set(False)
            view.panel.annotate()
            assert sim.inspect('human').annotations
            assert not sim.robot_knowledge.annotations
            view.panel.add_preference()
            assert sim.shared_planning.modifications
            for source in ('robot','human','shared','ground_truth','difference'):
                view.view_source.set(source)
                view.layer_toggles['risk'].set(True)
                view.path_toggles['corrective'].set(True)
                view.draw_world()
                assert source in view.source_status.get()
                assert view.canvas.find_withtag('robot')
    finally:
        view.close()
