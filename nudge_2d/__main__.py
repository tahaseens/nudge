"""CLI: explicit headless limits, optional live debug view, no ROS launch needed."""

import argparse
import json

from nudge_core import load_scenario
from .simulator import Simulator


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", help="Shared scenario YAML or JSON file")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--steps", type=int, default=5000, help="Maximum headless integration steps")
    parser.add_argument("--weight", action="append", default=[], metavar="FEATURE=VALUE")
    parser.add_argument("--runs-root", default="runs")
    parser.add_argument("--git-commit", default=None, help="Optional revision provenance, otherwise null")
    parser.add_argument("--plan-only", action="store_true", help="Log configuration and route without executing")
    parser.add_argument("--mode", choices=("debug", "evaluation", "trial"), default="debug")
    parser.add_argument("--information-condition", help="Select a scenario-defined information variant")
    parser.add_argument("--apply-debug-preset", action="store_true", help="Apply explicit scenario debug preferences; unavailable in trial mode")
    args = parser.parse_args(argv)
    try:
        if args.steps <= 0:
            raise ValueError("--steps must be positive")
        weights = dict((name, float(value)) for name, value in (item.split("=", 1) for item in args.weight))
        if args.mode == "trial" and args.apply_debug_preset:
            raise ValueError("debug presets cannot be applied in trial mode")
        with Simulator(load_scenario(args.scenario, args.information_condition), weights, mode=args.mode) as sim:
            run_path = sim.start_logging(args.runs_root, args.git_commit)
            if args.apply_debug_preset:
                sim.debug.apply_presets()
            if args.plan_only:
                sim.close("planned")
            elif args.headless:
                for _ in range(args.steps):
                    sim.step()
                    if sim.complete:
                        break
                sim.close("complete" if sim.complete else "step_limit")
            else:
                from .visualization import DebugView
                DebugView(sim).run()
            print(json.dumps({"run_directory": str(run_path.resolve()), "complete": sim.complete,
                              "plan_id": sim.current_plan.id, "cost": sim.current_plan.cost,
                              "route_regions": sim.current_plan.region_ids, "simulation_time_s": sim.time_s}))
            return 0 if args.plan_only or not args.headless or sim.complete else 2
    except (ValueError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
