# Scenarios

Shared scenarios are YAML/JSON validated by
[`nudge_core/scenario.schema.json`](../nudge_core/scenario.schema.json) plus
profile, field, reference, geometry, and backend-capability checks.

Version 1 route-choice examples remain supported. Version 2 examples
`usar_site_information_01.yaml` and `silt_crossing_information_01.yaml` add
independent world, robot, human, and shared planning configurations. Each defines
six scenario-authored information conditions, selected with
`--information-condition`: `both_informed`, `robot_only`, `human_only`,
`both_uncertain`, `robot_inaccurate`, and `incorrect_correction`. A preset
correction is applied only with explicit `--apply-debug-preset` in debug or
evaluation mode. Condition and experimental labels never go to the planner.
See the [information-separation contract](../docs/architecture/information-separation.md)
for provenance, communications, schema details, and trial view restrictions.

- `usar_site_route_choice_01.yaml`: USAR Site, a shorter known/riskier corridor versus a longer
  uncertain corridor. Reduce the `knowledge` weight from 8 to 0 to change route.
- `silt_crossing_route_choice_01.yaml`: Silt Crossing, a known soft-ground route
  versus an uncertain firmer route. Increase `knowledge` from 0 to 8 to switch
  from the uncertain surface to the known route. Soft-ground and standing-water
  semantics, plus an irrelevant survey marker, use exactly the same UGV,
  planner, and simulator. No fluid dynamics are simulated.

The implemented environment IDs are `usar_site`, `silt_crossing`, and
`control_grid`. `service_bay` and `cargo_yard` are reserved and cannot run yet.
`reconnaissance` works in both main domains; `terrain_survey` is specific to
Silt Crossing; `point_navigation` supports all implemented domains. Future
`equipment_delivery` and `fragile_transport` tasks fail clearly until implemented.

The examples replace the earlier scenario filenames and domain/task names.
Existing manifest/event/CSV formats remain compatible; historical run files
and their profile identifiers are not rewritten.

Optional `robot.parameters` configure `wheel_radius_m`, `wheel_separation_m`,
and `footprint_radius_m`. Wheel geometry determines the wheel-rate conversion;
the planar simulator still integrates `(v, omega)` directly. The circular
footprint must enclose the nominal body and is used by planning and collision
checks. Effective parameters are stored in each run manifest.

See the root [Linux / Orin Nano commands](../README.md#launching-on-linux--jetson-orin-nano)
for desktop and headless use.

All weights are illustrative, not research thresholds. Seed 42 controls planner
tie breaking; no layout randomization or sensing is hidden in these files.
`trial.intended_correction` is ground-truth metadata only, never planner input.
Both runnable examples use AUTO; HRI control conditions are future interfaces.
Full schema semantics and limitations are documented in
[the architecture](../docs/architecture/multi-domain-simulation.md).
