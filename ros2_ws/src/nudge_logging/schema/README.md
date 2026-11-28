# Run schema

Each run has this shape:

```text
runs/<timestamp>_<scenario_id>/
├── manifest.json
├── telemetry.csv
├── events.jsonl
└── rosbag2/
```

`manifest.schema.json` validates static run context. Each line of `events.jsonl`
is independently validated by `event.schema.json`. The CSV header created by
`RunDirectory` covers the telemetry fields in the v0.1 specification.

Legacy manifests without a version retain their original required fields.
`manifest_schema_version: 2` adds required profile IDs, fidelity/backend/physics,
scenario version, seed, active feature set/weights, and representation version.
The ROS-free writer in `nudge_core.run_logging` preserves every original key and
the exact CSV column order. It stores the resolved initial scenario, initial
weights, selected route/feature totals, final weights after replanning, and run
status. Replans and weight changes use the existing event types. Missing
autonomy/correction estimates are empty CSV values, not fabricated confidence.
The `rosbag2/` directory is empty in 2D and `rosbag_recorded` is false.

`objective_weights` and `objective_feature_weights` describe the initial run;
`final_objective_feature_weights` and the ordered events describe later edits.
Telemetry time is deterministic elapsed simulation seconds. Event timestamps
are UTC run-start plus simulation time. Wall-clock start and run IDs differ
between otherwise reproducible runs. `git_commit` may be supplied by the caller;
it remains null when provenance is unavailable.

The optional `information_schema_version: 1` extension records initial/final
world, robot, human, and shared planning snapshots, feature provenance,
communications, actual authority, correction interpretation, baseline weights
and route, and whether debug interventions were applied. This extension leaves
the previous manifest fields and telemetry header intact. Human commands use
the existing columns; C_A/C_C remain unavailable.

Event schema version 2 adds knowledge-update, communication, corrective-field
expiration, command-injection, rejected-debug-contribution, and authority-request events. Before/
after records include routes and individual weighted objective/corrective-cost
contributions. Reasons, provenance confidence, simulation timestamps, operator
context, and communication recipients are retained. Requests do not claim an
authority transition when the existing C++ FSM has not applied one.

These are evaluator logs and intentionally contain private human estimates and
world truth. Trial-mode viewer restrictions do not encrypt or protect these
files from OS-level access. Historical unversioned manifests/events remain valid.
