# Information separation in the 2D adapter

## Ownership and planner boundary

The simulator owns a `WorldGroundTruth`, a `RobotKnowledge`, a `HumanKnowledge`,
and a `SharedPlanningState`. They contain independent copies, including when a
YAML author uses anchors. No live robot/human field dictionaries alias each
other or the world. Human knowledge is scenario-defined, with no inference from
operator characteristics or controller actions.

`GridPlanner` accepts only a `RobotPlanningView`: estimated occupancy geometry,
estimated scalar fields/semantic objects, and a knowledge revision. It does not
receive `Scenario`, `EnvironmentState`, world truth, human knowledge, evaluator
condition labels, intended correction labels, or the ground-truth goal.
`Objective` samples the same robot-only field snapshot. Explicit shared planning
constraints and corrective costs may affect the final route, without becoming
environmental observations. A separate autonomous route uses robot weights and
the original robot goal. The initial autonomous weights/path are also retained.

Truth is available to the simulation engine's physical collision guard and
privileged inspection/logging. This is a library/API boundary, not protection
against arbitrary Python introspection, modified code, or access to evaluator
files on the same operating system. Future ROS adapters must enforce the same
message boundary: observation/estimate messages to planning, truth topics only
to simulation and evaluation.

## Scenario versions and conditions

Version 1 remains loadable. Its historical known-map assumption is copied once
into independent robot and human estimates. The old confidence field stays an
estimate; world reference confidence is initialized separately. No ongoing
synchronization with truth occurs.

Version 2 requires an `information` section. `environment` still defines the
profile/layout and common bounds. `information.world_ground_truth`,
`robot_knowledge`, and `human_knowledge` each supply their own `obstacles`,
`regions`, and `objects` arrays, with optional `field_defaults`, `provenance`,
and per-feature provenance. Empty arrays mean no supplied observations, not a
request to copy the world map. Scalar defaults are risk=0, traversability=1,
and C_E=0 for unprovided knowledge; low-confidence placeholders are not obstacles.
Weights decide the cost of uncertainty. No rule hands control to a person.

```yaml
schema_version: 2
# Other required scenario fields remain as in the existing examples.
information:
  condition: human_only
  world_ground_truth:
    obstacles: []
    regions: []
    objects: []
    field_defaults: {risk: 0.2, traversability: 0.8}
    provenance: {source: simulator, confidence: 1.0, timestamp_s: 0}
  robot_knowledge:
    obstacles: []
    regions: []
    objects: []
    field_defaults: {environmental_confidence: 0.1}
    provenance: {source: robot_estimate, confidence: 0.1, timestamp_s: 0}
  human_knowledge:
    obstacles: []
    regions: []
    objects: []
    field_defaults: {risk: 0.2, traversability: 0.8, environmental_confidence: 0.9}
    provenance: {source: human_survey, confidence: 0.9, timestamp_s: 0}
  shared_planning:
    human_weight_overrides: {}
    modifications: []
```

The executable `usar_site_information_01.yaml` and
`silt_crossing_information_01.yaml` each define six full `variants`:

| ID | Scenario-defined relationship |
| --- | --- |
| `both_informed` | Both receive relevant survey estimates |
| `robot_only` | Human lacks the supplied terrain information |
| `human_only` | Robot lacks the supplied terrain information |
| `both_uncertain` | Both lack terrain observations |
| `robot_inaccurate` | Robot has misleading terrain estimates |
| `incorrect_correction` | Evaluator supplies a separate, opt-in scripted route rejection |

These labels are descriptive evaluator metadata. `load_scenario(path, condition)`
selects a map configuration; the planner never branches on the label. The examples
retain a structural obstacle map in all six variants. Separate omitted-occupancy
tests prove that a planner can plan through an unseen physical obstacle while
the simulation guard prevents execution through it. There is no automatic
sensing or exploration model to repair missing occupancy after a stop.

## Environmental features and provenance

Occupancy is represented as obstacle polygons, separately for each owner. Scalar
risk, traversability, C_E, semantic feature densities, and task-context costs
remain independent. Regions override individual fields; semantic object
properties retain the existing hand-defined feature mapping. Occupancy is not
inferred from confidence, risk, or route preference. Use reported obstacles or
withdraw an estimate to change occupancy; do not encode occupancy in a scalar
field. Physical geometry is changed only by scenario configuration, not operator
debug contributions.

Each feature record identifies its scope/value and `FeatureProvenance`:
`source`, `confidence` in [0,1], nonnegative elapsed `timestamp_s`,
`communicated_to`, and `reason`. Default estimates, occupancy, regions, and
semantic objects have records. Region `feature_provenance` can override defaults
per feature. Incoming report copies retain originating provenance;
report IDs cannot overwrite existing feature scopes.
`communicated_to` lists recipients from that originating report's perspective.
This confidence describes the report/estimate, and does not replace C_A/C_C/C_E
or imply factual correctness. No confidence estimator/calibration is invented.

## Contribution channels

The debug interface is separate from Xbox input and formal HRI conditions.
All debug actions require a reason, respect run mode, and use simulation time.

| Channel | Effect |
| --- | --- |
| Explicit environmental report | Adds an estimate to the selected owner; optional explicit communication copies it to the recipient |
| Weight preference | Overrides selected effective weights while retaining robot baseline weights |
| Route preference | Adds nonnegative avoid-inside or prefer-outside cost density |
| Task constraint | Adds a forbidden planning region and checks it at execution |
| Implicit debug correction | Adds a temporary avoid field, keeps the semantic label UNKNOWN, changes no factual estimate |
| Explicit motion | Queues bounded `(v, omega)`, retains the physical safety guard, and replans from the resulting pose when it ends |
| Explicit goal | Changes the shared assumed goal while preserving the robot's original assumption |
| Authority request | Records the request without applying a transition; the existing C++ FSM binding remains future work |
| Persistent learning | Unimplemented; no preference/representation learning or generated features |

Sharing validates structure, ranges, supported fields, and provenance. It does
not consult world truth to decide whether the operator is right. Reports may
make a route worse or leave no feasible route. In the latter case the estimate
is retained and autonomy stops instead of following a stale path. Invalid
planning preferences roll back without changing factual knowledge.

Route costs never become observations. Avoid and prefer costs are nonnegative,
so the existing A* lower bound remains valid. A preference's `duration_s` may
expire its field; a blank duration keeps it only for this run. Clearing
preferences leaves environmental reports intact. Withdrawing a report changes
only the selected owner's estimate; retract recipient copies explicitly.
Hard speed, world bounds, and physical collision constraints remain independent.
These scaffold checks do not claim a complete physical-robot safety system.

```python
from nudge_core import load_scenario
from nudge_2d import Simulator

scenario = load_scenario("scenarios/usar_site_information_01.yaml", "human_only")
upper = ((3, 5), (9, 5), (9, 8), (3, 8))
with Simulator(scenario, mode="debug") as sim:
    sim.start_logging("runs")
    report = sim.debug.annotate("hazard", upper, {"risk": 0.8},
                                confidence=0.4, communicate=False,
                                reason="operator reports possible debris")
    sim.debug.communicate(report, reason="operator explicitly shares report")
    sim.debug.set_preferences({"risk": 4}, reason="operator prioritizes risk")
    sim.debug.implicit_correction(upper, duration_s=5,
                                  reason="debug corrective interaction")
    sim.step()
```

## Views and controlled mode

Source views include robot, human, shared planning (robot estimates plus shared
modifications), ground truth, and absolute robot-human differences. The viewer
offers independent environmental/path/corrective-overlay toggles and a provenance
inspector. Dashed blue is the autonomous route, solid blue the final route, and
purple outlines/arrows show communicated human route preferences. Comparative
occupancy uses the robot's filled polygons and human outlines. The primary
scalar selector and extra layer checkboxes can be combined; blended colors are
for inspection, so select one scalar to interpret numeric density.

`--mode trial` removes truth/comparison choices and the debug panel, disables
runtime weight edits and unregistered command injection, and rejects debug API
calls. It still permits the operator's human and robot estimate views. `debug`
and `evaluation` modes permit privileged views. The 2D formal controller remains
AUTO; these flags do not implement NUDGE_EXPLICIT/NUDGE_IMPLICIT or a study runner.
Private evaluator output must be kept out of participant access by the experiment
deployment; view gating is not file encryption or an authentication system.

## Logging and portability

The CSV header and existing manifest fields are unchanged. Optional
`information_schema_version: 1` extends manifest v2 with initial/final information
snapshots, run mode, baseline weights/path, and a debug-intervention flag. Full
evaluator snapshots include world, robot, human, provenance, shared planning,
communications, assumed goals, correction interpretation, and actual authority.
No old run files are rewritten.

Event schema v2 preserves existing event names and adds `KNOWLEDGE_UPDATED`,
`INFORMATION_COMMUNICATED`, `CORRECTIVE_FIELD_EXPIRED`,
`DEBUG_AUTHORITY_REQUESTED`, `DEBUG_COMMAND_INJECTED`, and
`DEBUG_CONTRIBUTION_REJECTED`. Direct `step(command)` injections are marked as
debug actions and remain unclassified. Contribution
events contain reasons and before/after paths, weighted feature/corrective-cost
contributions, baseline/effective weights, and source context. Motion has an
initial snapshot and an after snapshot when it ends. Temporary-field expiration
also records both states. Human-induced cost difference is reported on the
selected path relative to the robot objective, and may be negative for weight
overrides even though effective path costs are nonnegative.

Data models and objective contributions live in ROS-free `nudge_core`; the
kinematic guard, debug adapter, and GUI remain in `nudge_2d`. ROS messages and
C++ FSMs remain authoritative and unchanged. Gazebo, Isaac Sim, and Newton/Steel
adapters may supply observations/estimates through these contracts; no engine
integration or new dependency is added. Linux/Orin and Windows use the same CLI
and headless API. Hardware/ROS runtime and cross-platform numerical parity still
require validation on the target systems.
