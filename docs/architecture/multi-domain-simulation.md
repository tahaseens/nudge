# Dual fidelity, profiles, and shared objectives

## Implemented slice and boundaries

Nudge has two complementary navigation environments. The existing Gazebo
Harmonic / ROS 2 Jazzy / Nav2 baseline validates transport, timing, localization,
sensors, and physics. The new Python 2D adapter runs deterministic concept
experiments without ROS. No existing packages were moved or renamed.

```text
Shared research contracts
  ROS CorrectionEvent / CorrectionInterpretation / confidence / operator state
  existing portable C++ authority and lifecycle FSMs in nudge_arbitration
  nudge_core: scenarios, profiles, fields, feature definitions, objectives, logs
                 |                                  |
         nudge_2d adapter                    future ROS consumers
    A* / controller / kinematics          nudge_core.ros_adapter conversions
                 |                                  |
       Tk viewer or headless                  current Gazebo / Nav2
```

`nudge_core` imports neither ROS nor a simulator. `nudge_2d` owns A*, its planar
controller, collision filtering, kinematics, and viewer. `nudge_sim/gazebo`
retains all Gazebo assets; it does not import 2D dynamics. Install the root
Python distribution in a ROS node's environment to reuse the same scenario,
field, objective, and log functions. `nudge_core.ros_adapter` converts standard
Odometry, Twist, and PoseStamped instances without requiring ROS for tests.

This PR does **not** wire a custom objective cost layer into Nav2, generate SDF
from scenarios, or claim measured cross-fidelity parity. A validated scenario
can describe the existing 3D profile, but its instantiation still needs a
Gazebo adapter. Keep the current Gazebo milestone independent of that work.

The existing C++ FSM implementations and ROS messages remain authoritative.
They are not translated into Python. The formal AUTO controller has no authority
transition policy, heuristic interpretation, confidence estimator, repeated
disagreement behavior, or formal human-input blending. A separate debug interface
records explicit/UNKNOWN corrections, environmental reports, and planning
preferences. Actual authority remains AUTONOMOUS, debug interventions are marked
separately, and C_A/C_C remain unavailable. Future HRI work
must expose the existing portable FSMs through a binding/adapter and share
research logic across both backends; do not introduce a second policy here.

## Profiles and compatibility

| Concern | Implemented profiles | Boundary |
| --- | --- | --- |
| Environment | `usar_site`, `silt_crossing`, `control_grid` | Domain metadata and coordinate conventions |
| Embodiment | `nudge_ugv` | Differential drive, planar state, `(v, omega)` actions |
| Task | `reconnaissance`, `terrain_survey`, `point_navigation` | Environment, embodiment, and payload compatibility; suggested features |
| Payload | `none` | No manipulation or payload-dependent dynamics |
| Physics | `kinematic_default`, descriptive `gazebo_harmonic_default` | Engine capabilities, separate from research objectives |

Reconnaissance accepts USAR Site and Silt Crossing; terrain survey accepts Silt
Crossing; point navigation accepts all implemented domains. All require differential drive and
no payload. Unknown robot/task/environment/payload IDs fail with a path-specific
message. `service_bay` and `cargo_yard` environments and `equipment_delivery`
and `fragile_transport` tasks are explicitly reserved: validation rejects their
execution until implemented. Manipulators and mobile manipulators remain future
embodiments. The Nudge environment names and scenarios are independent of FLEX;
its domain names appear only in the literature comparison below.

The robot profile records state/action names, dimensions, nominal mass, sensors,
velocity limits, compatible planners/controllers, supported tasks, and optional
acceleration limits. The scaffold values match the existing nominal body:
0.45 × 0.32 × 0.16 m, 11 kg, 0.8 m/s, 1.5 rad/s. The 2D collision footprint is
the conservative body circumscribed circle, about 0.276 m radius. Sensor
capabilities are descriptive; 2D does not synthesize LiDAR or odometry noise.
Acceleration limits remain unconfigured and unenforced in this kinematic slice.
Future embodiments need distinct state/action/planner/controller adapters.

Optional `robot.parameters` override positive `wheel_radius_m` (default 0.08),
`wheel_separation_m` (0.30), and `footprint_radius_m` (the body circle by default).
The footprint must enclose the nominal body. Wheel rates are
`(v - omega * separation/2) / radius` and `(v + omega * separation/2) / radius`;
the kinematic backend integrates `(v, omega)` directly. The effective profile
is logged and the configured footprint drives both planning and collision checks.

## Scenario v1

Version 1 remains compatible; version 2 adds independently supplied world,
robot, human, and shared information. See [information separation](information-separation.md)
for the v2 schema, controlled-mode rules, debug API, and logging contract.

`nudge_core/scenario.schema.json` is a Draft 2020-12 JSON Schema, loaded through
package resources and used for YAML and JSON input. Structural validation is
followed by profile compatibility, finite-number, unique-ID, goal-reference,
bounds/geometry, field, feature, and backend-capability checks. Unknown structural
keys fail; explicit `properties`, `metadata`, and `backend_metadata` maps are
extension points. Scenario data is copied on input/output.

| Section | Contents |
| --- | --- |
| `schema_version`, `scenario_id`, `seed` | Version 1, stable ID, nonnegative local RNG seed |
| `environment` | Profile/layout, `[xmin,ymin,xmax,ymax]`, obstacle polygons, regions, semantic objects, defaults/properties |
| `robot` | Profile and `[x,y,heading]` initial pose |
| `goals` | Candidate IDs and `[x,y,heading]` poses |
| `task` | Profile, assumed goal ID, separate ground-truth goal ID, task properties |
| `payload` | Independent payload profile/properties |
| `objective` | Active `feature_set`, matching weight map, `representation_version` |
| `simulation` | Fidelity/backend, physics profile ID/properties, optional backend configuration |
| `trial` | Condition, operator context, intended correction, optional confidence/controller metadata |
| `backend_metadata` | Optional engine-specific names/assets, never core goal or region IDs |

Coordinates are metres in a right-handed x/y plane; yaw is radians CCW from +x.
The initial schema is navigation-oriented: manipulator configurations will
require a new schema version or explicit embodiment-specific state extension.
Polygons must be nondegenerate, inside bounds, and authored as simple polygons.
Start and candidate goals must admit the inflated UGV footprint. Detailed
geometry repair is not performed.

Experiment parameters live in task/trial/objective/field sections. 2D
implementation options (`grid_resolution`, `integration_step`, goal/heading
tolerances) live in `simulation.backend_config`. Runtime defaults are 0.25 m,
0.1 s, 0.04 m, and 0.03 rad respectively; they are engineering choices, not
research thresholds. Passing these 2D options to the Gazebo profile fails.
Gazebo assets and eventual physical parameters belong under backend metadata
until an adapter explicitly supports them. Trial thresholds are preserved as
metadata and have no effect on AUTO. HRI labels are never planner inputs.

## Truth, knowledge, and independent spatial fields

`WorldGroundTruth`, `RobotKnowledge`, `HumanKnowledge`, and
`SharedPlanningState` have independent representations. `EnvironmentState`
remains an evaluator-only legacy initial snapshot. The planner receives only
`RobotPlanningView` and estimated occupancy; it receives no world/private human
map or experimental labels. Explicit reports can change estimates, and may be
incorrect. Unknown space remains distinct from occupancy and never automatically
transfers authority. Truth is used by the simulation engine's physical guard
and evaluator. There is no automatic sensing or human-knowledge inference.

Scalar fields are continuous polygon layers, sampled at requested coordinates.
Defaults exist independently for risk (0), traversability (1), environmental
confidence (1), context cost (0), Nudge cost (0), soft ground/standing water/heat (0). Each is
normalized to [0,1]. Later regions override earlier ones **per field**; they do
not erase other layers. A custom field needs a `field_defaults` entry and can
then be inspected in the viewer. No combined cost grid is persisted.

Regions carry semantic type and arbitrary properties independently of their
field values. Objects carry category, position, influence radius, and properties.
The initial hand-defined mapping exposes `soft_ground`, `waterlogged`, and `heat_source`
boolean properties as unit-valued feature densities inside the influence
radius; inactive objects contribute none. Object and region influences combine
by maximum. `waterlogged` maps to the `standing_water` feature. A category alone
contributes no cost. The Silt Crossing survey-marker distractor
therefore stays visible and irrelevant. Properties such as `electronic` and
`temperature_c` are preserved without inventing payload-sensitive behavior.

## Objective registry and planner

`Feature` metadata records ID, semantic category, required fields, units,
compatible environments/tasks, and default activation. Definitions are separate
from `Objective.weights`; membership in `feature_set` represents active robot
representation, including active zero-weight features. The representation
version is logged. This boundary reserves future weight/saliency/representation
experiments without implementing feature learning, mismatch detection, or
Add/Generalize/Mask.

For each path segment, the implementation integrates feature density at the
midpoint times segment length, then sums weighted feature totals:

```text
distance:       length
risk:           length * risk(x,y)
traversability: length * (1 - traversability(x,y))
knowledge:      length * (1 - C_E_robot(x,y))
context:        length * context_cost(x,y)
nudge:          length * nudge_cost(x,y)
soft_ground/standing_water/heat: length * corresponding semantic density(x,y)
```

All weights must be finite and nonnegative and match exactly the active
features. Reaching the assumed goal is a terminal constraint; a separate
goal-cost feature is unnecessary for this fixed-goal planner. Distance is the
initial efficiency feature. The Nudge layer is a static inspection hook, not
implemented corrective adaptation. Example weights are illustrative.

The planner is four-connected grid A* with conservative circular footprint
inflation and collision-checked edge/pose connectors. Weighted Euclidean
distance supplies a consistent lower bound; all other features are nonnegative.
The local seed controls neighbor tie order, with no global RNG or stochastic
physics. Fixed seeds/configuration produce identical routes and state traces.
Replanning begins at the current pose and keeps the assumed goal. A failed
weight update restores the previous objective and route. The route record
contains waypoints, goal, integrated feature totals, region IDs, cost, and a
content-derived plan ID. Region labels record sampled path points, not exact
polygon traversal measures.

The controller rotates toward each waypoint, translates, then satisfies final
goal heading. Constant-twist integration is analytic; command limits and swept
substep collision checks apply separately from command generation. This avoids
unnecessary wheel/contact physics but deliberately does not model dynamics,
acceleration, slip, latency, or sensor timing. Grid resolution can miss narrow
passages or small fields. Costs are discretization-dependent, and no exact
continuous optimum or Nav2 trajectory equivalence is claimed.

## Viewer, headless API, and acceptance reproduction

The Tkinter viewer shows pose/heading, candidate/assumed goals, route, obstacles,
objects, confidence and other scalar layers, autonomous/executed velocity arrows,
time, cost, route ID, authority, and safety override. The source selector separates
robot, human, shared, truth, and comparative views, with per-layer/path toggles
and provenance inspection. The debug panel separates environmental reports,
weight/route preferences, and motion/goal corrections. Original autonomous and
final paths remain separately visible. Trial mode hides privileged views and
disables debug editing. C_A/C_C and heuristic classification remain unimplemented;
explicit inputs and UNKNOWN cost updates are marked as debug contributions.

```python
from nudge_core import load_scenario
from nudge_2d import Simulator

scenario = load_scenario("scenarios/usar_site_route_choice_01.yaml")
with Simulator(scenario) as sim:
    sim.start_logging("runs")
    assert "route_a_known" in sim.current_plan.region_ids
    sim.replan({"knowledge": 0})
    assert "route_b_uncertain" in sim.current_plan.region_ids
    for _ in range(5000):
        sim.step()                 # optional PlanarCommand(v, omega) for adapter testing
        if sim.complete:
            break
```

USAR's short surveyed corridor has higher risk; its longer physically clear
corridor has low robot knowledge. Default risk=6, knowledge=8 selects the known
route (cost 36.2); knowledge=0 selects the uncertain route (cost 15.0). These
costs use different objectives and must not be compared as performance scores.
Silt Crossing uses the same UGV/adapter/planner with soft-ground, surface-water,
risk, traversability, and knowledge costs, plus a survey-marker distractor.
Its default objective selects the uncertain firmer route. Raising `knowledge`
from 0 to 8 selects the surveyed soft-ground route. Terrain effects are costs,
not fluid/contact physics, and do not change collision occupancy.

`python -m nudge_2d <scenario> --headless` logs and runs at most 5000 steps;
exit 0 means completion, exit 2 means the step limit or invalid input. Use
`--plan-only`, repeated `--weight FEATURE=VALUE`, `--runs-root`, or
`--git-commit` as needed. GUI close and context-manager exit flush logs.
No sweep framework is included; callers can construct simulators in a loop.

## Logging and verification

Manifest v2 retains every existing required field and adds domain/layout,
robot/task/payload, fidelity/backend/physics, scenario version, seed, active
features/weights, and representation version. Old unversioned manifests remain
valid. The telemetry header is identical to the C++ logging scaffold; missing
C_A/C_C estimates are empty. Existing event names describe replanning, weight
changes, safety override, and task completion. Debug contributions add explicit
correction/communication events and evaluator snapshots, without claiming
heuristic classifications or formal trial results.
Initial weights, effective backend defaults, the robot profile, and a resolved
scenario stay fixed in the manifest; events and
final weights record live edits. A selected route is always logged. The empty
`rosbag2/` compatibility directory is explicitly marked as unrecorded.

Root Python tests cover schema/version failures, profiles/compatibility,
semantic mapping and distractors, independent truth/knowledge, weight-driven
route changes in both domains, deterministic execution, pose/heading completion,
collision checks/limits, physics round trips, ROS conversions, legacy manifests,
and the existing event/telemetry contract. Run `python -m pytest` after
`python -m pip install -e ".[test]"`. Gazebo/ROS runtime verification remains a
separate supported-host check; Python success does not certify that baseline.

The Orin Nano is an intended Linux test platform. The root
[README](../../README.md#launching-on-linux--jetson-orin-nano) includes Ubuntu
system packages, a Python virtual environment, desktop launch, headless SSH
trials, tests, and OS/architecture inspection. Install dependencies natively on
ARM64 instead of copying Windows `.deps`. The 2D backend needs no CUDA or ROS;
the separate Jazzy/Gazebo stack still requires a matching Ubuntu environment.
No Orin runtime or performance result is claimed from Windows-host testing.

The revised [design addendum](../specs/Nudge_Multi_Domain_Simulation_Addendum.md)
records USAR Site and Silt Crossing as the initial domains. Active example
filenames/profile IDs replace the earlier prototype names. Existing run files
are not migrated or modified; manifest v2 IDs remain strings and historical
log formats still validate.

## Future physics and scope

Keep Gazebo Harmonic as the current 3D engine and the 2D kinematic profile for
concept iteration. Isaac Sim / Isaac Lab remain future adapters. As described by
[Skild's Steel repository](https://github.com/skild-ai/steel) and the
[Newton project](https://github.com/newton-physics/newton), Steel is a rigid-body
solver distributed within Newton, not a drop-in Gazebo replacement. It is an
optional investigation for later contact-rich/manipulation and heterogeneous
batch workloads. No Steel/Newton dependency is installed or imported here.
Published GPU throughput is hardware/workload-specific and is not a performance
claim for the HP Spectre or Jetson Orin Nano.

Physics profiles serialize ID and properties. Current profiles accept an empty
property set only: gravity/friction/restitution/contact/delay/noise properties
fail clearly until the intended adapter implements and validates them. Never
treat serialized physical parameters as objective weights or confidence values,
or assume different engines produce identical dynamics.

Open decisions include field observation/update models, cross-backend cost
sampling parity, ROS packaging/bindings for shared policies, finalized HRI
thresholds, and evaluation protocols. No decisions here change the provisional
classifier/controller/confidence configuration. Recommended next PR: consume
the shared scenario and objective library in a ROS adapter, log equivalent
AUTO trial context, and validate one conceptual route-choice world in Gazebo.
Defer Xbox, semantic corrections, feature learning, new embodiments, and future
physics engines to their own scoped work.

## Related work and proposed Nudge hypotheses

These papers motivate boundaries, not a claim that Nudge has reproduced their
algorithms or results:

- [FLEX (Lee et al., 2026)](https://arxiv.org/abs/2610.28893) edits objective
  features from language using Add, Generalize, and Mask. Its KitchenWorld and
  LavaLand test distinct semantic hazards and distractors. CoffeeRobot,
  CandleRobot, and BallRobot are task/payload variants of the same 7-DoF Franka
  platform, not different morphologies. Nudge borrows the value of separating
  domain semantics from embodiments; it implements none of FLEX's LM editing.
- [Learning Human Objectives from Sequences of Physical Corrections
  (Li et al., 2021)](https://arxiv.org/abs/2104.00078) models information across
  successive corrections. Nudge's future repeated-disagreement semantics may
  benefit from interaction history; this AUTO implementation does no learning.
- [Feature Expansive Reward Learning (Bobu et al., 2020/2021)](https://arxiv.org/abs/2006.13208)
  addresses missing objective features through targeted human teaching. Nudge
  separates feature definitions, active representation, and weights so later
  work can distinguish missing features from wrong weights.
- [Learning Contextually-Adaptive Rewards via Calibrated Features
  (Forsey-Smerek et al., 2025/2026)](https://arxiv.org/abs/2506.15012) separates
  contextual feature saliency from preferences. Nudge preserves object/task
  properties without claiming that static cost weights implement calibration.
- [GIFT (Amin et al., 2026)](https://arxiv.org/abs/2603.22574) uses inferred intent
  to generalize learned rewards across changed objects/layouts. Nudge's profiles
  make such domain changes expressible; no intent-generalization mechanism is
  implemented or validated.

Whether sparse physical corrections distinguish MOTION/PLAN/GOAL/AUTHORITY,
whether uncertainty should change assistance, and whether these behaviors
generalize across domains or embodiments remain proposed Nudge hypotheses.
Route switching in this PR demonstrates software behavior only.
