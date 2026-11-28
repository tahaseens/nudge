# Codex Addendum — Nudge Multi-Domain Simulation and Future Physics Architecture

Repository: https://github.com/tahaseens/nudge

Extend the proposed dual-fidelity simulation architecture to support configurable **environment profiles, robot embodiments, tasks, payloads, semantic properties, objective representations, and future physics backends**.

This work is informed by FLEX (arXiv:2610.28893), but Nudge must use its own environment names, scenario designs, and implementation. Treat FLEX as a research reference rather than a template to reproduce.

Read the existing Nudge specification and repository before modifying code. Make additive changes where possible.

## 1. Research objective

Nudge should support experimentation with how physical corrective input changes meaning across different environments, robots, tasks, and degrees of environmental knowledge.

Keep these abstractions independent:

- **Environment:** Spatial layout, obstacles, hazards, and semantic properties.
- **Robot:** Embodiment, dynamics, state, sensors, and available actions.
- **Task:** Objectives and success conditions.
- **Payload:** Objects or materials that alter task constraints.
- **Objective representation:** Features available to the robot for planning.
- **Knowledge state:** Ground truth versus what the robot or human knows.
- **Physics:** Dynamics and physical parameters.
- **Simulator:** Lightweight 2D, Gazebo 3D, or future backends.

## 2. Nudge environment library

Use the following original environment names and identifiers.

| Environment | ID | Intended characteristics |
|---|---|---|
| USAR Site | `usar_site` | Damaged structures, restricted corridors, rubble, uncertain routes |
| Silt Crossing | `silt_crossing` | Waterlogged ground, soft terrain, uncertain traversability |
| Service Bay | `service_bay` | Industrial equipment, heat sources, electronics, restricted work areas |
| Cargo Yard | `cargo_yard` | Storage obstacles, narrow routes, transport tasks |
| Control Grid | `control_grid` | Simple abstract test environment for isolated experiments |

Do not reuse the landscape or task-variant names from FLEX for Nudge scenarios.

Each profile should support:

- Environmental bounds
- Static obstacles
- Traversable and restricted regions
- Semantic objects and categories
- Risk and traversability fields
- Robot environmental-confidence fields
- Optional human-knowledge fields
- Context-specific properties
- Irrelevant or distractor objects
- Configurable goals
- Reproducible random seeds

Keep `environment_profile_id` separate from `scenario_id` and `layout_id`.

### Initial implementation

Implement two environments first:

**USAR Site**
- Primary USAR-inspired research scenario
- Two competing routes
- Known and partially unknown regions
- Robot-assumed goal
- Context-based route costs

**Silt Crossing**
- Distinct terrain and hazard semantics
- Configurable ground traversability
- Known and unknown surface conditions
- Route choice sensitive to risk and environmental confidence

Silt Crossing does not require simulated fluid physics in v0.1. Represent terrain effects through spatial cost and traversability fields.

Reserve Service Bay and Cargo Yard as profiles for future expansion.

Control Grid may be implemented as a small test fixture.

## 3. Robot profiles

Create an extensible `RobotProfile`.

The only implemented robot for the initial scope is:

`nudge_ugv`

- Differential drive
- Planar state `(x, y, theta)`
- Control `(v, omega)`
- Configurable wheel dimensions and footprint
- 2D LiDAR where applicable
- ROS 2 / Nav2 compatibility

Allow future profiles for:

- Holonomic mobile robots
- Manipulators
- Mobile manipulators
- Other robotic embodiments

Future task variants involving objects or payloads should not automatically become new robot embodiments.

For example, transporting a fragile object and transporting a liquid may use the same robot but different task constraints.

Validate robot/task compatibility explicitly.

## 4. Task and payload profiles

Create separate `TaskProfile` and optional `PayloadProfile` abstractions.

Possible tasks:

- `reconnaissance`: reach an inspection objective while managing risk and uncertainty.
- `terrain_survey`: navigate poorly characterized regions while balancing risk and information.
- `equipment_delivery`: transport supplies through constrained indoor environments.
- `fragile_transport`: navigate while respecting payload-sensitive motion constraints.

An individual task should be usable in more than one compatible environment where practical.

Examples of future payload properties:

- Mass
- Fragility
- Liquid content
- Orientation sensitivity
- Hazard sensitivity
- Stability limits

Do not implement full manipulation or contact-rich physics in this phase.

## 5. Scenario representation

Use a simulator-independent schema, with environment, robot, and task profiles configured separately.

Illustrative YAML:

```yaml
schema_version: 1
scenario_id: usar_site_route_choice_01
seed: 42

environment:
  profile: usar_site
  layout: two_corridors
  properties:
    knowledge_enabled: true

robot:
  profile: nudge_ugv
  initial_pose: [1.0, 1.0, 0.0]

task:
  profile: reconnaissance
  assumed_goal: search_zone_a
  ground_truth_goal: search_zone_a

payload:
  profile: none

objective:
  feature_set:
    - distance
    - risk
    - traversability
    - knowledge
  weights:
    distance: 1.0
    risk: 2.0
    traversability: 1.0
    knowledge: 0.5

simulation:
  fidelity: 2d
  backend: lightweight
  physics_profile: kinematic_default

trial:
  control_condition: NUDGE_IMPLICIT
  intended_correction: PLAN
```

Values are illustrative and should not silently replace finalized project parameters.

Validate unknown profiles, incompatible tasks, missing fields, and invalid values.

## 6. Semantic environmental features

Represent independent environmental features, rather than only an aggregated navigation cost.

Initially support fields such as:

```text
occupancy(x,y)
risk(x,y)
traversability(x,y)
knowledge_confidence(x,y)
context_cost(x,y)
nudge_cost(x,y)
```

Preserve a separation between:

- Physical ground truth
- Robot knowledge
- Human knowledge, when later introduced
- Robot objective representation

For example, the simulator may know that a section of Silt Crossing is traversable while the robot has low confidence in that region.

Environmental uncertainty must not automatically be treated as an obstacle.

Create an extensible objective-feature registry, with feature identifiers, semantic categories, expected inputs, valid ranges, activation state, and configurable weights.

Reserve future interfaces for objective-weight adaptation and feature representation changes inspired by FLEX. Do not implement ADD, GENERALIZE, MASK, or model-generated features in this PR.

## 7. Dual-fidelity architecture

Nudge should retain two primary simulation levels.

**2D lightweight simulation**
- Fast deterministic trials
- Differential-drive kinematics
- Semantic environmental fields
- Configurable objective weights
- Known/unknown regions
- Rapid parameter sweeps
- Debug visualization
- Headless stepping

**3D Gazebo simulation**
- Realistic ROS 2 communication
- Nav2 integration
- Robot dynamics
- LiDAR and odometry
- Physics-based validation
- Jetson integration

Both must share Nudge correction, confidence, objective, FSM, and experiment definitions wherever technically appropriate.

Do not implement separate versions of the Nudge research logic for each environment.

Avoid forcing the lightweight 2D simulator to run Gazebo or a full Nav2 stack.

### Linux and Jetson Orin Nano development

The Jetson Orin Nano is a primary intended test platform. Maintain Linux/Bash
instructions alongside Windows commands for dependency installation in a
virtual environment, desktop visualization, headless trials over SSH, and
tests. Require Python 3.10+ for the lightweight backend and install ARM64/Linux
dependencies on the board rather than copying Windows binary packages.

Keep the ROS-free 2D path independent of the board's ROS installation. Verify
the installed Ubuntu/JetPack version before using the separate Ubuntu 24.04 /
ROS 2 Jazzy / Gazebo Harmonic baseline. Do not claim Orin runtime verification
or GPU throughput without measurements. Runnable commands are maintained in
the [README Linux section](../../README.md#launching-on-linux--jetson-orin-nano).

## 8. Physics and Steel

Consider Newton/Steel as a future physics research path.

References:

- https://www.skild.ai/steel
- https://github.com/skild-ai/steel
- https://github.com/newton-physics/newton

Keep:

- Lightweight 2D kinematic simulation as the fast research backend
- Gazebo Harmonic as the current 3D backend
- Isaac Sim / Isaac Lab as future possibilities
- Newton/Steel as an optional future physics integration investigation

Do not install Steel or add it as a v0.1 dependency.

Keep configurable physical properties separate from semantic environmental properties and planning objective weights.

Future physics configurations may include mass, friction, restitution, contact parameters, actuator delay, and sensor noise, subject to backend support.

## 9. Cross-domain experiments

Design the scenario system to support future comparisons involving:

- Same robot across different environments
- Same robot and environment with different tasks
- Same physical ground truth with different robot knowledge
- Same correction intent under different objective assumptions
- Same semantic hazard appearing in different environments
- Same task with different payload properties
- Different simulation physics for otherwise equivalent scenarios

Preserve independent scenario identifiers and random seeds.

The objective is to assess whether Nudge generalizes interpretations of corrective input rather than memorizing particular locations.

## 10. Logging

Extend the existing per-run manifest with:

```text
environment_profile_id
environment_layout_id
robot_profile_id
task_profile_id
payload_profile_id
simulation_fidelity
simulation_backend
physics_profile_id
scenario_schema_version
random_seed
objective_feature_set
objective_feature_weights
representation_version
```

Preserve existing correction, confidence, operator-context, authority, assumed-goal, and ground-truth fields.

Use schema versioning and maintain compatibility with existing run records where possible.

## 11. Immediate implementation scope

For the next 2D implementation, complete:

1. Lightweight differential-drive simulation.
2. Environment and robot profiles.
3. USAR Site and Silt Crossing configurations.
4. Shared scenario parsing and validation.
5. Spatial occupancy, risk, traversability, and knowledge-confidence fields.
6. Configurable planning objective.
7. Basic route planning.
8. Robot-assumed goal.
9. Visualization of environment fields and planned route.
10. Deterministic seeded execution.
11. Headless-capable stepping if practical.
12. Basic logging compatible with existing Nudge schemas.

Do not implement new robot embodiments, advanced manipulation, learned correction classification, FLEX-style representation learning, Isaac Sim, or Steel.

## 12. Acceptance criteria

Demonstrate that:

- Both environment profiles load successfully.
- The same Nudge UGV operates in both environments.
- Changing objective weights can produce different feasible routes.
- Environmental confidence remains separate from ground-truth occupancy and risk.
- Task and robot compatibility are validated.
- Runs are reproducible from the same scenario and random seed.
- Both environments reuse the same shared planner/objective logic.
- Logging records scenario, robot, environment, objective, and simulator configurations.

Add appropriate unit tests for schema validation, profile loading, deterministic execution, and route-cost behavior.

## 13. Completion report

After implementation, provide:

- Files created or changed
- New architecture boundaries
- Supported environment and robot profiles
- Scenario-schema documentation
- Shared objective and feature definitions
- Visualization approach
- Test results
- Logging changes
- Assumptions and limitations
- Deferred work
- Recommended next PR

Stop after this scope. Do not automatically implement further environments, robot embodiments, physics engines, or learned adaptation.
