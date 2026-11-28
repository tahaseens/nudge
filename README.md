# Nudge

Nudge is a ROS 2 Jazzy/C++ corrective shared-autonomy research platform for a
USAR-inspired differential-drive unmanned ground vehicle (UGV). The robot is
intended to navigate partially known environments while a human operator gives
sparse corrections with an Xbox controller. The central research question is
whether those corrections convey semantic disagreement about motion, plan,
goal, or authority—not only continuous teleoperation commands.

Version 0.1 will compare explicit semantic labels with implicit heuristic
interpretation while keeping the downstream assistance architecture common.
The initial backend is Gazebo Harmonic; simulator-specific code is isolated so an
NVIDIA Isaac Sim backend and a physical NVIDIA Jetson Orin Nano robot can be
added later. The target completion date for v0.1 is **September 16, 2026**.

The 3D milestone provides a known-map autonomous simulation baseline:
Gazebo Harmonic, `ros_gz`, AMCL, Nav2, RViz, the Nudge UGV, and a lightweight
USAR-inspired world. Semantic correction and HRI behavior are not implemented.
The additive 2D backend provides shared scenarios, independent knowledge fields,
weighted route planning, a debug viewer, and headless runs. Research hypotheses
remain provisional and no results have been established.

## Information and Planning Architecture

**Planned v0.1 Information Architecture**

```mermaid
flowchart TB
    TRUTH["Environmental ground truth"]
    OBS["Sensor observations / observation adapter"]
    KNOWLEDGE["Robot knowledge and environmental estimates<br/>Occupancy, risk, traversability, environmental confidence"]
    HUMAN["Private human knowledge and behavioral preferences"]
    CONTRIBUTIONS["Human knowledge and contributions<br/>Deliberately shared information or preferences"]
    TASK["Task goals and contextual assumptions"]

    subgraph AUTONOMY["Autonomous planning"]
        OBJECTIVE["Autonomous objective generation"]
        PLANNER["Path planning / replanning from current robot state"]
        AUTO_CMD["Autonomous command"]
    end

    subgraph INTERACTION["Decoupled corrective interaction"]
        INPUT["Decoupled corrective input interface<br/>Controller or other input adapter"]
        CLASSIFY["Correction classification<br/>MOTION / PLAN / GOAL / AUTHORITY"]
        VALIDATE["Explicit environmental observation validation"]
        HUMAN_CMD["Human motion command"]
    end

    SHARED["Shared planning state<br/>Corrective objective preferences, assumed goal, active plan"]
    CONFIDENCE["Confidence model<br/>Autonomy, correction, and environmental confidence kept distinct"]
    AUTHORITY["Authority FSM"]
    ARBITRATION["Command arbitration"]
    CONSTRAINTS["Hard safety constraints"]
    SAFETY["Independent safety filter"]
    EXECUTION["Robot execution"]
    FEEDBACK["Robot state and execution feedback"]
    EVALUATION["Simulation, debugging, and experimental evaluation"]

    TRUTH -->|Simulated sensor observations only| OBS
    OBS --> KNOWLEDGE
    HUMAN --> CONTRIBUTIONS
    CONTRIBUTIONS --> INPUT
    INPUT -->|Corrective interaction| CLASSIFY
    INPUT -->|Explicit factual evidence| VALIDATE
    VALIDATE -->|Validated knowledge update| KNOWLEDGE
    INPUT --> HUMAN_CMD

    KNOWLEDGE --> OBJECTIVE
    KNOWLEDGE --> PLANNER
    TASK --> OBJECTIVE
    SHARED -->|Objective preferences and assumed goal| OBJECTIVE
    OBJECTIVE --> PLANNER
    PLANNER -->|Updated active plan| SHARED
    PLANNER --> AUTO_CMD
    CLASSIFY -->|PLAN / GOAL updates| SHARED
    CLASSIFY -->|MOTION adjustment| ARBITRATION
    CLASSIFY -->|AUTHORITY and disagreement evidence| AUTHORITY

    KNOWLEDGE --> CONFIDENCE
    CLASSIFY --> CONFIDENCE
    PLANNER --> CONFIDENCE
    CONFIDENCE --> AUTHORITY
    CONFIDENCE --> ARBITRATION
    AUTHORITY -->|Authority state and blend weights| ARBITRATION
    AUTO_CMD --> ARBITRATION
    HUMAN_CMD --> ARBITRATION

    CONSTRAINTS --> PLANNER
    CONSTRAINTS --> SAFETY
    KNOWLEDGE -->|Observed clearance and hazards| SAFETY
    ARBITRATION --> SAFETY
    SAFETY -->|Final constrained command| EXECUTION
    EXECUTION --> FEEDBACK
    FEEDBACK --> PLANNER
    FEEDBACK --> SAFETY
    FEEDBACK --> OBS

    TRUTH -.-> EVALUATION
    KNOWLEDGE -.-> EVALUATION
    CLASSIFY -.-> EVALUATION
    SHARED -.-> EVALUATION
    FEEDBACK -.-> EVALUATION

    classDef robot fill:#dbeafe,stroke:#1d4ed8,color:#172554;
    classDef human fill:#ffedd5,stroke:#c2410c,color:#431407;
    classDef shared fill:#dcfce7,stroke:#15803d,color:#052e16;
    classDef simulator fill:#f3e8ff,stroke:#7e22ce,color:#3b0764;
    class OBS,KNOWLEDGE,TASK,OBJECTIVE,PLANNER,AUTO_CMD,VALIDATE,CONFIDENCE,EXECUTION,FEEDBACK robot;
    class HUMAN,CONTRIBUTIONS,INPUT,HUMAN_CMD human;
    class CLASSIFY,SHARED,AUTHORITY,ARBITRATION,CONSTRAINTS,SAFETY shared;
    class TRUTH,EVALUATION simulator;
```

Nudge distinguishes between environmental ground truth, robot knowledge, human knowledge, and shared planning state. The robot independently generates an autonomous objective and path using its available environmental estimates, contextual assumptions, and task goals. The human contributes additional information or behavioral preferences through a decoupled input interface.

Human interventions are interpreted at different semantic levels and may influence motion, planning objectives, assumed goals, or control authority. Environmental knowledge updates remain distinct from corrective planning preferences. The robot's path is subsequently recomputed from its current state, subject to independent safety constraints.

This information architecture is intended to remain consistent across Nudge's lightweight 2D simulator, Gazebo-based 3D simulator, and future simulation and physical robot backends.

Color key: **blue** represents robot-owned information and components;
**orange**, human-owned information and input; **green**, shared planning and
control components; and **purple**, simulator/evaluator information. Dotted
arrows carry information to debugging and evaluation.

The planned runtime boundaries require that:

- The autonomous planner cannot directly access simulator ground truth or
  private human knowledge. It receives robot environmental estimates and
  explicitly shared planning inputs.
- Implicit corrective inputs do not automatically constitute factual
  environmental observations. Environmental knowledge updates require a
  separate, explicit observation and validation path.
- Human preferences cannot override hard safety constraints. Commands from
  either source pass through the independent safety filter before execution.
- Ground-truth information is reserved for simulation, debugging, and
  experimental evaluation; simulated observations cross the observation
  adapter before becoming robot estimates.

This diagram defines the complete planned v0.1 architecture. The 2D adapter now
passes only robot-estimated occupancy and fields to A*. Separate truth, robot,
human, and shared-state representations and debug contributions are implemented.
Formal correction conditions, confidence estimators, and the C++ authority-FSM
binding remain to be implemented and validated.

## Requirements

For the lightweight **2D research simulator**, only Python 3.10+, `jsonschema`,
and PyYAML are needed. Tkinter is optional for the viewer (usually bundled with
Windows Python; install `python3-tk` on Ubuntu). Install and run from the root:

```bash
python -m pip install -e ".[test]"
python -m nudge_2d scenarios/usar_site_route_choice_01.yaml
python -m nudge_2d scenarios/usar_site_route_choice_01.yaml --headless
python -m nudge_2d scenarios/usar_site_route_choice_01.yaml --headless --weight knowledge=0
python -m nudge_2d scenarios/silt_crossing_route_choice_01.yaml --headless
python -m pytest
```

The first USAR run uses the shorter known route; setting `knowledge=0` selects
the longer uncertain route because its estimated risk is lower. The viewer
supports step/run/pause, weight edits/replanning, occupancy visibility, and
individual scalar-layer inspection. Logs go to `runs/` using the existing Nudge
file layout. `--plan-only` records configuration and route without executing;
headless runs return exit code 2 on their step limit.

### Initial 2D interface

The USAR viewer opens paused at `t=0`, with the robot at `(1, 3, 0)`,
`goal_a` as the assumed goal, and the environmental-confidence layer visible.
Green areas are well known; orange areas have low environmental confidence.
The dark rectangle is an obstacle, and the blue line is the planned route.

![Initial Nudge 2D USAR interface, paused with the environmental-confidence field and known route visible](docs/images/nudge-2d-usar-initial.jpg)

The screenshot shows the earlier route-choice interface. The current viewer
adds information-source selection, layer toggles, provenance inspection, and a
debug contribution panel; the USAR Site scenario ID is `usar_site_route_choice_01`.

Use **Scalar layer** to inspect individual fields and **occupancy** to toggle
obstacles. To switch routes while keeping the same start and goal, change
**knowledge** from `8.0` to `0.0`, then click **Apply weights / replan**. The
route moves from `route_a_known` to `route_b_uncertain`. Restore `8.0` and
replan to switch back. **Run / pause** and **Step** advance the robot; replan
before moving to compare routes from the initial pose.

### Launching on Windows

After the editable installation above, run this in PowerShell:

```powershell
Set-Location 'C:\Users\tahas\dev\nudge'
python -m nudge_2d scenarios/usar_site_route_choice_01.yaml
```

This invokes `nudge_2d/__main__.py`, loads the scenario, creates a run log, and
opens the Tkinter viewer. It does not start ROS or Gazebo. The console stays
attached so startup errors remain visible.

The local development launch used `C:\Python314\pythonw.exe` and the
workspace's `.deps` directory instead of an editable installation. To reproduce
that launch without an attached console, when those dependencies already exist:

```powershell
Set-Location 'C:\Users\tahas\dev\nudge'
$env:PYTHONPATH = "$PWD\.deps;$PWD"
Start-Process -FilePath 'C:\Python314\pythonw.exe' `
  -ArgumentList '-m', 'nudge_2d', 'scenarios/usar_site_route_choice_01.yaml' `
  -WorkingDirectory $PWD -WindowStyle Normal
```

The absolute interpreter path is specific to this development machine. Prefer
the `python -m nudge_2d ...` command with your own installed Python environment.

### Launching on Linux / Jetson Orin Nano

The 2D backend runs on the CPU with Python 3.10+; it does not require CUDA,
ROS, or Gazebo. Install dependencies in a Linux virtual environment rather
than copying the Windows `.deps` directory. On Ubuntu, install the system
packages once:

```bash
sudo apt update
sudo apt install -y git python3 python3-pip python3-venv python3-tk
```

For a fresh checkout (skip cloning if the repository already exists):

```bash
mkdir -p ~/dev
git clone https://github.com/tahaseens/nudge.git ~/dev/nudge
```

Create the environment, install Nudge, and launch USAR Site from a Linux
desktop session:

```bash
cd ~/dev/nudge
python3 --version
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -e ".[test]"
python -m nudge_2d scenarios/usar_site_route_choice_01.yaml
```

In subsequent terminals, run `cd ~/dev/nudge` and `source .venv/bin/activate`
before launching. To inspect Silt Crossing:

```bash
python -m nudge_2d scenarios/silt_crossing_route_choice_01.yaml
```

Over SSH without a graphical display, run headless trials and tests:

```bash
python -m nudge_2d scenarios/usar_site_route_choice_01.yaml --headless
python -m nudge_2d scenarios/usar_site_route_choice_01.yaml --headless --weight knowledge=0
python -m nudge_2d scenarios/silt_crossing_route_choice_01.yaml --headless
python -m nudge_2d scenarios/silt_crossing_route_choice_01.yaml --headless --weight knowledge=8
python -m pytest -q
```

Each command writes its configuration, selected route, telemetry, and events to
`runs/`. The viewer test skips when no Tk display is available. For a console-only
installation, `python3-tk` is optional. Hardware execution on an Orin Nano has
not been verified on this development host.

Check the board's OS before following the separate 3D installation instructions:

```bash
uname -m
cat /etc/os-release
python3 --version
```

The Gazebo/Nav2 baseline targets Ubuntu 24.04 / ROS 2 Jazzy, whose official
binary packages support ARM64. JetPack releases may use another Ubuntu version:
for example, JetPack 6.2.3 uses an Ubuntu 22.04-based root filesystem. The 2D
commands above are independent of ROS; for 3D, use a matching Jazzy environment
rather than mixing Ubuntu package repositories. See the
[ROS Jazzy platform requirements](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
and [NVIDIA JetPack 6.2.3 documentation](https://developer.nvidia.com/embedded/jetpack-sdk-623).

2D and Gazebo serve different purposes: rapid deterministic objective/knowledge
experiments versus ROS 2/Nav2/physics validation. See the
[multi-domain architecture](docs/architecture/multi-domain-simulation.md) for
shared boundaries, schema, profiles, assumptions, and the literature comparison.
The Gazebo baseline below remains the current 3D implementation.

The revised [multi-domain addendum](docs/specs/Nudge_Multi_Domain_Simulation_Addendum.md)
uses **USAR Site** (`usar_site`) and **Silt Crossing** (`silt_crossing`).
`control_grid` is available for simple fixtures; `service_bay` and `cargo_yard`
are reserved and reject execution. Runnable scenario filenames and profile IDs
have changed to these Nudge names; existing run-log files are left intact.

### Information ownership and debug experiments

`WorldGroundTruth`, `RobotKnowledge`, `HumanKnowledge`, and
`SharedPlanningState` are independently represented. The planner receives a
`RobotPlanningView` with robot-estimated occupancy/fields and explicitly shared
planning constraints. It receives no simulator truth, private human map, or
experimental ground-truth labels. Physical collision checks use truth inside
the simulation engine, after command generation.

The two v2 examples define six explicit information conditions each:
`both_informed`, `robot_only`, `human_only`, `both_uncertain`,
`robot_inaccurate`, and `incorrect_correction`. These names select supplied
maps; they do not infer knowledge from a person or controller behavior.
The conditions vary relevant terrain knowledge while supplying the structural
obstacle map. Other scenarios can omit or misreport occupancy independently.

After the Linux or Windows installation above, launch either example:

```bash
python -m nudge_2d scenarios/usar_site_information_01.yaml --information-condition human_only
python -m nudge_2d scenarios/silt_crossing_information_01.yaml --information-condition robot_only
```

Use **Information source** to select robot, human, shared, ground-truth, or
absolute robot-human difference views. Individual scalar layers, occupancy,
robot-generated and final paths, human route preferences, and the corrective
cost overlay have independent controls. Multiple selected scalar layers blend;
use one at a time for quantitative interpretation. **Feature provenance** shows
source, confidence, simulation timestamp, communication recipients, and reason.

#### USAR Site in `human_only`

These views show the same paused run with `environmental_confidence` selected,
before any reports or preferences have been applied.

**Robot.** Orange shows the robot's low terrain confidence (`0.10`). The
structural obstacle is visible and the initial route takes the lower corridor.

![Robot knowledge view with low terrain confidence and the initial route through the lower corridor](docs/images/nudge-2d-human-only-robot.jpg)

**Human.** Green shows the human's supplied survey estimates (`0.95`). The
rubble marker and corridor labels come from the human map.

![Human knowledge view with high terrain confidence, corridor labels, and a rubble marker](docs/images/nudge-2d-human-only-human.jpg)

**Difference.** Red shows the absolute confidence gap (`0.85`). The purple
outline shows the human's obstacle estimate, which overlaps the robot's here.

![Difference view with a red confidence gap and overlapping obstacle estimates](docs/images/nudge-2d-human-only-difference.jpg)

Keep the simulator paused and leave the weights at their defaults to try both
updates from the same starting pose.

1. In **Environmental reports**, set **Owner** to `human`, **Report kind** to
   `hazard`, and **Region** to `3, 0, 9, 2` for the lower corridor. Enter
   `{"risk": 0.8}` in **Environmental fields (JSON)** and `0.5` for report
   confidence. Keep **Communicate to the other agent** checked, then click
   **Add explicit report**. Select `robot` and the `risk` scalar layer to see
   the new estimate and the route through the upper corridor.

   ![After sharing the hazard report, the red risk region lies below the obstacle and the blue route goes above it](docs/images/nudge-2d-human-only-hazard-shared.jpg)

2. Open **Preferences**, change **Region** to `3, 5, 9, 8` for the upper
   corridor, and select `avoid`. Set **Cost density** to `10`, leave
   **Duration seconds** blank to keep the preference for this run, and click
   **Apply region preference / constraint**. The solid blue selected path
   returns to the lower corridor, the dashed blue autonomous path stays in the
   upper corridor, and the robot's risk estimate stays at `0.8` in the lower
   corridor. Enable **Corrective cost overlay** to see where the preference
   adds cost.

   ![After applying the avoid preference, the dashed blue autonomous path runs through the purple upper region and the solid blue selected path runs through the red lower region](docs/images/nudge-2d-human-only-avoid-preference.jpg)

The debug panel has separate environmental-report, planning-preference, and
motion/goal controls. A private annotation remains in its owner's map until
explicitly communicated. Reported obstacles, hazards, traversability concerns,
uncertainty, and semantic properties carry provenance and may be wrong. Sharing
validates the report's structure, not its factual correctness against truth.
Preferred/rejected routes, human weight overrides, temporary corrective fields,
and task constraints modify planning separately from factual estimates. The
implicit-input button adds a temporary cost field and leaves the inferred label
`UNKNOWN`; it does not invent a semantic classifier or a factual observation.

Robot objective weights and the original autonomous path are retained
separately from human modifications. Changes replan from the current pose and
record before/after paths and individual cost contributions. Motion corrections
also replan when they end. Every executed command retains speed, bounds, and
collision enforcement. Authority requests are recorded only; state transitions
await the existing C++ FSM binding. No persistent learning is implemented.

For headless testing on Linux/Orin or Windows:

```bash
python -m nudge_2d scenarios/usar_site_information_01.yaml --headless --information-condition robot_inaccurate
python -m nudge_2d scenarios/silt_crossing_information_01.yaml --headless --information-condition both_uncertain
python -m nudge_2d scenarios/usar_site_information_01.yaml --headless --information-condition incorrect_correction --apply-debug-preset
python -m nudge_2d scenarios/usar_site_information_01.yaml --mode trial
```

`--apply-debug-preset` explicitly applies the scenario's scripted route preference;
presets never run automatically. `--mode trial` hides truth/comparison views and
disables debug editing and command injection. `--mode evaluation` permits
privileged inspection. These modes gate application views and APIs; they do not
secure evaluator log files from operating-system access. Formal Nudge HRI
conditions and Xbox integration remain outside this debug adapter.

Logs keep the previous manifest fields and CSV header, and add versioned
information snapshots, provenance/communication events, baseline weights,
human modifications, and before/after costs. Evaluator logs intentionally contain
private maps and truth. See the [information-separation contract](docs/architecture/information-separation.md)
for schema, API, logging, and limitations. Orin hardware execution is not yet
verified; the 2D path remains CPU-only with the same Linux setup commands.

For **3D Gazebo/Nav2**:

- Ubuntu 24.04 or another supported ROS 2 Jazzy environment
- ROS 2 Jazzy with `ament_cmake` and `rosidl_default_generators`
- Gazebo Harmonic and `ros_gz`
- Nav2, AMCL, and the Nav2 RViz plugins
- A C++17 compiler
- `colcon`
- `xacro`

Install the ROS dependencies represented by the package manifests:

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
```

The common binary packages are `ros-jazzy-ros-gz`, `ros-jazzy-navigation2`,
`ros-jazzy-nav2-bringup`, and `ros-jazzy-xacro`.

## Build and test

From the repository root:

```bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
colcon test
colcon test-result --verbose
```

On Windows, use the ROS-supported developer shell and source the generated
`install/setup.ps1` instead.

## Launch the autonomous simulation baseline

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch nudge_bringup sim.launch.py
```

Supported arguments include:

```bash
ros2 launch nudge_bringup sim.launch.py \
  sim_backend:=gazebo use_rviz:=true use_nav2:=true
```

Only `gazebo` is accepted today. The backend argument is intentionally explicit
so a future Isaac launch can be added without putting simulator APIs in core
packages.

## Direct-motion smoke test

Start the simulator without Nav2 so no navigation node also writes `/cmd_vel`:

```bash
ros2 launch nudge_bringup sim.launch.py use_nav2:=false use_rviz:=false
```

In another sourced terminal, inspect transport and TF:

```bash
ros2 topic hz /odom
ros2 topic hz /scan --qos-reliability best_effort
ros2 topic echo /tf --once
ros2 topic echo /tf_static --once
ros2 run tf2_ros tf2_echo odom base_footprint
```

Exercise each direction for two seconds, explicitly stopping after every test:

```bash
timeout 2 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.3}, angular: {z: 0.0}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"

timeout 2 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: -0.2}, angular: {z: 0.0}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"

timeout 2 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.6}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"

timeout 2 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: -0.6}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

Confirm forward/reverse translation, both rotation directions, consistent wheel
motion, bounded odometry, and a stable `odom -> base_footprint` transform.

## Send an autonomous Nav2 goal

AMCL is initialized at the known start pose `(-4.5, 0.0, 0.0)`. In RViz, wait
for the map, scan, costmaps, and particle cloud, then use **Nav2 Goal**. Two
intended targets are Goal A `(4.5, 2.5)` and Goal B `(4.5, -2.5)`.

The equivalent Goal A CLI request is:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 4.5, y: 2.5, z: 0.0}, orientation: {w: 1.0}}}}" \
  --feedback
```

Verify `/plan`, `/local_plan`, `/cmd_vel`, `/odom`, `/scan`, and the costmaps.
Successful arrival means the action reports success and the robot stops within
the configured 0.20 m position and 0.25 rad orientation tolerance.

## Packages

| Package | Foundation responsibility |
| --- | --- |
| `nudge_interfaces` | Shared messages and enumerated values |
| `nudge_ugv_description` | Parameterized differential-drive URDF/Xacro |
| `nudge_input` | Controller mapping and deadzone/filter primitives |
| `nudge_corrections` | Future event extraction and semantic interpretation boundary |
| `nudge_autonomy` | Future Nudge-specific objective, assumed-goal, and confidence boundary |
| `nudge_arbitration` | Authority and lifecycle FSM scaffolds |
| `nudge_operator` | Operator context and observable statistics boundary |
| `nudge_environment` | Spatial knowledge/confidence boundary |
| `nudge_logging` | Run-directory and schema scaffolds |
| `nudge_sim` | Gazebo Harmonic world, robot systems, map, and `ros_gz` bridge |
| `nudge_bringup` | Gazebo/Nav2/AMCL/RViz composition and baseline parameters |

The authoritative v0.1 design contract is
[`docs/specs/Nudge_v0.1_System_Specification.tex`](docs/specs/Nudge_v0.1_System_Specification.tex).
The architecture overview and proposed GitHub work plan are under `docs/`.

## Simulator boundary

Gazebo-specific systems exist only under `nudge_sim/gazebo`. The boundary
exposes `/clock`, `/cmd_vel`, `/odom`, `/scan`, `/imu`, `/joint_states`, and
`/tf` through standard ROS 2 messages. `robot_state_publisher` supplies
`/tf_static` and link transforms. Nav2 and future Nudge code do not call Gazebo
APIs.

## Known limitations and scope boundary

- The stack has not been runtime-verified on this development host because ROS
  2 Jazzy and Gazebo Harmonic are unavailable here.
- The map is fully known, coarse, and paired to one fixed initial pose.
- `usar_baseline_01` is a functional primitive world, not an experimental USAR
  scenario or photorealistic scene.
- AUTO run logging is not wired yet; `nudge_logging` is the intended observation
  point for a later evaluation-runner issue.
- Isaac Sim, hardware, Xbox runtime input, manual/fixed blend, correction-event
  detection, semantic interpretation, confidence behavior, environmental
  knowledge integration in ROS, dynamic `J_nudge` updates, and custom Nav2 cost
  layers are intentionally absent. The 2D simulator supplies static knowledge
  fields and weighted objectives; it executes AUTO only.
- Provisional research thresholds remain configuration-driven and are unrelated
  to the autonomous navigation baseline settings.
