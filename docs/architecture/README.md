# Architecture

Nudge separates semantic interpretation from downstream assistance so explicit
and implicit conditions differ only at the interpretation boundary.

```text
sensor_msgs/Joy
      |
      v
nudge_input ---> human motion command
      |
      v
nudge_corrections ---> CorrectionEvent ---> CorrectionInterpretation
                                              |
                 +----------------------------+
                 v
 nudge_autonomy ---> nudge_arbitration ---> independent safety layer ---> /cmd_vel
       ^                    ^
       |                    |
nudge_environment     nudge_operator

nudge_logging observes state and events without controlling behavior.
```

The core packages use standard ROS 2 interfaces wherever possible and contain
no Gazebo APIs. `nudge_sim` owns backend-specific adapters; its `gazebo/` and
future `isaac/` directories make that boundary visible. The physical robot
will be another backend rather than a dependency of the core stack.

## Autonomous simulation baseline

```text
Gazebo Harmonic
      |
 Gazebo Transport
      |
   ros_gz
      |
      +--> /clock
      +--> /odom ---------+
      +--> /scan ---------+--> AMCL + Nav2 --> collision monitor --> /cmd_vel
      +--> /joint_states -+          |
      +--> /tf                       +--> /plan and /local_plan
                                         |
robot_state_publisher --> /tf_static     +--> global/local costmaps
```

Gazebo's differential-drive system owns physical wheel actuation and publishes
`odom -> base_footprint`. Robot state publisher owns the fixed
`base_footprint -> base_link -> sensors/caster` transforms and wheel transforms
driven by bridged joint states. AMCL owns `map -> odom`. This division avoids TF
duplication.

The fully known static map is solely Nav2 localization infrastructure. It is
not Nudge environmental knowledge and does not implement environmental
confidence, epistemic state, or human/robot knowledge asymmetry.

## Invariants

- Explicit and heuristic interpretation produce the same
  `CorrectionInterpretation` contract.
- The safety layer may override both autonomous and human commands.
- Debug mode is observable but never drives the authority FSM.
- Repeated unresolved disagreement can force `HUMAN_DOMINANT` regardless of
  correction confidence.
- Recovery from `HUMAN_DOMINANT` passes through `SHARED`; direct recovery to
  `AUTONOMOUS` is invalid.
- Operator context is recorded from v0.1 even before it affects behavior.
- Research thresholds live in YAML; provisional values remain explicitly
  documented and separate from baseline navigation parameters.

The detailed contract is maintained in `docs/specs`.

## Dual fidelity and multiple domains

The additive [multi-domain simulation design](multi-domain-simulation.md)
describes the implemented ROS-free `nudge_core` library, `nudge_2d` backend,
shared v1 scenario schema, objective registry, profile compatibility, versioned
logging additions, and future physics boundaries. It extends the navigation
specification without assigning the unresolved HRI thresholds or introducing
a second correction classifier, confidence estimator, or FSM.
