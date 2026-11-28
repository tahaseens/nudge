# nudge_sim

Owns simulator-specific assets and adapters. Gazebo Harmonic is the v0.1
backend. The `isaac/` directory is a future placeholder only; no Isaac Sim
implementation or dependency is included.

The lightweight 2D backend lives at repository-root `nudge_2d/`; it imports
`nudge_core/` and requires no ROS installation. Gazebo remains the 3D backend.
Shared scenarios/objectives and the future ROS adapter boundary are documented
in `docs/architecture/multi-domain-simulation.md`. No SDF generator or Nav2
Nudge cost layer is introduced by the 2D slice.
