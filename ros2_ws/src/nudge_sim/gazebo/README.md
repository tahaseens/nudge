# Gazebo Harmonic backend

This directory contains all Gazebo-specific systems, sensors, bridges, worlds,
and launch code. `nudge_ugv.gazebo.xacro` wraps the simulator-agnostic robot
description with Gazebo Harmonic systems. `bridge.yaml` exposes only standard
ROS 2 transport topics to the rest of the stack.

`usar_baseline_01` is deliberately lightweight: primitive walls, a central
blocking structure, two routes, two goal markers, and a route-choice region.
Decorative colored floor markers are not obstacles in the static map.

Core Nudge packages must not depend on this directory.
