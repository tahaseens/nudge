"""Simulator-independent scenario, profile, field, and objective contracts.

Existing correction messages and C++ FSMs remain authoritative in ros2_ws.
No ROS, Gazebo, GUI, planner, or robot dynamics dependency belongs here.
"""

from .scenario import Scenario, ScenarioError, load_scenario
from .information import WorldGroundTruth, RobotKnowledge, HumanKnowledge, SharedPlanningState, RobotPlanningView

__all__ = ["Scenario", "ScenarioError", "load_scenario", "WorldGroundTruth", "RobotKnowledge",
           "HumanKnowledge", "SharedPlanningState", "RobotPlanningView"]
