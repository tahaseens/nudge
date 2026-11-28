# nudge_autonomy

Future simulator-agnostic Nav2 integration, assumed-goal state, objective/cost
management, and autonomy-confidence estimation. No ROS node behavior is implemented yet.
Shared hand-defined objective features and scenario goal assumptions now live
in repository-root `nudge_core`; `nudge_core.ros_adapter` converts standard
odometry, Twist, and PoseStamped messages without defining a second research
policy. Nav2 cost-layer integration and confidence estimation remain future work.
