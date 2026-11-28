# nudge_environment

Boundary for the spatial environmental-confidence/knowledge model. The map
ROS representation and knowledge-asymmetry behavior remain open design decisions.
The ROS-free `nudge_core.fields` library now implements independent scalar
layers, semantic objects, and collision truth for the 2D research backend.
ROS consumers may reuse it; it does not reinterpret the Nav2 occupancy map as
environmental confidence or implement sensing/human knowledge.
