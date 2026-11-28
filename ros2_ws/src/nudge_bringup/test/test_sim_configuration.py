import ast
import os
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

from nudge_bringup.launch_validation import validate_sim_backend


BRINGUP = Path(os.environ["NUDGE_BRINGUP_SOURCE_DIR"])
SIM = Path(os.environ["NUDGE_SIM_SOURCE_DIR"])
REPOSITORY = Path(os.environ["NUDGE_REPOSITORY_ROOT"])


def load_yaml(path):
    with path.open(encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def test_backend_validation_is_explicit():
    assert validate_sim_backend(" GAZEBO ") == "gazebo"
    with pytest.raises(ValueError, match="Isaac Sim is a future placeholder only"):
        validate_sim_backend("isaac")


def test_launch_files_exist_and_parse_as_python():
    launch_files = [
        BRINGUP / "launch" / "sim.launch.py",
        SIM / "gazebo" / "launch" / "gazebo.launch.py",
    ]
    for launch_file in launch_files:
        assert launch_file.is_file()
        ast.parse(launch_file.read_text(encoding="utf-8"), filename=str(launch_file))


def test_all_yaml_configuration_files_parse():
    yaml_files = list((REPOSITORY / "config").glob("*.yaml")) + [
        BRINGUP / "nav2" / "nav2_params.yaml",
        SIM / "gazebo" / "config" / "bridge.yaml",
        SIM / "gazebo" / "maps" / "usar_baseline_01.yaml",
    ]
    assert yaml_files
    for yaml_file in yaml_files:
        assert load_yaml(yaml_file) is not None, yaml_file


def test_bridge_exposes_standard_transport_contract():
    bridge = load_yaml(SIM / "gazebo" / "config" / "bridge.yaml")
    entries = {item["ros_topic_name"]: item for item in bridge}
    assert {"/clock", "/cmd_vel", "/odom", "/scan", "/tf", "/joint_states"} <= set(entries)
    assert entries["/cmd_vel"]["direction"] == "ROS_TO_GZ"
    for topic in ["/clock", "/odom", "/scan", "/tf", "/joint_states"]:
        assert entries[topic]["direction"] == "GZ_TO_ROS"


def test_nav2_limits_and_known_map_localization_contract():
    params = load_yaml(BRINGUP / "nav2" / "nav2_params.yaml")
    amcl = params["amcl"]["ros__parameters"]
    controller = params["controller_server"]["ros__parameters"]["FollowPath"]
    smoother = params["velocity_smoother"]["ros__parameters"]
    assert amcl["set_initial_pose"] is True
    assert amcl["initial_pose"]["x"] == -4.5
    assert controller["plugin"] == "dwb_core::DWBLocalPlanner"
    assert controller["max_vel_x"] <= 0.8
    assert controller["max_vel_theta"] <= 1.5
    assert smoother["max_velocity"][0] <= 0.8
    assert smoother["max_velocity"][2] <= 1.5
    assert "static_layer" in params["global_costmap"]["global_costmap"]["ros__parameters"]["plugins"]


def test_world_and_simulator_wrapper_are_well_formed_xml():
    world = ET.parse(SIM / "gazebo" / "worlds" / "usar_baseline_01.sdf")
    models = {model.attrib["name"] for model in world.findall(".//world/model")}
    assert {"ground", "central_blocker", "start_region", "branch_region", "goal_a", "goal_b"} <= models
    ET.parse(SIM / "gazebo" / "urdf" / "nudge_ugv.gazebo.xacro")


def test_static_map_shape_and_semantic_locations():
    pgm = SIM / "gazebo" / "maps" / "usar_baseline_01.pgm"
    tokens = [
        token
        for line in pgm.read_text(encoding="ascii").splitlines()
        if not line.startswith("#")
        for token in line.split()
    ]
    assert tokens[0] == "P2"
    width, height, maximum = map(int, tokens[1:4])
    pixels = list(map(int, tokens[4:]))
    assert (width, height, maximum) == (60, 50, 255)
    assert len(pixels) == width * height

    def pixel_at(x, y):
        column = int((x + 6.0) / 0.2)
        map_row = int((y + 5.0) / 0.2)
        image_row = height - 1 - map_row
        return pixels[image_row * width + column]

    assert pixel_at(-4.5, 0.0) == 254
    assert pixel_at(4.5, 2.5) == 254
    assert pixel_at(4.5, -2.5) == 254
    assert pixel_at(0.0, 0.0) == 0
