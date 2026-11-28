import os
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path


SOURCE_DIR = Path(os.environ["NUDGE_SIM_SOURCE_DIR"])
XACRO = SOURCE_DIR / "gazebo" / "urdf" / "nudge_ugv.gazebo.xacro"


def test_gazebo_wrapper_expands_with_required_systems_and_sensors():
    result = subprocess.run(
        ["xacro", str(XACRO)], check=True, capture_output=True, text=True
    )
    robot = ET.fromstring(result.stdout)
    plugins = {plugin.attrib["name"] for plugin in robot.findall(".//plugin")}
    sensors = {sensor.attrib["name"] for sensor in robot.findall(".//sensor")}

    assert "gz::sim::systems::DiffDrive" in plugins
    assert "gz::sim::systems::JointStatePublisher" in plugins
    assert "nudge_lidar" in sensors
    assert "nudge_imu" in sensors


def test_diff_drive_topics_and_tf_frames_are_explicit():
    result = subprocess.run(
        ["xacro", str(XACRO)], check=True, capture_output=True, text=True
    )
    robot = ET.fromstring(result.stdout)
    diff_drive = next(
        plugin
        for plugin in robot.findall(".//plugin")
        if plugin.attrib["name"] == "gz::sim::systems::DiffDrive"
    )

    assert diff_drive.findtext("topic") == "cmd_vel"
    assert diff_drive.findtext("odom_topic") == "odom"
    assert diff_drive.findtext("tf_topic") == "tf"
    assert diff_drive.findtext("frame_id") == "odom"
    assert diff_drive.findtext("child_frame_id") == "base_footprint"
