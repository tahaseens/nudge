import os
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path


SOURCE_DIR = Path(os.environ["NUDGE_DESCRIPTION_SOURCE_DIR"])
XACRO = SOURCE_DIR / "urdf" / "nudge_ugv.urdf.xacro"


def expanded_robot():
    result = subprocess.run(
        ["xacro", str(XACRO)], check=True, capture_output=True, text=True
    )
    return ET.fromstring(result.stdout)


def test_xacro_expands_with_required_links_and_joints():
    robot = expanded_robot()
    links = {link.attrib["name"] for link in robot.findall("link")}
    joints = {joint.attrib["name"] for joint in robot.findall("joint")}

    assert {
        "base_footprint",
        "base_link",
        "left_wheel_link",
        "right_wheel_link",
        "caster_link",
        "lidar_link",
        "imu_link",
    } <= links
    assert {
        "base_footprint_joint",
        "left_wheel_joint",
        "right_wheel_joint",
        "caster_joint",
        "lidar_joint",
        "imu_joint",
    } <= joints


def test_physical_links_have_positive_inertial_values():
    robot = expanded_robot()
    for link in robot.findall("link"):
        if link.attrib["name"] == "base_footprint":
            continue
        inertial = link.find("inertial")
        assert inertial is not None, link.attrib["name"]
        assert float(inertial.find("mass").attrib["value"]) > 0.0
        inertia = inertial.find("inertia").attrib
        assert float(inertia["ixx"]) > 0.0
        assert float(inertia["iyy"]) > 0.0
        assert float(inertia["izz"]) > 0.0


def test_differential_drive_geometry_and_axes():
    robot = expanded_robot()
    joints = {joint.attrib["name"]: joint for joint in robot.findall("joint")}
    left = joints["left_wheel_joint"]
    right = joints["right_wheel_joint"]

    left_y = float(left.find("origin").attrib["xyz"].split()[1])
    right_y = float(right.find("origin").attrib["xyz"].split()[1])
    assert abs((left_y - right_y) - 0.30) < 1.0e-9
    assert left.find("axis").attrib["xyz"] == "0 1 0"
    assert right.find("axis").attrib["xyz"] == "0 1 0"
    assert left.attrib["type"] == "continuous"
    assert right.attrib["type"] == "continuous"
