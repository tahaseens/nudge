from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = LaunchConfiguration("world")
    x_pose = LaunchConfiguration("x_pose")
    y_pose = LaunchConfiguration("y_pose")
    yaw = LaunchConfiguration("yaw")

    default_world = PathJoinSubstitution(
        [FindPackageShare("nudge_sim"), "gazebo", "worlds", "usar_baseline_01.sdf"]
    )
    robot_xacro = PathJoinSubstitution(
        [FindPackageShare("nudge_sim"), "gazebo", "urdf", "nudge_ugv.gazebo.xacro"]
    )
    bridge_config = PathJoinSubstitution(
        [FindPackageShare("nudge_sim"), "gazebo", "config", "bridge.yaml"]
    )
    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", robot_xacro]), value_type=str
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])
        ),
        launch_arguments={
            "gz_args": ["-r -v 3 ", world],
            "on_exit_shutdown": "true",
        }.items(),
    )

    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="nudge_gazebo_bridge",
        output="screen",
        arguments=["--ros-args", "-p", ["config_file:=", bridge_config]],
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-name", "nudge_ugv",
            "-topic", "robot_description",
            "-x", x_pose,
            "-y", y_pose,
            "-z", "0.02",
            "-Y", yaw,
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value=default_world),
            DeclareLaunchArgument("x_pose", default_value="-4.5"),
            DeclareLaunchArgument("y_pose", default_value="0.0"),
            DeclareLaunchArgument("yaw", default_value="0.0"),
            gazebo,
            state_publisher,
            bridge,
            TimerAction(period=2.0, actions=[spawn_robot]),
        ]
    )
