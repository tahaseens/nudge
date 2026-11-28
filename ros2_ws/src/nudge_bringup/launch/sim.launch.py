from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from nudge_bringup.launch_validation import validate_sim_backend


def _validate_backend(context):
    validate_sim_backend(LaunchConfiguration("sim_backend").perform(context))
    return []


def generate_launch_description():
    use_rviz = LaunchConfiguration("use_rviz")
    use_nav2 = LaunchConfiguration("use_nav2")
    world = LaunchConfiguration("world")
    map_file = LaunchConfiguration("map")
    nav2_params = LaunchConfiguration("nav2_params")
    rviz_config = LaunchConfiguration("rviz_config")

    default_world = PathJoinSubstitution(
        [FindPackageShare("nudge_sim"), "gazebo", "worlds", "usar_baseline_01.sdf"]
    )
    default_map = PathJoinSubstitution(
        [FindPackageShare("nudge_sim"), "gazebo", "maps", "usar_baseline_01.yaml"]
    )
    default_nav2_params = PathJoinSubstitution(
        [FindPackageShare("nudge_bringup"), "nav2", "nav2_params.yaml"]
    )
    default_rviz_config = PathJoinSubstitution(
        [FindPackageShare("nudge_bringup"), "rviz", "nudge_nav2.rviz"]
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("nudge_sim"), "gazebo", "launch", "gazebo.launch.py"]
            )
        ),
        launch_arguments={"world": world}.items(),
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("nav2_bringup"), "launch", "bringup_launch.py"]
            )
        ),
        condition=IfCondition(use_nav2),
        launch_arguments={
            "slam": "false",
            "map": map_file,
            "use_sim_time": "true",
            "params_file": nav2_params,
            "autostart": "true",
            "use_composition": "false",
            "use_respawn": "false",
            "use_localization": "true",
        }.items(),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "sim_backend",
                default_value="gazebo",
                choices=["gazebo"],
                description="Simulation backend. Isaac Sim is not implemented.",
            ),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("use_nav2", default_value="true"),
            DeclareLaunchArgument("world", default_value=default_world),
            DeclareLaunchArgument("map", default_value=default_map),
            DeclareLaunchArgument("nav2_params", default_value=default_nav2_params),
            DeclareLaunchArgument("rviz_config", default_value=default_rviz_config),
            OpaqueFunction(function=_validate_backend),
            gazebo,
            nav2,
            rviz,
        ]
    )
