from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = Path(get_package_share_directory("shoot_bringup"))
    nav2_share = Path(get_package_share_directory("nav2_bringup"))
    sim_launch = bringup_share / "launch" / "sim.launch.py"
    vision_launch = Path(get_package_share_directory("shoot_vision_ros2")) / "launch" / "vision.launch.py"
    nav2_launch = nav2_share / "launch" / "bringup_launch.py"
    map_file = bringup_share / "maps" / "shoot.yaml"
    params_file = bringup_share / "config" / "nav2_params.yaml"
    rviz_file = nav2_share / "rviz" / "nav2_default_view.rviz"

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(sim_launch)),
        launch_arguments={
            "headless": LaunchConfiguration("headless"),
            "scan_source": LaunchConfiguration("scan_source"),
            "render_engine": LaunchConfiguration("render_engine"),
        }.items(),
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(nav2_launch)),
        launch_arguments={
            "map": str(map_file),
            "params_file": str(params_file),
            "use_sim_time": "true",
            "slam": "False",
            "autostart": "true",
            "use_composition": "False",
        }.items(),
    )
    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(vision_launch)),
        launch_arguments={
            "use_sim_time": "true",
            "clue_service": LaunchConfiguration("use_clue_vision"),
            "target_detection": "true",
            "calibrate_camera_info": "true",
            "illumination_preprocess": LaunchConfiguration("illumination_preprocess"),
            "simulation_mode": "true",
            "target_processing_rate": "10.0",
            "target_camera_info_topic": "/camera/camera_info",
        }.items(),
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", str(rviz_file)],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("scan_source", default_value="map"),
        DeclareLaunchArgument("render_engine", default_value="ogre"),
        DeclareLaunchArgument("use_clue_vision", default_value="false"),
        DeclareLaunchArgument("illumination_preprocess", default_value="true"),
        sim,
        vision,
        TimerAction(period=8.0, actions=[navigation]),
        rviz,
    ])
