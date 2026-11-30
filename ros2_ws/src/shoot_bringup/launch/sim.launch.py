from pathlib import Path
import shlex

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    bringup_share = Path(get_package_share_directory("shoot_bringup"))
    model_share = Path(get_package_share_directory("abot_model"))
    urdf_file = model_share / "urdf" / "abot_model.urdf"
    headless = LaunchConfiguration("headless").perform(context).lower() == "true"
    scan_source = LaunchConfiguration("scan_source").perform(context).lower()
    render_engine = LaunchConfiguration("render_engine").perform(context).lower()
    if scan_source not in {"map", "gazebo"}:
        raise RuntimeError("scan_source must be 'map' or 'gazebo'")
    if render_engine not in {"ogre", "ogre2"}:
        raise RuntimeError("render_engine must be 'ogre' or 'ogre2'")
    if scan_source == "gazebo" and render_engine != "ogre2":
        raise RuntimeError("The Gazebo GPU lidar path requires render_engine:=ogre2")
    model_file = model_share / ("model.sdf" if scan_source == "map" else "model_gazebo.sdf")
    world_file = bringup_share / "worlds" / "shoot_world_{}.sdf".format(render_engine)

    gz_args = "-r {} {}".format(
        "-s --headless-rendering" if headless else "",
        shlex.quote(str(world_file)),
    ).strip()
    gz_launch = Path(get_package_share_directory("ros_gz_sim")) / "launch" / "gz_sim.launch.py"

    description = urdf_file.read_text(encoding="utf-8-sig")
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        parameters=[{"robot_description": description, "use_sim_time": True}],
        output="screen",
    )
    joint_state_publisher = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        parameters=[{"use_sim_time": True}],
        output="screen",
    )
    bridge_args = [
        "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
        "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
        "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
        "/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
        "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
        "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
    ]
    if scan_source == "gazebo":
        bridge_args.append("/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan")

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ros_gz_bridge",
        arguments=bridge_args,
        parameters=[{"use_sim_time": True}],
        output="screen",
    )
    shoot_sim = Node(
        package="shoot_bringup",
        executable="shoot_sim.py",
        name="shoot_sim",
        output="screen",
    )
    gz_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gz_launch)),
        launch_arguments={
            "gz_args": gz_args,
            "on_exit_shutdown": "true",
        }.items(),
    )
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_abot",
        arguments=[
            "-world", "shoot_world",
            "-file", str(model_file),
            "-name", "abot",
            "-x", "0.0",
            "-y", "0.0",
            "-z", "0.020",
        ],
        output="screen",
    )
    map_scan = Node(
        package="shoot_bringup",
        executable="map_scan.py",
        name="static_map_scan",
        parameters=[
            {
                "use_sim_time": True,
                "map_yaml": str(bringup_share / "maps" / "shoot.yaml"),
            }
        ],
        output="screen",
    )

    actions = [
        SetEnvironmentVariable("GZ_PARTITION", "shoot_zhou_ws_jazzy"),
        bridge,
        robot_state_publisher,
        joint_state_publisher,
        shoot_sim,
        gz_server,
        TimerAction(period=5.0, actions=[spawn]),
    ]
    if scan_source == "map":
        actions.append(map_scan)
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "headless",
            default_value="true",
            description="Run Gazebo without its GUI while retaining server-side sensor rendering",
        ),
        DeclareLaunchArgument(
            "scan_source",
            default_value="map",
            description="Laser scan input: map ray-cast for this simulation, or Gazebo GPU lidar",
        ),
        DeclareLaunchArgument(
            "render_engine",
            default_value="ogre",
            description="Gazebo sensor renderer: ogre for VM compatibility or ogre2 for GPU lidar",
        ),
        OpaqueFunction(function=launch_setup),
    ])
