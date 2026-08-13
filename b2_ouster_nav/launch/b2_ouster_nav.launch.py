from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare("b2_ouster_nav")

    use_sim_time = LaunchConfiguration("use_sim_time")
    nav2_params_file = LaunchConfiguration("nav2_params_file")
    map_yaml_file = LaunchConfiguration("map_yaml_file")
    localization_map_path = LaunchConfiguration("localization_map_path")
    localization_initial_pose = LaunchConfiguration("localization_initial_pose")
    sensor_hostname = LaunchConfiguration("sensor_hostname")
    publish_lidar_tf = LaunchConfiguration("publish_lidar_tf")
    lidar_x = LaunchConfiguration("lidar_x")
    lidar_y = LaunchConfiguration("lidar_y")
    lidar_z = LaunchConfiguration("lidar_z")
    lidar_yaw = LaunchConfiguration("lidar_yaw")
    lidar_pitch = LaunchConfiguration("lidar_pitch")
    lidar_roll = LaunchConfiguration("lidar_roll")

    config = lambda name: PathJoinSubstitution([pkg_share, "config", name])

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument(
                "nav2_params_file", default_value=config("nav2.yaml")
            ),
            DeclareLaunchArgument("map_yaml_file"),
            DeclareLaunchArgument("localization_map_path"),
            DeclareLaunchArgument("localization_initial_pose", default_value=""),
            DeclareLaunchArgument("sensor_hostname", default_value="192.168.123.66"),
            DeclareLaunchArgument("publish_lidar_tf", default_value="true"),
            DeclareLaunchArgument("lidar_x", default_value="0.34218"),
            DeclareLaunchArgument("lidar_y", default_value="0.0"),
            DeclareLaunchArgument("lidar_z", default_value="0.17851"),
            DeclareLaunchArgument("lidar_yaw", default_value="0.0"),
            DeclareLaunchArgument("lidar_pitch", default_value="0.0"),
            DeclareLaunchArgument("lidar_roll", default_value="0.0"),
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                output="screen",
                parameters=[
                    nav2_params_file,
                    {"use_sim_time": use_sim_time, "yaml_filename": map_yaml_file},
                ],
            ),
            Node(
                package="nav2_controller",
                executable="controller_server",
                name="controller_server",
                output="screen",
                parameters=[nav2_params_file, {"use_sim_time": use_sim_time}],
                remappings=[("cmd_vel", "/cmd_vel_nav")],
            ),
            Node(
                package="nav2_smoother",
                executable="smoother_server",
                name="smoother_server",
                output="screen",
                parameters=[nav2_params_file, {"use_sim_time": use_sim_time}],
            ),
            Node(
                package="nav2_planner",
                executable="planner_server",
                name="planner_server",
                output="screen",
                parameters=[nav2_params_file, {"use_sim_time": use_sim_time}],
            ),
            Node(
                package="nav2_behaviors",
                executable="behavior_server",
                name="behavior_server",
                output="screen",
                parameters=[nav2_params_file, {"use_sim_time": use_sim_time}],
            ),
            Node(
                package="nav2_bt_navigator",
                executable="bt_navigator",
                name="bt_navigator",
                output="screen",
                parameters=[nav2_params_file, {"use_sim_time": use_sim_time}],
            ),
            Node(
                package="nav2_waypoint_follower",
                executable="waypoint_follower",
                name="waypoint_follower",
                output="screen",
                parameters=[nav2_params_file, {"use_sim_time": use_sim_time}],
            ),
            Node(
                package="nav2_velocity_smoother",
                executable="velocity_smoother",
                name="velocity_smoother",
                output="screen",
                parameters=[nav2_params_file, {"use_sim_time": use_sim_time}],
                remappings=[
                    ("cmd_vel", "/cmd_vel_nav"),
                    ("cmd_vel_smoothed", "/cmd_vel_smoothed"),
                ],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_navigation",
                output="screen",
                parameters=[nav2_params_file, {"use_sim_time": use_sim_time}],
            ),
            Node(
                package="b2_ouster_nav",
                executable="ouster_self_filter",
                name="ouster_self_filter",
                output="screen",
                parameters=[config("ouster_self_filter.yaml"), {"use_sim_time": use_sim_time}],
            ),
            Node(
                package="nav2_collision_monitor",
                executable="collision_monitor",
                name="collision_monitor",
                output="screen",
                parameters=[config("collision_monitor.yaml"), {"use_sim_time": use_sim_time}],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_collision_monitor",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "autostart": True,
                        "node_names": ["collision_monitor"],
                    }
                ],
            ),
            Node(
                package="b2_ouster_nav",
                executable="sportmodestate_to_odom",
                name="sportmodestate_to_odom",
                output="screen",
                parameters=[config("b2_odom_bridge.yaml"), {"use_sim_time": use_sim_time}],
            ),
            Node(
                package="b2_ouster_nav",
                executable="ouster_sdk_localization_tf",
                name="ouster_sdk_localization_tf",
                output="screen",
                parameters=[
                    {
                        "source_url": sensor_hostname,
                        "map_path": localization_map_path,
                        "map_frame": "map",
                        "odom_frame": "odom",
                        "sensor_frame": "os_sensor",
                        "reuse_ports": False,
                        "do_not_reinitialize": False,
                        "no_auto_udp_dest": False,
                        "initial_pose": localization_initial_pose,
                    }
                ],
            ),
            Node(
                condition=IfCondition(publish_lidar_tf),
                package="tf2_ros",
                executable="static_transform_publisher",
                name="base_to_ouster_tf",
                output="screen",
                arguments=[
                    lidar_x,
                    lidar_y,
                    lidar_z,
                    lidar_yaw,
                    lidar_pitch,
                    lidar_roll,
                    "base_link",
                    "os_sensor",
                ],
            ),
        ]
    )
