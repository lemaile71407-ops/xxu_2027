"""Start Nav2 localization and navigation for the XXU robot."""


from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, LogInfo, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import (
    AndSubstitution, LaunchConfiguration, NotSubstitution, OrSubstitution, PathJoinSubstitution,
)
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from xxu_bringup.interfaces import interfaces
from xxu_bringup.navigation_parameters import nav2_parameters


def map_server_node(configured_params, map_file, use_sim_time, condition=None):
    """Construct the navigation map server."""
    return Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        condition=condition,
        parameters=[configured_params, {"yaml_filename": map_file, "use_sim_time": use_sim_time}],
    )



def navigation_server_nodes(selected_nav_params, nav2_common_remaps, contract):
    """Construct the Nav2 navigation servers without selecting localization."""
    return [
        Node(
            package="nav2_controller",
            executable="controller_server",
            output="screen",
            parameters=[selected_nav_params],
            remappings=nav2_common_remaps + [("cmd_vel", contract.topic("navigation.controller_output", relative=True))],
        ),
        Node(
            package="nav2_smoother",
            executable="smoother_server",
            name="smoother_server",
            output="screen",
            parameters=[selected_nav_params],
            remappings=nav2_common_remaps,
        ),
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[selected_nav_params],
            remappings=nav2_common_remaps,
        ),
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            parameters=[selected_nav_params],
            remappings=nav2_common_remaps + [("cmd_vel", contract.topic("navigation.controller_output", relative=True))],
        ),
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=[selected_nav_params],
            remappings=nav2_common_remaps,
        ),
        Node(
            package="nav2_waypoint_follower",
            executable="waypoint_follower",
            name="waypoint_follower",
            output="screen",
            parameters=[selected_nav_params],
            remappings=nav2_common_remaps,
        ),
        Node(
            package="nav2_velocity_smoother",
            executable="velocity_smoother",
            name="velocity_smoother",
            output="screen",
            parameters=[selected_nav_params],
            remappings=nav2_common_remaps + [("cmd_vel", contract.topic("navigation.controller_output", relative=True))],
        ),
        Node(
            package="xxu_bringup",
            executable="collision_monitor_main",
            name="collision_monitor",
            output="screen",
            parameters=[selected_nav_params],
            remappings=nav2_common_remaps,
        ),
    ]


def localization_lifecycle_manager(use_sim_time, autostart, localization_lifecycle_nodes, condition=None):
    """Construct the existing map/localization lifecycle manager."""
    return Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        output="screen",
        condition=condition,
        parameters=[{
            "use_sim_time": use_sim_time,
            "autostart": autostart,
            "node_names": localization_lifecycle_nodes,
        }],
    )


def wait_for_lifecycle_servers(context, names, managers):
    """Let discovery finish before the managers create their service clients."""
    from launch_ros.ros_adapters import get_ros_node
    node = get_ros_node(context)
    required = list(names)
    if IfCondition(LaunchConfiguration('use_map_server')).evaluate(context):
        required.append('map_server')
    services = dict(node.get_service_names_and_types())
    missing = [
        f'/{name}/{operation}' for name in required
        for operation, kind in [('get_state', 'GetState'), ('change_state', 'ChangeState')]
        if f'lifecycle_msgs/srv/{kind}' not in services.get(f'/{name}/{operation}', ())
    ]
    if not missing:
        return managers
    node.get_logger().info('Waiting for ' + ', '.join(missing), throttle_duration_sec=5.0)
    return [TimerAction(period=0.25, actions=[
        OpaqueFunction(function=wait_for_lifecycle_servers, args=[names, managers])])]


def generate_launch_description():
    contract = interfaces()
    bringup_share = FindPackageShare("xxu_bringup")

    use_sim_time = LaunchConfiguration("use_sim_time")
    map_file = LaunchConfiguration("map")
    params_file = LaunchConfiguration("params_file")
    rviz = LaunchConfiguration("rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    autostart = LaunchConfiguration("autostart")
    enable_localization = LaunchConfiguration("enable_localization")
    use_map_server = LaunchConfiguration("use_map_server")
    wait_for_tf_only = LaunchConfiguration("wait_for_tf_only")
    idle_scan = LaunchConfiguration("idle_scan")
    localization_mode = LaunchConfiguration("localization_mode")
    cmd_vel_in_topic = LaunchConfiguration("cmd_vel_in_topic")
    cmd_vel_out_topic = LaunchConfiguration("cmd_vel_out_topic")
    planner_tolerance = LaunchConfiguration("planner_tolerance")

    wait_for_localization = AndSubstitution(enable_localization, autostart)
    wait_for_tf = AndSubstitution(wait_for_tf_only, autostart)
    wait_for_startup = OrSubstitution(wait_for_localization, wait_for_tf)
    navigation_autostart = AndSubstitution(NotSubstitution(wait_for_startup), autostart)

    # Keep standalone Nav2 aligned with the complex_mapping Gazebo world.
    default_map = PathJoinSubstitution([bringup_share, "maps", "complex_map.yaml"])
    default_params = PathJoinSubstitution([bringup_share, "config", "nav2_navigation.yaml"])
    default_rviz_config = PathJoinSubstitution([bringup_share, "rviz", "navigation.rviz"])
    navigation_lifecycle_nodes = [
        "controller_server",
        "smoother_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
        "waypoint_follower",
        "velocity_smoother",
        "collision_monitor",
    ]

    nav2_common_remaps = [(contract.topic('system.tf'), "tf"), (contract.topic('system.tf_static'), "tf_static")]
    configured_params, selected_nav_params, _ = nav2_parameters(
        params_file, use_sim_time,
        get_package_share_directory("xxu_bringup"), mode="navigation",
        robot_geometry_file=LaunchConfiguration('robot_geometry_file'),
        extra_rewrites={
            "collision_monitor.ros__parameters.cmd_vel_in_topic": cmd_vel_in_topic,
            "collision_monitor.ros__parameters.cmd_vel_out_topic": cmd_vel_out_topic,
            "planner_server.ros__parameters.GridBased.tolerance": planner_tolerance,
        },
    )

    staged = LaunchConfiguration('stage_lifecycle')
    managers = [
        localization_lifecycle_manager(use_sim_time, autostart, ['map_server'],
                                       condition=IfCondition(use_map_server)),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "autostart": ParameterValue(navigation_autostart, value_type=bool),
                "node_names": navigation_lifecycle_nodes,
            }],
        ),
    ]
    manager_actions = [
        GroupAction(actions=managers, condition=IfCondition(NotSubstitution(staged))),
        OpaqueFunction(
            function=wait_for_lifecycle_servers,
            args=[navigation_lifecycle_nodes, managers],
            condition=IfCondition(staged)),
    ]
    return LaunchDescription([
        DeclareLaunchArgument('stage_lifecycle', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('robot_geometry_file', default_value=''),
        DeclareLaunchArgument('localization_mode', default_value='external',
                             choices=['external']),
        DeclareLaunchArgument('use_map_server', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('wait_for_tf_only', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument(
            "enable_localization",
            default_value="true",
            description="Use external localization readiness for automatic navigation activation",
        ),
        LogInfo(
            msg="Map navigation uses external localization state and TF (ZLIO/TDT).",
            condition=IfCondition(enable_localization),
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="Use simulation clock",
        ),
        DeclareLaunchArgument(
            "map",
            default_value=default_map,
            description="Full path to the map yaml file",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=default_params,
            description="Full path to the Nav2 parameters file",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="false",
            description="Start RViz",
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=default_rviz_config,
            description="Full path to the RViz navigation config file",
        ),
        DeclareLaunchArgument(
            "autostart",
            default_value="true",
            description="Automatically configure and activate lifecycle nodes",
        ),
        DeclareLaunchArgument(
            "idle_scan", default_value="false", choices=["false", "true"],
            description="Opt-in collision-checked Spin while navigation is idle",
        ),
        DeclareLaunchArgument(
            "cmd_vel_in_topic",
            default_value=contract.topic("navigation.smoothed_output", relative=True),
            description="Velocity input consumed by collision_monitor",
        ),
        DeclareLaunchArgument(
            "cmd_vel_out_topic",
            default_value=contract.topic('navigation.collision_output'),
            description="Collision-monitored velocity output",
        ),
        DeclareLaunchArgument(
            "planner_tolerance",
            default_value="1.0",
            description="Navfn endpoint tolerance in metres",
        ),
        GroupAction(
            actions=[
                map_server_node(configured_params, map_file, use_sim_time,
                                condition=IfCondition(use_map_server)),
                *navigation_server_nodes(selected_nav_params, nav2_common_remaps, contract),
                *manager_actions,
                Node(
                    package="xxu_bringup",
                    executable="nav2_navigation_startup.py",
                    name="nav2_navigation_startup",
                    output="screen",
                    condition=IfCondition(OrSubstitution(wait_for_startup, idle_scan)),
                    parameters=[{
                        "use_sim_time": use_sim_time,
                        "require_static_map": ParameterValue(
                            AndSubstitution(staged, use_map_server), value_type=bool),
                        "require_localization": ParameterValue(
                            OrSubstitution(wait_for_localization, NotSubstitution(wait_for_tf_only)),
                            value_type=bool),
                        "idle_scan": ParameterValue(idle_scan, value_type=bool),
                        "idle_scan_only": ParameterValue(NotSubstitution(wait_for_startup), value_type=bool),
                    }],
                ),
                Node(
                    package="rviz2",
                    executable="rviz2",
                    name="rviz2_navigation",
                    output="screen",
                    condition=IfCondition(rviz),
                    arguments=["-d", rviz_config],
                    parameters=[{"use_sim_time": use_sim_time}],
                ),
            ],
        ),
    ])
