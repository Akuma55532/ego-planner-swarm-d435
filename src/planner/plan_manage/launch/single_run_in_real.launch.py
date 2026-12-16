import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory('ego_planner'), 'launch')
    defaults = {
        'drone_id': '0',
        'pos_cmd_topic': '/planning/pos_cmd',
        'use_bridge': 'true',
        'use_rviz': 'false',
        'next_drone_ip': '192.168.0.208',
        'local_ip': '192.168.0.207',
        'multicast_ip': '224.0.0.255',
        'udp_port': '8091',
    }
    arguments = [DeclareLaunchArgument(name, default_value=value)
                 for name, value in defaults.items()]
    # Included launch arguments share this launch context.
    drone_id = LaunchConfiguration('drone_id', default='0')
    planner = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'advanced_param_real.launch.py')),
    )
    trajectory_server = Node(
        package='ego_planner', executable='traj_server',
        name=['drone_', drone_id, '_traj_server'], output='screen',
        remappings=[
            ('planning/bspline', ['drone_', drone_id, '_planning/bspline']),
            ('position_cmd', LaunchConfiguration('pos_cmd_topic')),
        ],
        parameters=[{'traj_server/time_forward': 1.0}],
    )

    waypoint_generator_node = Node(
        package='waypoint_generator',
        executable='waypoint_generator',
        name='waypoint_generator',
        output='screen',
        parameters=[
            {'waypoint_type': 'manual-lonely-waypoint'}
        ],
        remappings=[
            ('odom', LaunchConfiguration('odom_topic')),
            ('goal', '/move_base_simple/goal'),
            ('traj_start_trigger', '/traj_start_trigger'),
        ]
    )

    bridge_node = Node(
        package='rosmsg_tcp_bridge',
        executable='bridge_node',
        name=['drone_', drone_id, '_bridge_node'],
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_bridge')),
        parameters=[
            {'real_multicast': True},
            {'next_drone_ip': ParameterValue(LaunchConfiguration('next_drone_ip'), value_type=str)},
            {'local_ip': LaunchConfiguration('local_ip')},
            {'multicast_ip': LaunchConfiguration('multicast_ip')},
            {'drone_id': drone_id},
            {'odom_max_freq': 70.0},
            {'udp_port': ParameterValue(LaunchConfiguration('udp_port'), value_type=int)}
        ],
        remappings=[
            ('position_cmd', LaunchConfiguration('pos_cmd_topic')),
            ('planning/bspline', ['drone_', drone_id, '_planning/bspline']),
            ('my_odom', LaunchConfiguration('odom_topic'))
        ]
    )

    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', os.path.join(launch_dir, 'd435.rviz')],
        remappings=[
            ('/odom_global_001', LaunchConfiguration('odom_topic')),
            ('/camera/depth/image_rect_raw', LaunchConfiguration('depth_topic')),
            ('/local_map', ['drone_', drone_id, '_grid/grid_map/occupancy']),
            ('/local_obstacles', ['drone_', drone_id, '_grid/grid_map/occupancy_inflate']),
            ('/planned_path', ['drone_', drone_id, '_plan_vis/optimal_list']),
        ],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )
    return LaunchDescription([*arguments, planner, trajectory_server, waypoint_generator_node, bridge_node, rviz])
