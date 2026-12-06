"""A* 规划/跟随/桥的部署入口；默认全部关闭，不接管飞控。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('goal_task_file', default_value=''),
        DeclareLaunchArgument('goal_topic', default_value='/astar_planner/goal'),
        DeclareLaunchArgument('planner_enabled', default_value='true'),
        DeclareLaunchArgument('follower_enabled', default_value='false'),
        DeclareLaunchArgument('bridge_enabled', default_value='false'),
        DeclareLaunchArgument('allow_flight', default_value='false'),
        DeclareLaunchArgument('mission_enable_topic',
                              default_value='/mission/astar_enable'),
        DeclareLaunchArgument('collision_topic',
                              default_value='/sensor/collision'),
        DeclareLaunchArgument('heartbeat_topic',
                              default_value='/flight_heartbeat'),
        DeclareLaunchArgument('require_heartbeat', default_value='true'),
        DeclareLaunchArgument('heartbeat_timeout_s', default_value='2.0'),
        DeclareLaunchArgument('bridge_output_topic',
                              default_value='/velocity_arbiter/astar_cmd'),
        DeclareLaunchArgument('plan_rate_hz', default_value='1.0'),
        DeclareLaunchArgument('max_speed_mps', default_value='0.3'),
        DeclareLaunchArgument('max_active_s', default_value='10.0'),
    ]
    return LaunchDescription(args + [
        Node(package='planner', executable='astar_planner',
             name='astar_planner', output='screen',
             parameters=[{
                 'goal_task_file': LaunchConfiguration('goal_task_file'),
                 'goal_topic': LaunchConfiguration('goal_topic'),
                 'plan_rate_hz': LaunchConfiguration('plan_rate_hz'),
             }]),
        Node(package='planner', executable='astar_follower',
             name='astar_follower', output='screen',
             parameters=[{
                 'enabled': LaunchConfiguration('follower_enabled'),
                 'mission_enable_topic': LaunchConfiguration(
                     'mission_enable_topic'),
                 'max_speed_mps': LaunchConfiguration('max_speed_mps'),
             }]),
        Node(package='planner', executable='astar_velocity_bridge',
             name='astar_velocity_bridge', output='screen',
             parameters=[{
                 'enabled': LaunchConfiguration('bridge_enabled'),
                 'allow_flight': LaunchConfiguration('allow_flight'),
                 'mission_enable_topic': LaunchConfiguration(
                     'mission_enable_topic'),
                 'collision_topic': LaunchConfiguration('collision_topic'),
                 'heartbeat_topic': LaunchConfiguration('heartbeat_topic'),
                 'require_heartbeat': LaunchConfiguration('require_heartbeat'),
                 'heartbeat_timeout_s': LaunchConfiguration(
                     'heartbeat_timeout_s'),
                 'output_topic': LaunchConfiguration('bridge_output_topic'),
                 'max_speed_mps': LaunchConfiguration('max_speed_mps'),
                 'max_active_s': LaunchConfiguration('max_active_s'),
             }]),
    ])
