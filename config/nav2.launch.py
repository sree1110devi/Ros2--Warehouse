from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from pathlib import Path


def generate_launch_description():
    config = Path(__file__).resolve().parent
    params = str(config / 'nav2.yaml')
    names = ['map_server', 'amcl', 'planner_server', 'controller_server', 'collision_monitor', 'bt_navigator']
    return LaunchDescription([
        DeclareLaunchArgument('map'),
        Node(package='nav2_map_server', executable='map_server',
             parameters=[params, {'yaml_filename': LaunchConfiguration('map')}]),
        Node(package='nav2_amcl', executable='amcl', parameters=[params]),
        Node(package='nav2_planner', executable='planner_server', parameters=[params]),
        Node(package='nav2_controller', executable='controller_server', parameters=[params],
             remappings=[('cmd_vel', '/stacker/nav_cmd')]),
        Node(package='nav2_collision_monitor', executable='collision_monitor', parameters=[params]),
        Node(package='nav2_bt_navigator', executable='bt_navigator',
             parameters=[params, {'default_nav_to_pose_bt_xml': str(config / 'navigate.xml')}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='stage4_manager',
             parameters=[params, {'autostart': True, 'node_names': names}]),
    ])
