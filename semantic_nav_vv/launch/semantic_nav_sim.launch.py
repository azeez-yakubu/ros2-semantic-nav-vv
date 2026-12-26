import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    vv_share = get_package_share_directory('semantic_nav_vv')
    control_share = get_package_share_directory('semantic_nav_control')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')

    world_file = os.path.join(vv_share, 'worlds', 'apartment_world.sdf')
    rviz_config = os.path.join(control_share, 'rviz', 'semantic_nav.rviz')

    use_rviz = LaunchConfiguration('use_rviz')
    gui = LaunchConfiguration('gui')

    return LaunchDescription([
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Set to false for headless CI V&V tests'
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz2 alongside Gazebo'
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_ros_share, 'launch', 'gazebo.launch.py')
            ),
            launch_arguments={
                'world': world_file,
                'gui': gui,
            }.items(),
        ),
        Node(
            package='semantic_perception_cpp',
            executable='semantic_detector_node',
            name='semantic_detector_node',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
        Node(
            package='semantic_nav_control',
            executable='semantic_safety_supervisor',
            name='semantic_safety_supervisor',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(use_rviz),
            output='screen',
        ),
    ])
