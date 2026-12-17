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
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    world_file = os.path.join(vv_share, 'worlds', 'apartment_world.sdf')
    rviz_config = os.path.join(control_share, 'rviz', 'semantic_nav.rviz')

    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')

    gz_args = ['-r ', world_file]

    return LaunchDescription([
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run Gazebo headless (-s) for CI V&V tests'
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz2 alongside Gazebo'
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={'gz_args': gz_args}.items(),
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            ],
            output='screen',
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
