import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('maze_ai_project')
    world_path = os.path.join(pkg_share, 'worlds', 'fixed_maze.sdf')

    gz_sim_launch = os.path.join(
        get_package_share_directory('ros_gz_sim'),
        'launch',
        'gz_sim.launch.py'
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_sim_launch),
        launch_arguments={
            'gz_args': f'{world_path} -r -v 4'
        }.items()
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        ]
    )

    image_bridge = Node(
        package='ros_gz_image',
        executable='image_bridge',
        output='screen',
        arguments=['/camera'],
        parameters=[{'qos': 'sensor_data'}]
    )

    vision_node = TimerAction(
        period=4.0,
        actions=[
            Node(
                package='maze_ai_project',
                executable='vision_node',
                name='vision_node',
                output='screen',
                parameters=[{
                    'use_yolo': True,
                    'yolo_model_path': '',
                    'yolo_conf': 0.25,
                    'yolo_imgsz': 640,
                    'min_red_area_px': 500.0,
                }]
            )
        ]
    )

    planner_node = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='maze_ai_project',
                executable='mapping_planner_node',
                name='mapping_planner_node',
                output='screen'
            )
        ]
    )

    mission_node = TimerAction(
        period=6.0,
        actions=[
            Node(
                package='maze_ai_project',
                executable='mission_node',
                name='mission_node',
                output='screen'
            )
        ]
    )

    return LaunchDescription([
        gazebo,
        bridge,
        image_bridge,
        vision_node,
        planner_node,
        mission_node,
    ])