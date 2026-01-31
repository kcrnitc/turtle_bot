#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    
    # Get package paths
    turtle_search_share = get_package_share_directory('turtle_search')
    turtlebot3_gazebo_share = get_package_share_directory('turtlebot3_gazebo')
    
    # Launch Gazebo with empty world
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('gazebo_ros'),
                'launch',
                'gazebo.launch.py'
            ])
        ]),
        launch_arguments={
            'world': PathJoinSubstitution([
                FindPackageShare('turtlebot3_gazebo'),
                'worlds',
                'empty_world.world'
            ])
        }.items()
    )
    
    # Get URDF via xacro using simple_burger_clean.urdf
    robot_description_content = Command([
        'xacro ', 
        PathJoinSubstitution([
            FindPackageShare('turtle_search'),
            'urdf',
            'simple_burger_clean.urdf'
        ])
    ])
    
    # Robot State Publisher for our custom robot
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_content
        }]
    )
    
    # Spawn our custom TurtleBot3 with camera
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_entity',
        arguments=[
            '-entity', 'turtlebot3_burger_clean',
            '-topic', '/robot_description',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.0'
        ],
        output='screen'
    )
    
    
    # Red Ball Spawner Service
    red_ball_spawner = Node(
        package='turtle_search',
        executable='spawn_red_balls_service.py',
        name='red_ball_spawner',
        output='screen'
    )
    
    # Camera + LiDAR Red Ball Detector with Distance-Based Stopping (0.5m threshold)
    lidar_red_ball_detector = Node(
        package='turtle_search',
        executable='lidar_red_ball_detector.py',
        name='lidar_red_ball_detector',
        output='screen',
        parameters=[{
            'stop_distance': 0.5,      # Distance-based stopping at 0.5m
            'max_speed': 0.2,          # Controlled approach speed
            'use_camera': True,        # Enable camera-based ball detection
            'allow_revisits': True     # Allow revisiting balls
        }]
    )
    
    return LaunchDescription([
        gazebo_launch,
        robot_state_publisher,
        spawn_robot,
        red_ball_spawner,
        lidar_red_ball_detector
    ])
