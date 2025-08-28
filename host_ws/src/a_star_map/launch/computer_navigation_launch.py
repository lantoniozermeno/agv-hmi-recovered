#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    """
    Computer Navigation Launch File
    
    RUNS ON COMPUTER (Computation-heavy, latency tolerant):
    - A* path planning
    - Map processing
    - Path following
    - RViz visualization
    
    SUBSCRIBES TO (from PuzzleBot via network):
    - /odom (robot pose)
    - /aruco_detections (optional monitoring)
    
    PUBLISHES TO (to PuzzleBot via network):
    - /cmd_vel (movement commands)
    - /planned_path (for visualization)
    """
    
    a_star_pkg_name = 'a_star_map_publisher'
    puzzlebot_pkg_name = 'puzzlebot_sim'

    # --- Map path for A* planning ---
    a_star_map_file = 'mapa_slam.yaml'
    a_star_map_path = os.path.join(
        get_package_share_directory(a_star_pkg_name),
        'maps',
        a_star_map_file
    )

    # --- RViz config path ---
    rviz_config_file = os.path.join(
        get_package_share_directory(puzzlebot_pkg_name),
        'rviz',
        'puzzlebot_rviz.rviz'
    )

    # --- Static TF: map -> odom (Computer manages global frame) ---
    static_tf_map_to_odom = Node( 
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom_static_tf', 
        arguments=[
            '0.0', '0.0', '0.0',  # No translation offset
            '0.0', '0.0', '0.0',  # No rotation offset
            'map',                # Parent frame
            'odom'                # Child frame
        ],
        output='screen'
    )

    # --- Map Publisher for A* Planning (Computation Heavy) ---
    map_publisher_node = Node(
        package=a_star_pkg_name,
        executable='map_publisher',
        name='map_publisher',
        output='screen',
        parameters=[
            {'obstacle_dilation_radius_pixels': 2}, 
            {'map_yaml_file': a_star_map_path},
        ]
    )

    # --- A* Path Planner (Computation Heavy) ---
    a_star_node = Node(
        package=a_star_pkg_name,
        executable='a_star_node',
        name='a_star_planner',
        output='screen',
    )

    # --- Path Follower (Control Logic) ---
    path_follower_node = Node(
        package=a_star_pkg_name,
        executable='path_follower_node',
        name='path_follower_node',
        parameters=[{
            'lookahead_distance':   0.15,    # Increased for network latency
            'path_tolerance':       0.15,    # Increased tolerance
            'update_frequency':     10.0,    # Reduced frequency for network
            'max_linear_velocity':  0.08,    # Reduced for safety over network
            'max_angular_velocity': 0.12,    # Reduced for safety
            'kp_angular':           0.6,     # Reduced gains for stability
            'kp_linear':            0.25
        }],
        output='screen'
    )

    # --- RViz Visualization (Heavy GUI) ---
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file]
    )

    # --- Optional: Network Bridge Monitor ---
    # This node can monitor network latency and adjust parameters
    # network_monitor_node = Node(
    #     package='your_package',
    #     executable='network_monitor',
    #     name='network_monitor',
    #     output='screen'
    # )

    return LaunchDescription([
        static_tf_map_to_odom,          # Global frame management
        map_publisher_node,             # Heavy map processing
        a_star_node,                    # Heavy path planning
        path_follower_node,             # Control logic
        rviz_node,                      # Heavy visualization
        # network_monitor_node,         # Optional network monitoring
    ])