#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    """
    Computer ArUco Verification Launch File (Phase 2)
    
    RUNS ON COMPUTER - PHASE 2: ArUco position verification
    - SLAM Toolbox in localization mode (stable map->odom)
    - ArUco position verifier
    - RViz for visualization
    
    PREREQUISITES:
    1. Must have a saved map from Phase 1 (mapping)
    2. Load the map file path below
    
    USE THIS TO:
    1. Load existing map and localize robot
    2. Collect ArUco detection data with stable coordinate frames
    3. Generate corrected KNOWN_MARKERS positions
    """
    
    pkg_name = 'puzzlebot_sim'
    
    # --- Map file path (UPDATE THIS PATH) ---
    # You need to specify the path to your saved map from Phase 1
    map_yaml_file = os.path.expanduser("~/saved_maps/your_map.yaml")
    
    # --- RViz config path ---
    try:
        rviz_config_file = os.path.join(
            get_package_share_directory(pkg_name),
            'rviz',
            'puzzlebot_rviz.rviz'
        )
    except:
        rviz_config_file = None

    # --- Map Server (Load existing map) ---
    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'yaml_filename': map_yaml_file,
            'topic_name': 'map',
            'frame_id': 'map'
        }]
    )

    # --- Map Server Lifecycle Manager ---
    lifecycle_manager_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_mapserver',
        output='screen',
        parameters=[{
            'autostart': True,
            'node_names': ['map_server']
        }]
    )

    # --- SLAM Toolbox (Localization Mode) ---
    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[{
            'use_scan_matching': True,
            'use_scan_barycenter': True,
            'minimum_travel_distance': 0.1,  # More sensitive for localization
            'minimum_travel_heading': 0.1,
            'scan_buffer_size': 10,
            'scan_buffer_maximum_scan_distance': 10.0,
            'link_match_minimum_response_fine': 0.1,
            'link_scan_maximum_distance': 1.5,
            'loop_search_maximum_distance': 3.0,
            'do_loop_closing': False,  # Disable for localization
            'correlation_search_space_dimension': 0.5,
            'correlation_search_space_resolution': 0.01,
            'correlation_search_space_smear_deviation': 0.1,
            'more_processing_time': True,  # More accuracy for localization
            'enable_interactive_mode': True,
            'odom_frame': 'odom',
            'map_frame': 'map',
            'base_frame': 'base_footprint',
            'scan_topic': '/scan',
            'map_file_name': map_yaml_file,
            'mode': 'localization',  # LOCALIZATION MODE - stable map->odom
            'debug_logging': False,
            'throttle_scans': 1,
            'transform_publish_period': 0.02,
            'transform_timeout': 0.2,
            'tf_buffer_duration': 30.,
            'stack_size_to_use': 40000000,
            'enable_interactive_mode': True
        }]
    )

    # --- ArUco Position Verifier ---
    aruco_verifier_node = Node(
        package='puzzlebot_sim',
        executable='aruco_position_verifier',
        name='aruco_position_verifier',
        output='screen'
    )

    launch_nodes = [
        map_server_node,                # Load existing map
        lifecycle_manager_node,         # Manage map server lifecycle
        slam_toolbox_node,              # Localization on existing map
        aruco_verifier_node,            # ArUco verification with stable frames
    ]
    
    # Add RViz
    if rviz_config_file and os.path.exists(rviz_config_file):
        rviz_node = Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config_file]
        )
        launch_nodes.append(rviz_node)
    else:
        rviz_node = Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen'
        )
        launch_nodes.append(rviz_node)

    return LaunchDescription(launch_nodes)