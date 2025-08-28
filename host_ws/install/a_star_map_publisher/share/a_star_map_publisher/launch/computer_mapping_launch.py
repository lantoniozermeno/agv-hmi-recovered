#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    """
    Computer Mapping Launch File (Phase 1)
    
    RUNS ON COMPUTER - PHASE 1: Create initial map
    - SLAM Toolbox in mapping mode
    - RViz for visualization
    - NO ArUco verification (map->odom will be unstable)
    
    USE THIS TO:
    1. Drive around and create a good quality map
    2. Save the map when done
    3. Then switch to aruco verification phase
    """
    
    pkg_name = 'puzzlebot_sim'
    
    # --- RViz config path ---
    try:
        rviz_config_file = os.path.join(
            get_package_share_directory(pkg_name),
            'rviz',
            'puzzlebot_rviz.rviz'
        )
    except:
        rviz_config_file = None

    # --- SLAM Toolbox (Mapping Mode) ---
    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[{
            'use_scan_matching': True,
            'use_scan_barycenter': True,
            'minimum_travel_distance': 0.5,
            'minimum_travel_heading': 0.5,
            'scan_buffer_size': 10,
            'scan_buffer_maximum_scan_distance': 10.0,
            'link_match_minimum_response_fine': 0.1,
            'link_scan_maximum_distance': 1.5,
            'loop_search_maximum_distance': 3.0,
            'do_loop_closing': True,
            'loop_match_minimum_chain_size': 10,
            'loop_match_maximum_variance_coarse': 3.0,
            'loop_match_minimum_response_coarse': 0.35,
            'loop_match_minimum_response_fine': 0.45,
            'correlation_search_space_dimension': 0.5,
            'correlation_search_space_resolution': 0.01,
            'correlation_search_space_smear_deviation': 0.1,
            'loop_search_space_dimension': 8.0,
            'loop_search_space_resolution': 0.05,
            'loop_search_space_smear_deviation': 0.03,
            'more_processing_time': False,
            'enable_interactive_mode': True,
            'odom_frame': 'odom',
            'map_frame': 'map',
            'base_frame': 'base_footprint',
            'scan_topic': '/scan',
            'mode': 'mapping',  # MAPPING MODE - map->odom will change
            'debug_logging': False,
            'throttle_scans': 1,
            'transform_publish_period': 0.02,
            'map_update_interval': 5.0,
            'resolution': 0.05,
            'max_laser_range': 20.0,
            'minimum_time_interval': 0.5,
            'transform_timeout': 0.2,
            'tf_buffer_duration': 30.,
            'stack_size_to_use': 40000000,
            'enable_interactive_mode': True
        }]
    )

    # --- Map Saver ---
    map_saver_node = Node(
        package='nav2_map_server',
        executable='map_saver_server',
        name='map_saver',
        output='screen',
        parameters=[{
            'save_map_timeout': 5.0,
            'free_thresh_default': 0.25,
            'occupied_thresh_default': 0.65
        }]
    )

    launch_nodes = [
        slam_toolbox_node,              # SLAM mapping
        map_saver_node,                 # Map saving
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