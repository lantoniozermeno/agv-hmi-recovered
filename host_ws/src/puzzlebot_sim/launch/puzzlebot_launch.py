#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_name = 'puzzlebot_sim'
    urdf_file_name = 'puzzlebot.urdf'

    # --- URDF path ---
    urdf_path = os.path.join(
        get_package_share_directory(pkg_name),
        'urdf',
        urdf_file_name
    )
    with open(urdf_path, 'r') as urdf_file:
        robot_description = urdf_file.read()

    # --- Map path (YAML o DB3) ---
    map_file = 'mapa_ahorasideveritas3.yaml'
    map_path = os.path.join(
        get_package_share_directory(pkg_name),
        'maps',
        map_file
    )

    # --- RViz config path ---
    rviz_config_file = os.path.join(
        get_package_share_directory(pkg_name),
        'rviz',
        'puzzlebot_rviz.rviz'
    )

    # --- Nodo URDF a robot_state_publisher ---
    robot_state_pub_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}]
    )

    # --- Nodo TF estático: camera_base_link -> camera ---
    static_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_camera',
        arguments=[
            '0.0', '0.0', '0.0',  # x y z
            '0', '0', '0',        # yaw pitch roll
            'camera_base_link', 'camera'
        ],
        output='screen'
    )

    # --- Nodo publicador de estados de juntas ---
    joint_state_pub_node = Node(
        package=pkg_name,
        executable='joint_state_pub',
        name='joint_state_pub_node',
        output='screen'
    )

    # --- Nodo de odometría / localización ---
    localisation_node = Node(
        package=pkg_name,
        executable='localisation',
        name='localisation_node',
        output='screen'
    )
    
    kalman_node = Node(
        package=pkg_name,
        executable='kalman_filter_node',
        name='ekf_localisation_node',
        output = 'screen'
    )

    # --- Nodo de modelo cinemático ---
    kinematic_model_node = Node(
        package=pkg_name,
        executable='puzzlebot_kinematic_model',
        name='puzzlebot_kinematic_model_node',
        output='screen'
    )

    # --- Nodo Map Server (sin sim_time) ---
    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'yaml_filename': map_path}]
    )

    # --- Nodo Lifecycle Manager para map_server ---
    lifecycle_manager_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map_server',
        output='screen',
        parameters=[
            {'autostart': True},
            {'node_names': ['map_server']}
        ]
    )

    # --- Nodo publicador opcional de map_loader ---
    map_loader_node = Node(
        package=pkg_name,
        executable='map_loader_publisher',
        name='map_loader_publisher_node',
        output='screen'
    )

    # --- Nodo ArUco optimizado para publicar rápido ---
    aruco_node = Node(
        package='aruco_opencv',
        executable='aruco_tracker_autostart',
        name='aruco_tracker_autostart_node',
        output='screen',

        # 1) Prefix con 'taskset' para reservar dos cores de CPU
        prefix=['taskset -c 2,3'],

        # 2) Parámetros directos (Parameter Server)
        parameters=[{
            'cam_base_topic': 'video_source/raw',
            'marker_size': 0.095,
            'marker_dict': '4X4_50',
            'output_frame': 'camera_base_link',
            'use_intra_process_comms': True,

            # 3) QoS overrides para tópicos de cámara
            'ros__parameters': {
                'qos_overrides': {
                    '/video_source/raw': {
                        'history': 'keep_last',
                        'depth': 10,
                        'reliability': 'reliable',
                        'durability': 'volatile'
                    },
                    '/video_source/camera_info': {
                        'history': 'keep_last',
                        'depth': 10,
                        'reliability': 'reliable',
                        'durability': 'volatile'
                    }
                }
            }
        }],

        # 4) Remapeo directo del tópico /video_source/camera_info
        remappings=[
            ('/video_source/camera_info', '/camera1/camera_info')
        ]
    )

    # --- Nodo RViz con configuración personalizada ---
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file]
    )

    return LaunchDescription([
        robot_state_pub_node,
        static_tf_node,
        joint_state_pub_node,
        #localisation_node,
        #kinematic_model_node,
        #map_server_node,
        #lifecycle_manager_node,
        #map_loader_node,
        aruco_node,
        #rviz_node,
        kalman_node,
        
    ])
