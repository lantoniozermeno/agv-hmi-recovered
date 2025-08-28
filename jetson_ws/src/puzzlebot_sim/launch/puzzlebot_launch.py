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
    with open(urdf_path, 'r') as infp:
        robot_description = infp.read()

    # --- Nodo para publicar el URDF ---
    robot_state_pub_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    # --- Nodo para publicar joints y TF (joint_state_publisher) ---
    tf_publisher_node = Node(
        package=pkg_name,
        executable='joint_state_pub',
        name='joint_state_pub_node',
        output='screen'
    )

    # --- Nodo de localización / odometría ---
    localisation_node = Node(
        package=pkg_name,
        executable='localisation',
        name='localisation_node',
        output='screen'
    )

    # --- Nodo de modelo cinemático ---
    kinematic_model_node = Node(
        package=pkg_name,
        executable='puzzlebot_kinematic_model',
        name='puzzlebot_kinematic_model_node',
        output='screen'
    )

    # --- Nodo de control (point stabilization) ---
    control_node = Node(
        package=pkg_name,
        executable='point_stabilisation_control',
        name='control_node',
        output='screen'
    )

    # --- Nodo de RViz ---
    rviz_config_file = os.path.join(
        get_package_share_directory(pkg_name),
        'rviz',
        'puzzlebot_rviz.rviz'
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file]
    )

    # --- Nodo de SLAM Toolbox ---
    slam_mapping = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[{
            'use_sim_time': False  # Poner True si estás en simulación
        }]
    )

    # --- Nodo del LiDAR SLLIDAR ---
    lidar_node = Node(
        package='sllidar_ros2',
        executable='sllidar_a1_launch',
        name='sllidar_ros2',
        output='screen',
        parameters=[{
            'serial_port': '/dev/ttyUSB1'
        }]
    )

    # --- Nodo ArUco optimizado ---
    aruco_node = Node(
        package='aruco_opencv',
        executable='aruco_tracker_autostart',
        name='aruco_tracker_autostart_node',
        output='screen',

        # 1) Reservar CPU cores para el proceso ArUco
        prefix=['taskset -c 2,3'],

        # 2) Parámetros directos (Parameter Server) en lugar de --ros-args en arguments
        parameters=[{
            'cam_base_topic': 'video_source/raw',
            'marker_size': 0.1,
            'marker_dict': '4X4_50',
            'output_frame': 'camera_base_link',
            'use_intra_process_comms': True,  # reduce COPIAS de memoria si el nodo lo soporta

            # 3) QoS Overrides para tópicos de cámara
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

    # --- Nodo de cámara (ros_deep_learning/video_source) ---
    camera_node = Node(
        package='ros_deep_learning',
        executable='video_source',
        name='video_source',
        output='screen',
        parameters=[
            {"resource": "csi://0"},
            {"width": 1280},
            {"height": 720},
            {"codec": "unknown"},
            {"loop": 0},
            {"latency": 2000}
        ]
    )

    # --- Nodo de cámara_info_publisher ---
    camera_info_node = Node(
        package='camera_info_publisher',
        executable='camera_info_publisher',
        name='camera_info_publisher',
        output='screen',
        parameters=[
            {"camera_calibration_file": "file:///home/puzzlebot/.ros/jetson_cam.yaml"},
            {"frame_id": "camera"}
        ]
    )

    # --- Lista de todos los nodos a lanzar ---
    return LaunchDescription([
        # Publicación de URDF, joints y TF
        robot_state_pub_node,
        tf_publisher_node,

        # Nodo de cámara y su información
        camera_node,
        camera_info_node,

        # Localización y cinemática
        localisation_node,
        kinematic_model_node,
        #control_node,

        # SLAM y LiDAR
        #slam_mapping,
        #lidar_node,

        # Nodo ArUco
        #aruco_node,

        # Visualización en RViz
        #rviz_node
    ])
