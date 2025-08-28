#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    pkg_name = 'puzzlebot_sim'
    a_star_pkg_name = 'a_star_map_publisher'
    urdf_file_name = 'puzzlebot.urdf'

    # --- URDF path ---
    urdf_path = os.path.join(
        get_package_share_directory(pkg_name),
        'urdf',
        urdf_file_name
    )
    with open(urdf_path, 'r') as urdf_file:
        robot_description = urdf_file.read()

    # --- Map path for A* planning ---
    a_star_map_file = 'mapa_slam.yaml'
    a_star_map_path = os.path.join(
        get_package_share_directory(a_star_pkg_name),
        'maps',
        a_star_map_file
    )

    # --- RViz config path ---
    rviz_config_file = os.path.join(
        get_package_share_directory(pkg_name),
        'rviz',
        'puzzlebot_rviz.rviz'
    )

    # --- Robot State Publisher ---
    robot_state_pub_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}]
    )

    # --- Static TF: camera_base_link -> camera ---
    static_tf_camera_node = Node(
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

    # --- Fixed Static TF: map -> odom (identity transform) ---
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

    # --- Joint State Publisher ---
    joint_state_pub_node = Node(
        package=pkg_name,
        executable='joint_state_pub',
        name='joint_state_pub_node',
        output='screen'
    )

    # --- Real Robot Localization (Kalman Filter with ArUco) ---
    # Note: Kalman filter does its own odometry calculation from encoders
    # and fuses with ArUco corrections to publish corrected /odom
    kalman_node = Node(
        package=pkg_name,
        executable='kalman_filter_node',
        name='ekf_localisation_node',
        output='screen'
    )

    # --- Real Robot Encoders ---
    # Note: For real robot, encoder velocities should come from hardware driver
    # that publishes to /VelocityEncR and /VelocityEncL topics
    # Remove kinematic model as it only simulates encoders from cmd_vel

    # --- Map Publisher for A* Planning ---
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

    # --- A* Path Planner ---
    a_star_node = Node(
        package=a_star_pkg_name,
        executable='a_star_node',
        name='a_star_planner',
        output='screen',
    )

    # --- Path Follower (Pure Pursuit) ---
    path_follower_node = Node(
        package=a_star_pkg_name,
        executable='path_follower_node',
        name='path_follower_node',
        parameters=[{
            'lookahead_distance':   0.1,
            'path_tolerance':       0.10,
            'update_frequency':     15.0,
            'max_linear_velocity':  0.1,
            'max_angular_velocity': 0.15,
            'kp_angular':           0.8,
            'kp_linear':            0.30
        }],
        output='screen'
    )

    # --- ArUco Detection for Real Robot ---
    aruco_node = Node(
        package='aruco_opencv',
        executable='aruco_tracker_autostart',
        name='aruco_tracker_autostart_node',
        output='screen',
        prefix=['taskset -c 2,3'],
        parameters=[{
            'cam_base_topic': 'video_source/raw',
            'marker_size': 0.095,
            'marker_dict': '4X4_50',
            'output_frame': 'camera_base_link',
            'use_intra_process_comms': True,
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
        remappings=[
            ('/video_source/camera_info', '/camera1/camera_info')
        ]
    )

    # --- Camera Launch (Real Robot) ---
    # Include the camera launch file with header_frame parameter
    try:
        puzzlebot_ros_pkg = get_package_share_directory('puzzlebot_ros')
        camera_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                os.path.join(puzzlebot_ros_pkg, 'launch', 'camera_jetson.launch.py')
            ]),
            launch_arguments={'header_frame': 'camera'}.items()
        )
    except:
        # Fallback if puzzlebot_ros package not found
        print("Warning: puzzlebot_ros package not found. Camera launch not included.")
        camera_launch = None

    # --- RViz Visualization ---
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file]
    )

    # Build launch description
    launch_nodes = [
        robot_state_pub_node,
        static_tf_camera_node,
        static_tf_map_to_odom,
        joint_state_pub_node,
        kalman_node,                    # Real robot localization
        map_publisher_node,             # A* functionality
        a_star_node,                    # A* functionality
        path_follower_node,             # A* functionality
        aruco_node,                     # Real robot ArUco detection
        rviz_node,                      # Visualization
    ]

    # Add camera launch if available
    if camera_launch is not None:
        launch_nodes.insert(0, camera_launch)  # Add camera first

    return LaunchDescription(launch_nodes)