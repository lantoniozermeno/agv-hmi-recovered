import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    bug_tangent_pkg_name = 'bug_tangent_pkg'
    a_star_map_publisher_pkg_name = 'a_star_map_publisher' 
    puzzlebot_urdf_pkg_name = 'puzzlebot_sim' 

    bug_tangent_share_dir = get_package_share_directory(bug_tangent_pkg_name)
    a_star_map_publisher_share_dir = get_package_share_directory(a_star_map_publisher_pkg_name)
    puzzlebot_urdf_share_dir = get_package_share_directory(puzzlebot_urdf_pkg_name)

    map_yaml_file_arg = DeclareLaunchArgument(
        'map_yaml_file',
        default_value=os.path.join(a_star_map_publisher_share_dir, 'maps', 'mapa_slam.yaml'),
        description='Full path to the map YAML file'
    )
    # rviz_config_file_arg = DeclareLaunchArgument( # Commented out as requested
    #     'rviz_config_file',
    #     default_value=os.path.join(bug_tangent_share_dir, 'rviz', 'bug_tangent.rviz'),
    #     description='Full path to the RViz config file'
    # )

    urdf_file = os.path.join(puzzlebot_urdf_share_dir, 'urdf', 'puzzlebot_jetson_lidar.urdf')
    with open(urdf_file, 'r') as infp:
        robot_desc = infp.read()


    # Map Publisher Node
    map_publisher_node = Node(
        package=a_star_map_publisher_pkg_name, 
        executable='map_publisher',
        name='map_publisher',
        output='screen',
        parameters=[
            {'obstacle_dilation_radius_pixels': 2},
            {'map_yaml_file': LaunchConfiguration('map_yaml_file')},
        ]
    )

    # Robot Simulator Node 
    robot_simulator_node = Node(
        package=a_star_map_publisher_pkg_name, 
        executable='simple_robot_simulator',
        name='puzzlebot_simulator',
        output='screen',
        parameters=[
            {'wheel_radius': 0.05},
            {'wheelbase': 0.159},
            {'update_frequency': 50.0}
        ]
    )

    # Frame Publisher Node 
    frame_publisher_node = Node(
        package=a_star_map_publisher_pkg_name, 
        executable='frame_publisher_node',
        name='frame_publisher',
        output='screen',
    )

    # Cmd Vel to Encoders Node 
    cmd_vel_to_encoders_node = Node(
        package=a_star_map_publisher_pkg_name, 
        executable='cmd_vel_to_encoders_node',
        name='cmd_vel_to_encoders_node',
        output='screen',
    )

    #  ROS2 'robot_state_publisher'
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc}],
    )


    # Lidar Simulator Node
    lidar_simulator_node = Node(
        package=bug_tangent_pkg_name,
        executable='lidar_node',
        name='lidar_simulator',
        output='screen',
        parameters=[{
            'lidar_frame_id': 'lidar_base_link', #  URDF
            'min_angle': -1.57, # -90 degrees
            'max_angle': 1.57,  # +90 degrees
            'angle_increment': 0.0087, # Approx 0.5 degrees, 180 points for 90 deg range
            'range_min': 0.12,
            'range_max': 3.5,
            'scan_time': 0.1,
            'ray_step_size': 0.05
        }]
    )

    # Bug Tangent Algorithm Node
    bug_tangent_node = Node(
        package=bug_tangent_pkg_name,
        executable='bug_tangent_node',
        name='bug_tangent_controller',
        output='screen',
        parameters=[{
            'robot_radius': 0.10,
            'safety_distance': 0.1,
            'hit_threshold': 0.20, 
            'leave_threshold': 0.35, 
            'max_linear_velocity': 0.2,
            'max_angular_velocity': 0.2,
            'kp_ang': .8,
            'kp_lat': 3.5,
            'v_lin_obst': 0.1
        }]
    )

    # --- RViz2 Node (Commented out as requested) ---
    # rviz2_node = Node(
    #     package='rviz2',
    #     executable='rviz2',
    #     name='rviz2',
    #     output='screen',
    #     arguments=['-d', LaunchConfiguration('rviz_config_file')],
    # )

    return LaunchDescription([
        map_yaml_file_arg,
        # rviz_config_file_arg, # Commented out
        map_publisher_node,
        robot_simulator_node,
        cmd_vel_to_encoders_node,
        frame_publisher_node,
        robot_state_publisher_node,
        lidar_simulator_node,
        bug_tangent_node,
        # rviz2_node, # Commented out
    ])