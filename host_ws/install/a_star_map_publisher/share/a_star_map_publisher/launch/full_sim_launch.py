from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_name = 'a_star_map_publisher'
    puzzlebot_urdf_pkg_name = 'puzzlebot_sim' 

    pkg_share_dir = get_package_share_directory(pkg_name)
    puzzlebot_urdf_share_dir = get_package_share_directory(puzzlebot_urdf_pkg_name)

    map_yaml_file = os.path.join(
        pkg_share_dir,
        'maps',
        'mapa_slam.yaml' 
    )

    urdf_file = os.path.join(
        puzzlebot_urdf_share_dir, 
        'urdf',
        'puzzlebot_jetson_lidar.urdf' 
    )
    with open(urdf_file, 'r') as infp:
        robot_desc = infp.read()

    # Nodo de publicación de mapa
    map_publisher_node = Node(
        package=pkg_name,
        executable='map_publisher',
        name='map_publisher',
        output='screen',
        parameters=[
            {'obstacle_dilation_radius_pixels': 2}, 
            {'map_yaml_file': map_yaml_file},
        ]
    )

    # Kinematic Model Node
    kinematic_model = Node(
        package=pkg_name, 
        executable='puzzlebot_kinematic_model', 
        name='puzzlebot_kinematic_model',
        output='screen',
    )

    # Dead Reckoning (Odometría)
    dead_reckoning = Node(
        package=pkg_name,
        executable='localisation',
        name='localisation_node',
        output='screen',
    )

    # Frame Publisher (TF + joint states)
    frame_publisher = Node(
        package=pkg_name,
        executable='frame_publisher',
        name='frame_publisher',
        output='screen',
    )

    # (Opcional) Point Stabilisation Control
    point_stabilisation_control = Node(
        package=pkg_name,
        executable='point_stabilisation_control',
        name='point_stabilisation_control',
        output='screen',
    )

    # A* Planner Node
    a_star_node = Node(
        package=pkg_name,
        executable='a_star_node',
        name='a_star_planner',
        output='screen',
    )

    # Path Follower Node (si usas seguimiento de trayectorias)
    path_follower_node = Node(
        package=pkg_name,
        executable='path_follower_node',
        name='path_follower_node',          # usa el mismo nombre que en el código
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


    # Traductor de /cmd_vel → /VelocityEnc{R,L}
    cmd_vel_to_encoders_node = Node(
        package=pkg_name,                   # mismo paquete donde está el script
        executable='cmd_vel_to_encoders_node',
        name='cmd_vel_to_encoders_node',
        output='screen',
        parameters=[
            {'wheel_radius': 0.05},         # m   ─┐  estos tres valores
            {'wheel_base':  0.159},         # m    |  son los mismos que usa
            {'update_frequency': 20.0},     # Hz  ─┘  el propio nodo por defecto :contentReference[oaicite:0]{index=0}
        ]
    )

    # Map to odom transform should be identity (no offset) for proper path visualization
    # The robot starts at (0,0) in both map and odom frames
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

    # robot_state_publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc}],
    )

    return LaunchDescription([
        map_publisher_node,
        dead_reckoning,
        cmd_vel_to_encoders_node, 
        kinematic_model,
        #frame_publisher,
        #point_stabilisation_control,
        a_star_node,
        path_follower_node, 
        robot_state_publisher_node,
        static_tf_map_to_odom
    ])
