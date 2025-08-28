import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, Path, Odometry
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Pose, Point # Importar Pose y Point explícitamente
from std_msgs.msg import Header
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import transforms3d.euler
import numpy as np
import math
from collections import deque 

# Asegúrate de que este import sea correcto y apunte a tu clase AStarPlanner
from a_star_map_publisher.a_star_planner import AStarPlanner

class AStarNode(Node):
    def __init__(self):
        super().__init__('a_star_node')
        self.get_logger().info('AStarNode has been started.')

        # QoS profile for map subscription and publication
        map_qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        # Subscribers
        self.map_subscriber = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            map_qos_profile
        )

        inflated_map_qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.inflated_map_publisher = self.create_publisher(OccupancyGrid, '/inflated_map', inflated_map_qos_profile)

        # Suscriptor para la pose del robot desde /odom
        self.odom_pose_subscriber = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_pose_callback,
            10 # default QoS
        )
        
        # Suscriptor para la pose inicial manual (ej. de RViz "2D Pose Estimate")
        self.initial_pose_subscriber = self.create_subscription(
            PoseWithCovarianceStamped,
            '/initialpose',
            self.manual_initial_pose_callback,
            10 
        )

        # Suscriptor para la pose objetivo (ej. de RViz "2D Goal Pose")
        self.goal_pose_subscriber = self.create_subscription(
            PoseStamped,
            '/move_base_simple/goal', # RViz default "2D Nav Goal" topic
            self.goal_pose_callback,
            10 # default QoS
        )
        
        # Also subscribe to custom goal topic for flexibility
        self.custom_goal_subscriber = self.create_subscription(
            PoseStamped,
            '/goal_pose', # Custom goal topic
            self.goal_pose_callback,
            10
        )

        # Publishers
        self.path_publisher = self.create_publisher(Path, '/planned_path', 10)

        # Internal state variables
        self.occupancy_grid = None # Stores the original OccupancyGrid message
        self.map_metadata = None   # Stores the OccupancyGridInfo part of the map
        self.inflated_map_data = None # Stores the inflated map as a 2D numpy array

        self.initial_pose = None       # Stores geometry_msgs/Pose from /odom
        self.manual_initial_pose = None # Stores geometry_msgs/Pose from /initialpose (user set)
        self.goal_pose = None          # Stores geometry_msgs/Pose from /goal_pose

        self.planner = None      # AStarPlanner instance

        self.map_received_once = False # Flag to ensure planner is initialized only once with the first map

        # Parameters for map inflation based on PuzzleBot dimensions
        # PuzzleBot is 30cm long x 25cm wide. Effective radius is half the width.
        self.robot_radius = 0.100 # meters (25cm / 2) - Ajustado a 0.125
        # Setting inflation_radius to just the robot_radius as discussed
        self.inflation_radius = self.robot_radius 
        self.get_logger().info(f'Inflation radius set to: {self.inflation_radius:.3f} meters.')

        # Timer para intentar una planificación inicial si todo está listo
        self.initial_planning_timer = self.create_timer(2.0, self.trigger_initial_planning)
        self.planning_triggered = False # Para asegurar que solo se intente una vez el trigger inicial


    def trigger_initial_planning(self):
        """
        Función llamada por el timer de un solo disparo para iniciar la planificación.
        Verifica que el mapa y la pose del robot estén disponibles.
        """
        if self.planning_triggered:
            return # Ya se intentó la planificación inicial

        if self.initial_pose is None and self.manual_initial_pose is None:
            self.get_logger().warn('[WAIT] Aún no se recibe la pose del robot (/odom o /initialpose) para la planificación inicial.')
            return

        if self.occupancy_grid is None or self.inflated_map_data is None:
            self.get_logger().warn('[WAIT] Aún no se recibe el mapa para la planificación inicial.')
            return
        
        # Si ya tenemos un objetivo, podemos intentar planificar
        if self.goal_pose is None:
             self.get_logger().info('[WAIT] Waiting for a goal pose to trigger initial planning.')
             return


        self.get_logger().info('[START] Attempting initial path planning...')
        self._try_to_plan_path()
        self.planning_triggered = True # Marcar como intentado
        self.initial_planning_timer.cancel() # Cancelar el timer para que no se repita
        self.get_logger().info('[DONE] Initial path planning triggered and timer cancelled.')


    def map_callback(self, msg):
        """
        Callback to receive the OccupancyGrid, process it (inflate), and update the planner.
        """
        # Only process if map is new or updated
        if self.occupancy_grid is None or self.occupancy_grid.header.stamp != msg.header.stamp:
            self.occupancy_grid = msg
            self.map_metadata = msg.info 

            # Convert 1D occupancy grid data to 2D numpy array for easier processing
            # Replace -1 (unknown) with 100 (occupied) for inflation purposes, assuming AStar treats 100 as obstacle
            grid_data_1d = np.array(msg.data, dtype=np.int8)
            grid_data_1d[grid_data_1d == -1] = 100 # Treat unknown as occupied for inflation

            # Reshape to 2D (height, width)
            original_map_2d = grid_data_1d.reshape((self.map_metadata.height, self.map_metadata.width))

            # Inflate the map using the BFS approach
            self.inflated_map_data = self.inflate_map(
                original_map_2d,
                self.map_metadata.resolution,
                self.inflation_radius
            )

            # Create and publish the inflated map as OccupancyGrid for visualization
            inflated_map_msg = OccupancyGrid()
            inflated_map_msg.header.frame_id = "map" # Ensure consistent frame_id
            inflated_map_msg.header.stamp = self.get_clock().now().to_msg()
            inflated_map_msg.info.resolution = self.map_metadata.resolution
            inflated_map_msg.info.width = self.map_metadata.width
            inflated_map_msg.info.height = self.map_metadata.height
            inflated_map_msg.info.origin.position.x = self.map_metadata.origin.position.x
            inflated_map_msg.info.origin.position.y = self.map_metadata.origin.position.y
            inflated_map_msg.info.origin.orientation = self.map_metadata.origin.orientation
            inflated_map_msg.data = self.inflated_map_data.flatten().tolist()
            self.inflated_map_publisher.publish(inflated_map_msg)

            self.get_logger().info(f"Inflated map published with radius {self.inflation_radius:.3f}m ({int(self.inflation_radius / self.map_metadata.resolution)} cells).")

            if not self.map_received_once:
                self.map_received_once = True
                self.get_logger().info("Map received for the first time! Initializing AStarPlanner.")
                self.planner = AStarPlanner(self.map_metadata, self.get_logger())
                self.get_logger().info(f"AStarPlanner initialized with map info (width, height, resolution): {self.map_metadata.width}, {self.map_metadata.height}, {self.map_metadata.resolution:.3f}")
            else:
                self.get_logger().info("Map updated.")
            
            # Si el mapa se actualiza, podríamos querer re-planificar si ya hay un objetivo establecido
            if self.goal_pose is not None:
                self._try_to_plan_path()


    def inflate_map(self, original_map_data, resolution, inflation_radius):
        """
        Inflates obstacles in the given occupancy grid data using BFS.
        Cells with value 100 are obstacles, 0 are free.
        """
        inflated_map = np.copy(original_map_data)

        # Convert inflation radius from meters to number of cells
        inflation_cells = int(inflation_radius / resolution)

        # Find all initially occupied cells (value 100)
        obstacle_rows, obstacle_cols = np.where(original_map_data == 100)

        q = deque()

        # Add all original obstacles to the queue to start BFS
        # Store as ((row, col), distance_from_original_obstacle_in_cells)
        for r, c in zip(obstacle_rows, obstacle_cols):
            q.append(((r, c), 0))

        # Set to keep track of visited cells to avoid re-processing
        visited = set([(r, c) for r, c in zip(obstacle_rows, obstacle_cols)])

        # 8-directional movements (including diagonals) for BFS
        dr = [-1, -1, -1, 0, 0, 1, 1, 1]
        dc = [-1, 0, 1, -1, 1, -1, 0, 1]

        map_height, map_width = inflated_map.shape

        while q:
            (r, c), dist = q.popleft()

            # Stop inflating if we've reached the desired inflation radius
            if dist >= inflation_cells:
                continue

            for i in range(len(dr)):
                nr, nc = r + dr[i], c + dc[i] # Coordinates of the neighbor cell

                # Check if the neighbor cell is within map bounds and not already visited
                if 0 <= nr < map_height and 0 <= nc < map_width and (nr, nc) not in visited:
                    # Only inflate cells that are currently free (0)
                    if inflated_map[nr, nc] == 0:
                        inflated_map[nr, nc] = 100 # Mark as inflated obstacle
                        visited.add((nr, nc))
                        # Add neighbor to queue with incremented distance
                        q.append(((nr, nc), dist + 1))

        self.get_logger().info(f'Map inflation BFS completed.')
        return inflated_map

    def odom_pose_callback(self, msg: Odometry):
        """
        Callback to receive the robot's pose from /odom (simulator).
        This will be the initial pose for planning if no manual pose is set.
        """
        # msg.pose.pose is a geometry_msgs/msg/PoseWithCovariance, which contains a Pose
        self.initial_pose = msg.pose.pose# Store the full Pose object
        self.get_logger().info(f'[ODOM_POSE] Current robot pose received: x={self.initial_pose.position.x:.2f}, y={self.initial_pose.position.y:.2f}')
        # No llamar a _try_to_plan_path aquí directamente, se llamará al recibir el goal o por el timer

    def manual_initial_pose_callback(self, msg: PoseWithCovarianceStamped):
        self.get_logger().info('*** Manual Initial pose callback triggered! ***')
        # msg is a PoseWithCovarianceStamped. It contains pose.pose (which is a Pose)
        self.manual_initial_pose = msg.pose.pose # Store the full Pose object
        self.get_logger().info(f'Manual Initial pose received: X={self.manual_initial_pose.position.x:.2f}, Y={self.manual_initial_pose.position.y:.2f}')
        # Llamar a _try_to_plan_path si ya hay un objetivo, o confiar en el timer/goal_pose_callback
        if self.goal_pose is not None:
            self._try_to_plan_path()

    def goal_pose_callback(self, msg: PoseStamped):
        self.get_logger().info('*** Goal pose callback triggered! ***')
        # msg is a PoseStamped. It contains a 'pose' attribute which is a geometry_msgs/msg/Pose
        self.goal_pose = msg.pose # CORRECT: Store the full Pose object
        self.get_logger().info(f'Goal pose received: X={self.goal_pose.position.x:.2f}, Y={self.goal_pose.position.y:.2f}')
        self._try_to_plan_path() # Crucial: planificar cuando se recibe un nuevo objetivo

    def _try_to_plan_path(self):
        """
        Attempts to plan a path if map, initial pose (from odom or manual), and goal pose are all available.
        """
        if self.planner is None: 
            self.get_logger().info('Waiting for AStarPlanner to be initialized with map data...')
            return

        # Prioritize the manual initial pose if it exists, otherwise use the odom pose
        current_start_pose = None
        if self.manual_initial_pose is not None:
            current_start_pose = self.manual_initial_pose
        elif self.initial_pose is not None:
            current_start_pose = self.initial_pose

        if current_start_pose is None:
            self.get_logger().warn('No initial pose available to plan from.')
            return

        if self.goal_pose is None:
            self.get_logger().warn('No goal pose available to plan to.')
            return

        if self.inflated_map_data is None:
            self.get_logger().warn('Inflated map data not available. Cannot plan path.')
            return

        self.get_logger().info('Planning path...')

        # Access x and y coordinates from the 'position' attribute of the Pose object
        start_x = current_start_pose.position.x 
        start_y = current_start_pose.position.y 

        goal_x = self.goal_pose.position.x
        goal_y = self.goal_pose.position.y

        # Convert to (x, y) tuples in meters for the planner
        start_coords_m = (start_x, start_y)
        goal_coords_m = (goal_x, goal_y)

        # Call the planner's plan_path method with the inflated map data
        path_in_meters = self.planner.plan_path(
            self.inflated_map_data, # Pass the inflated map data (numpy array)
            start_coords_m,
            goal_coords_m,
        )

        if path_in_meters:
            self._publish_path(path_in_meters)
            self.get_logger().info(f'Path found with {len(path_in_meters)} points and published.')
            # After successful planning, reset the manual initial pose and goal
            # This ensures a new planning run only occurs when new goals are set
            self.manual_initial_pose = None # Reset only the manual pose
            self.goal_pose = None # Reset the goal for a new planning request
        else:
            self.get_logger().warn('No path found by A* planner.')
            # Publish an empty path to clear the display in RViz if no path is found
            empty_path_msg = Path()
            empty_path_msg.header = Header()
            empty_path_msg.header.stamp = self.get_clock().now().to_msg()
            empty_path_msg.header.frame_id = (
                self.occupancy_grid.header.frame_id
                if self.occupancy_grid
                else 'map'
            )
            self.path_publisher.publish(empty_path_msg)

    def _publish_path(self, path_points_in_meters):
        """
        Publishes the calculated path as a nav_msgs/msg/Path message,
        including orientation for each point.
        """
        path_msg = Path()
        path_msg.header = Header()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = (
            self.occupancy_grid.header.frame_id
            if self.occupancy_grid
            else 'map'
        )

        for i in range(len(path_points_in_meters)):
            pose_stamped = PoseStamped()
            pose_stamped.header = path_msg.header

            # Position from A* planner (already in meters)
            pose_stamped.pose.position.x = path_points_in_meters[i][0]
            pose_stamped.pose.position.y = path_points_in_meters[i][1]
            pose_stamped.pose.position.z = 0.0 # 2D navigation

            # --- Add orientation based on the next point (or previous for the last) ---
            yaw = 0.0 # Default yaw if no next point or for single point path

            if len(path_points_in_meters) > 1:
                if i < len(path_points_in_meters) - 1:
                    # Calculate angle to the next point
                    dx = path_points_in_meters[i+1][0] - path_points_in_meters[i][0]
                    dy = path_points_in_meters[i+1][1] - path_points_in_meters[i][1]
                    yaw = math.atan2(dy, dx)
                else:
                    # For the last point, calculate yaw using the segment leading to it
                    dx = path_points_in_meters[i][0] - path_points_in_meters[i-1][0]
                    dy = path_points_in_meters[i][1] - path_points_in_meters[i-1][1]
                    yaw = math.atan2(dy, dx)

            # Convert yaw to quaternion (roll=0, pitch=0, yaw=yaw)
            q = transforms3d.euler.euler2quat(0, 0, yaw)
            pose_stamped.pose.orientation.x = q[1]
            pose_stamped.pose.orientation.y = q[2]
            pose_stamped.pose.orientation.z = q[3]
            pose_stamped.pose.orientation.w = q[0]

            path_msg.poses.append(pose_stamped)

        self.path_publisher.publish(path_msg)


def main(args=None):
    rclpy.init(args=args)
    a_star_node = AStarNode()
    rclpy.spin(a_star_node)
    a_star_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()