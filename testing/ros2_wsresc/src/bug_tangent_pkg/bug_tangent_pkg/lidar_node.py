#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, OccupancyGrid
from std_msgs.msg import Header
import numpy as np
import math
from scipy.spatial.transform import Rotation as R

class FakeLaserScanPublisher(Node):
    def __init__(self):
        super().__init__('fake_laserscan_publisher')

        # --- Parameters for LaserScan ---
        self.declare_parameter('min_angle', -math.pi)       # Start angle of the scan (radians)
        self.declare_parameter('max_angle', math.pi)        # End angle of the scan (radians)
        self.declare_parameter('num_beams', 360)            # Number of beams in the scan
        self.declare_parameter('range_min', 0.1)            # Minimum range value (m)
        self.declare_parameter('range_max', 5.0)            # Maximum range value (m)
        self.declare_parameter('publish_rate', 20.0)        # Rate of scan publication (Hz)
        self.declare_parameter('base_frame', 'base_footprint') # Robot's base frame
        self.declare_parameter('laser_frame', 'lidar_base_link') # Frame for the simulated laser

        self.min_angle = self.get_parameter('min_angle').get_parameter_value().double_value
        self.max_angle = self.get_parameter('max_angle').get_parameter_value().double_value
        self.num_beams = self.get_parameter('num_beams').get_parameter_value().integer_value
        self.range_min = self.get_parameter('range_min').get_parameter_value().double_value
        self.range_max = self.get_parameter('range_max').get_parameter_value().double_value
        self.publish_rate = self.get_parameter('publish_rate').get_parameter_value().double_value
        self.base_frame = self.get_parameter('base_frame').get_parameter_value().string_value
        self.laser_frame = self.get_parameter('laser_frame').get_parameter_value().string_value

        # Calculated values for LaserScan
        self.angle_increment = (self.max_angle - self.min_angle) / (self.num_beams - 1)

        # --- Robot Pose from Odometry ---
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0 # Orientation in radians

        # --- Map Data ---
        self.map_grid = None  # Will store the OccupancyGrid data (1D array)
        self.map_info = None  # Will store MapMetaData (resolution, width, height, origin)
        self.map_received = False

        # --- Subscribers and Publishers ---
        self.odom_subscription = self.create_subscription(
            Odometry, 'odom', self.odom_callback, 10)
        self.map_subscription = self.create_subscription(
            OccupancyGrid, 'map', self.map_callback, 10)
        self.scan_publisher = self.create_publisher(LaserScan, 'scan', 10)

        # --- Timer for publishing scans ---
        self.timer = self.create_timer(1.0 / self.publish_rate, self.publish_fake_scan)

        self.get_logger().info("Fake LaserScan Publisher Node Started.")
        self.get_logger().info(f"Publishing scans at {self.publish_rate} Hz with {self.num_beams} beams.")

    def odom_callback(self, msg: Odometry):
        """Callback to receive and update robot's pose from Odometry."""
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y

        # Convert quaternion to Euler (yaw) using scipy
        orientation_q = msg.pose.pose.orientation
        r = R.from_quat([orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w])
        _, _, self.robot_yaw = r.as_euler('xyz') # Roll, Pitch, Yaw

    def map_callback(self, msg: OccupancyGrid):
        """Callback to receive and store map data."""
        self.map_grid = np.array(msg.data).reshape((msg.info.height, msg.info.width))
        self.map_info = msg.info
        self.map_received = True
        self.get_logger().info(f"Map received: {msg.info.width}x{msg.info.height}, resolution: {msg.info.resolution}")
        # Flip the map vertically if needed (common for PGM loaded origin conventions)
        # This flip must match how MapOverlayNode prepares the map for OccupancyGrid
        # MapOverlayNode already does np.flipud, so we might not need it here again
        # unless map data convention for raycasting is different.
        # For simplicity, let's assume map_grid directly reflects the published OccupancyGrid.

    def _world_to_map(self, x_world, y_world):
        """Converts world coordinates (meters) to map grid coordinates (pixels)."""
        if self.map_info is None:
            return None, None

        # Adjust for map origin
        x_map = (x_world - self.map_info.origin.position.x) / self.map_info.resolution
        y_map = (y_world - self.map_info.origin.position.y) / self.map_info.resolution

        # Check for rotation if map origin orientation is not 0 (unlikely for simple maps)
        # For simplicity, we assume origin.orientation.w = 1.0 (no rotation)
        
        return int(x_map), int(y_map)

    def _is_occupied(self, x_grid, y_grid):
        """Checks if a grid cell is occupied."""
        if self.map_grid is None or self.map_info is None:
            return False

        if 0 <= x_grid < self.map_info.width and \
           0 <= y_grid < self.map_info.height:
            # OccupancyGrid values: 100 = occupied, 0 = free, -1 = unknown
            # Your MapOverlayNode sets 100 for occupied/inflated, 0 for free.
            return self.map_grid[y_grid, x_grid] > 50 # Treat anything > 50 as occupied (inflated or original)
        return False

    def publish_fake_scan(self):
        """Generates and publishes a fake LaserScan message."""
        if not self.map_received:
            self.get_logger().warn("Waiting for map data to generate fake scans...")
            return

        # Ensure robot pose has been received (if it's still at 0,0,0 and map is not)
        # This check might be too strict if robot starts at 0,0,0
        # For simulation, usually map frame is (0,0) or some offset, and robot moves relative to it.
        # So, we proceed as long as map is received.

        scan_msg = LaserScan()
        scan_msg.header = Header()
        scan_msg.header.stamp = self.get_clock().now().to_msg()
        scan_msg.header.frame_id = self.laser_frame # The frame where the laser is mounted

        scan_msg.angle_min = self.min_angle
        scan_msg.angle_max = self.max_angle
        scan_msg.angle_increment = self.angle_increment
        scan_msg.time_increment = 0.0 # Time between consecutive beams (approx 0 for ideal scanner)
        scan_msg.scan_time = 1.0 / self.publish_rate # Total time for one scan
        scan_msg.range_min = self.range_min
        scan_msg.range_max = self.range_max
        scan_msg.ranges = [self.range_max] * self.num_beams # Initialize all ranges to max

        robot_yaw_global = self.robot_yaw # Robot's orientation in global frame (odom/map)

        # Iterate through each beam to perform raycasting
        for i in range(self.num_beams):
            angle_in_robot_frame = self.min_angle + i * self.angle_increment
            
            # Convert angle from robot's local frame to global map frame
            angle_global = self._normalize_angle(robot_yaw_global + angle_in_robot_frame)

            # Start raycasting from the robot's current position
            current_x_world = self.robot_x
            current_y_world = self.robot_y

            found_obstacle = False
            
            # Iterate along the ray until obstacle is found or max range is reached
            for step_dist in np.arange(0, self.range_max, self.map_info.resolution):
                ray_x_world = self.robot_x + step_dist * math.cos(angle_global)
                ray_y_world = self.robot_y + step_dist * math.sin(angle_global)

                # Convert world coordinates to map grid coordinates
                ray_x_grid, ray_y_grid = self._world_to_map(ray_x_world, ray_y_world)

                if ray_x_grid is None or ray_y_grid is None: # Map info not available yet
                    break

                # Check if the current grid cell is occupied
                if self._is_occupied(ray_x_grid, ray_y_grid):
                    scan_msg.ranges[i] = math.sqrt((ray_x_world - self.robot_x)**2 + (ray_y_world - self.robot_y)**2)
                    # Clip range to min/max thresholds if necessary
                    scan_msg.ranges[i] = max(self.range_min, min(scan_msg.ranges[i], self.range_max))
                    found_obstacle = True
                    break # Stop raycasting for this beam, obstacle found

            # If no obstacle found within max range, range remains at range_max (initialized value)
            if not found_obstacle:
                 scan_msg.ranges[i] = self.range_max

        self.scan_publisher.publish(scan_msg)
        # self.get_logger().info(f"Published scan from ({self.robot_x:.2f},{self.robot_y:.2f}) yaw {math.degrees(self.robot_yaw):.0f} deg")

    def _normalize_angle(self, angle):
        """Normalizes an angle to be within [-pi, pi]."""
        return math.atan2(math.sin(angle), math.cos(angle))

def main(args=None):
    rclpy.init(args=args)
    node = FakeLaserScanPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down fake laserscan publisher node...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main() 