#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped, Point
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker
from std_msgs.msg import Header
import numpy as np
from scipy.spatial.transform import Rotation as R
from collections import deque

class TangentBugNode(Node):
    def __init__(self):
        super().__init__('bug_tangent_node')

        self.obstacle_threshold = self.declare_parameter('obstacle_threshold', 0.18).get_parameter_value().double_value  # Mayor seguridad frontal
        self.wall_follow_distance = self.declare_parameter('wall_follow_distance', 0.13).get_parameter_value().double_value  # No te pegues tanto
        self.goal_tolerance = self.declare_parameter('goal_tolerance', 0.1).get_parameter_value().double_value

        self.goal_x = -1.6   #  -1.8874 
        self.goal_y = 0.90   #  0.883643
        self.has_goal = True     

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0

        self.STATE_GO_TO_GOAL = 0
        self.STATE_FOLLOW_OBSTACLE = 1
        self.state = self.STATE_GO_TO_GOAL

        self.m_point_distance_to_goal = float('inf')
        self.d_followed = float('inf')

        # --- Para suavizado de comandos ---
        self.last_linear = deque([0.0]*2, maxlen=2)
        self.last_angular = deque([0.0]*2, maxlen=2)
        self.last_error = 0.0
        self.stuck_counter = 0

        # Publishers & Subscribers
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.marker_pub = self.create_publisher(Marker, '/m_line_marker', 1)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        self.get_logger().info('Tangent Bug Node Started. Esperando objetivo (2D Goal Pose en RViz)...')

    def odom_callback(self, msg: Odometry):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        r = R.from_quat([q.x, q.y, q.z, q.w])
        _, _, self.current_yaw = r.as_euler('xyz')
        if self.has_goal:
            self.publish_m_line()

    def scan_callback(self, msg: LaserScan):
        if not self.has_goal:
            return

        ranges = np.array(msg.ranges)
        ranges = np.nan_to_num(ranges, nan=msg.range_max, posinf=msg.range_max, neginf=msg.range_max)
        current_dist_to_goal = self._get_distance_to_goal()

        if current_dist_to_goal < self.goal_tolerance:
            self.get_logger().info("Objetivo alcanzado. ¡Frenando!")
            self._stop_robot()
            return

        if self.state == self.STATE_GO_TO_GOAL:
            best_dir_angle, min_heuristic_dist, obstacle_in_front = self._get_best_tangent_direction(msg, ranges)
            if obstacle_in_front or (min_heuristic_dist < current_dist_to_goal - 0.1):
                self.get_logger().info('Obstáculo detectado. Cambiando a FOLLOW_OBSTACLE.')
                self.state = self.STATE_FOLLOW_OBSTACLE
                self.m_point_distance_to_goal = current_dist_to_goal
                self.d_followed = current_dist_to_goal
                self._boundary_following_logic(msg, ranges)
            else:
                self._go_to_goal_logic(best_dir_angle)
        elif self.state == self.STATE_FOLLOW_OBSTACLE:
            sector_clear_to_goal = self._is_sector_clear_to_goal(msg, ranges)
            if (current_dist_to_goal < self.m_point_distance_to_goal - 0.1 and sector_clear_to_goal):
                self.get_logger().info('Sector libre y más cerca al goal. Cambiando a GO_TO_GOAL.')
                self.state = self.STATE_GO_TO_GOAL
                self._go_to_goal_logic(None)
            else:
                self._boundary_following_logic(msg, ranges)

    # --- NAVIGATION METHODS ---

    def _go_to_goal_logic(self, target_angle_robot_frame=None):
        twist = Twist()
        if target_angle_robot_frame is None:
            angle_to_goal_global = math.atan2(self.goal_y - self.current_y, self.goal_x - self.current_x)
            angle_diff = self._normalize_angle(angle_to_goal_global - self.current_yaw)
        else:
            angle_diff = self._normalize_angle(target_angle_robot_frame)

        kp_angular = 0.8
        twist.angular.z = kp_angular * angle_diff
        twist.angular.z = np.clip(twist.angular.z, -1.0, 1.0)

        kp_linear = 0.2
        if abs(angle_diff) < np.radians(15):
            twist.linear.x = kp_linear * self._get_distance_to_goal()
            twist.linear.x = np.clip(twist.linear.x, 0.07, 0.25)
        else:
            twist.linear.x = 0.0

        # Suavizado
        self.last_linear.append(twist.linear.x)
        self.last_angular.append(twist.angular.z)
        twist.linear.x = np.mean(self.last_linear)
        twist.angular.z = np.mean(self.last_angular)

        self.cmd_vel_pub.publish(twist)

    def _boundary_following_logic(self, msg: LaserScan, ranges: np.ndarray):
        twist = Twist()
        # --- Promedio lateral derecho (para evitar atascos por acercarse mucho) ---
        right_indices = self._get_indices_in_angle_range(msg, -np.radians(105), -np.radians(75))
        right_dist = np.mean(ranges[right_indices]) if len(right_indices) > 0 else float('inf')

        # --- Frontal (mayor margen de seguridad) ---
        front_indices = self._get_indices_in_angle_range(msg, -np.radians(17), np.radians(17))
        min_front = np.min(ranges[front_indices]) if len(front_indices) > 0 else float('inf')

        # --- Esquina detectada: atascado (frente y derecha muy cerca) ---
        if min_front < 0.16 and right_dist < 0.16:
            twist.linear.x = 0.08
            twist.angular.z = 0.7
            self.get_logger().warn("¡Atasco de esquina detectado! Giro fuerte y avanzo.")
        elif min_front < self.obstacle_threshold * 1.0:
            twist.linear.x = 0.0
            twist.angular.z = 0.85
        else:
            error = self.wall_follow_distance - right_dist
            derivative = error - self.last_error
            Kp = 1.2
            Kd = 0.12
            control = Kp * error + Kd * derivative
            self.last_error = error

            twist.linear.x = 0.15
            twist.angular.z = np.clip(control, -0.53, 0.53)

        # Suavizado de comandos
        self.last_linear.append(twist.linear.x)
        self.last_angular.append(twist.angular.z)
        twist.linear.x = np.mean(self.last_linear)
        twist.angular.z = np.mean(self.last_angular)

        self.cmd_vel_pub.publish(twist)

    # --- TANGENT BUG METHODOLOGY ---

    def _get_best_tangent_direction(self, msg: LaserScan, ranges: np.ndarray):
        angle_to_goal_robot_frame = self._normalize_angle(
            math.atan2(self.goal_y - self.current_y, self.goal_x - self.current_x) - self.current_yaw
        )
        min_heuristic_dist = self._get_distance_to_goal()
        best_angle = angle_to_goal_robot_frame

        obstacle_in_front = False
        front_region_indices = self._get_indices_in_angle_range(msg, -np.radians(20), np.radians(20))
        if len(front_region_indices) > 0 and np.min(ranges[front_region_indices]) < self.obstacle_threshold:
            obstacle_in_front = True

        if self._is_sector_clear_to_goal(msg, ranges, angle_tolerance_deg=5):
            return angle_to_goal_robot_frame, self._get_distance_to_goal(), False

        free_space_segments = []
        current_segment_start_idx = None

        for i in range(len(ranges)):
            if ranges[i] > self.obstacle_threshold * 1.5:
                if current_segment_start_idx is None:
                    current_segment_start_idx = i
            else:
                if current_segment_start_idx is not None:
                    free_space_segments.append((current_segment_start_idx, i - 1))
                    current_segment_start_idx = None
        if current_segment_start_idx is not None:
            free_space_segments.append((current_segment_start_idx, len(ranges) - 1))

        best_gap_heuristic = float('inf')
        best_gap_angle_found = None

        for start_idx, end_idx in free_space_segments:
            if (end_idx - start_idx) * msg.angle_increment < np.radians(10):
                continue
            gap_center_idx = (start_idx + end_idx) // 2
            gap_center_angle = msg.angle_min + gap_center_idx * msg.angle_increment
            gap_center_range = ranges[gap_center_idx]
            if gap_center_range < self.obstacle_threshold:
                continue
            tangent_point_x = self.current_x + gap_center_range * math.cos(self.current_yaw + gap_center_angle)
            tangent_point_y = self.current_y + gap_center_range * math.sin(self.current_yaw + gap_center_angle)
            heuristic = gap_center_range + self._get_distance_to_goal_from_point(tangent_point_x, tangent_point_y)
            if heuristic < best_gap_heuristic:
                best_gap_heuristic = heuristic
                best_gap_angle_found = gap_center_angle

        if best_gap_angle_found is not None:
            min_heuristic_dist = best_gap_heuristic
            best_angle = best_gap_angle_found

        return best_angle, min_heuristic_dist, obstacle_in_front

    def _is_sector_clear_to_goal(self, msg: LaserScan, ranges: np.ndarray, angle_tolerance_deg=10):
        angle_to_goal_robot_frame = self._normalize_angle(
            math.atan2(self.goal_y - self.current_y, self.goal_x - self.current_x) - self.current_yaw
        )
        start_angle = angle_to_goal_robot_frame - np.radians(angle_tolerance_deg)
        end_angle = angle_to_goal_robot_frame + np.radians(angle_tolerance_deg)
        sector_indices = self._get_indices_in_angle_range(msg, start_angle, end_angle)
        if not sector_indices:
            return False
        sector_ranges = ranges[sector_indices]
        free_fraction = np.sum(sector_ranges > self.obstacle_threshold * 1.2) / len(sector_ranges)
        return free_fraction > 0.7  

    # --- UTILITIES ---
    def _get_distance_to_goal(self):
        return math.sqrt((self.goal_x - self.current_x)**2 + (self.goal_y - self.current_y)**2)

    def _get_distance_to_goal_from_point(self, x, y):
        return math.sqrt((self.goal_x - x)**2 + (self.goal_y - y)**2)

    def _normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def _get_indices_in_angle_range(self, msg: LaserScan, start_angle_rad, end_angle_rad):
        indices = []
        if start_angle_rad > end_angle_rad:
            for i in range(len(msg.ranges)):
                angle_at_index = msg.angle_min + i * msg.angle_increment
                if angle_at_index >= start_angle_rad or angle_at_index <= end_angle_rad:
                    indices.append(i)
        else:
            for i in range(len(msg.ranges)):
                angle_at_index = msg.angle_min + i * msg.angle_increment
                if start_angle_rad <= angle_at_index <= end_angle_rad:
                    indices.append(i)
        return indices

    def _stop_robot(self):
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        self.cmd_vel_pub.publish(twist)

    def publish_m_line(self):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "m_line"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.05
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 1.0
        marker.color.a = 0.7
        marker.points = [
            Point(x=self.current_x, y=self.current_y, z=0.05),
            Point(x=self.goal_x, y=self.goal_y, z=0.05)
        ]
        self.marker_pub.publish(marker)

def main(args=None):
    rclpy.init(args=args)
    node = TangentBugNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node._stop_robot()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
