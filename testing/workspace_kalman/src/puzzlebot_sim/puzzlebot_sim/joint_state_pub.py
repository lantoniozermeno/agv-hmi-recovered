import rclpy
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState
import transforms3d
import numpy as np
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseArray
from aruco_opencv_msgs.msg import ArucoDetection
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy


class FramePublisher(Node):

    def __init__(self):
        super().__init__('frame_publisher')
        
        # Initial pose from odometry
        self.initial_pos_x = 0.0
        self.initial_pos_y = 0.0
        self.initial_pos_yaw = 0.0

        # Robot parameters
        self.r = 0.05   # wheel radius [m]
        self.l = 0.19   # distance between wheels [m]
        self.dt = 0.05  # timer period [s]

        # Motion state
        self.velocity = 0.0
        self.angular_velocity = 0.0
        self.left_pos = 0.0
        self.right_pos = 0.0

        # Broadcaster (unificado)
        self.br = TransformBroadcaster(self)
        
        # QoS Profile Definition
        self.qos_profile_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability = DurabilityPolicy.VOLATILE,
            history = HistoryPolicy.KEEP_LAST,
            depth = 10
        ) # <--- ADDED CLOSING PARENTHESIS HERE

        # Publishers
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)

        # Subscribers
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, self.qos_profile_reliable)
        self.aruco_sub = self.create_subscription(ArucoDetection,'/aruco_detections',self.aruco_callback,self.qos_profile_reliable)
        
        self.aruco_poses = []

        # JointState message
        self.joint_msg = JointState()
        self.joint_msg.name = ['wheel_left_joint', 'wheel_right_joint']
        self.joint_msg.position = [0.0, 0.0]

        self.timer = self.create_timer(self.dt, self.timer_callback)

    def odom_callback(self, msg):
        self.initial_pos_x = msg.pose.pose.position.x
        self.initial_pos_y = msg.pose.pose.position.y
        self.initial_pos_yaw = transforms3d.euler.quat2euler([
            msg.pose.pose.orientation.w,
            msg.pose.pose.orientation.x,
            msg.pose.pose.orientation.y,
            msg.pose.pose.orientation.z
        ])[2]
        self.velocity = msg.twist.twist.linear.x
        self.angular_velocity = msg.twist.twist.angular.z

    def aruco_callback(self, msg):
        if msg.markers:
            self.aruco_poses = [marker.pose for marker in msg.markers]
        else:
            # Clear poses if no markers are detected to avoid stale data
            self.aruco_poses = [] 

    def timer_callback(self):
        # Corrected line: Removed the extra code inside .now()
        now = self.get_clock().now().to_msg() 

        # --- map -> odom ---
        tf_map_odom = TransformStamped()
        tf_map_odom.header.stamp = now
        tf_map_odom.header.frame_id = 'map'
        tf_map_odom.child_frame_id = 'odom'
        tf_map_odom.transform.translation.x = 0.0
        tf_map_odom.transform.translation.y = 0.0
        tf_map_odom.transform.translation.z = 0.0
        q_map = transforms3d.euler.euler2quat(0, 0, 0)
        tf_map_odom.transform.rotation.x = q_map[1]
        tf_map_odom.transform.rotation.y = q_map[2]
        tf_map_odom.transform.rotation.z = q_map[3]
        tf_map_odom.transform.rotation.w = q_map[0]
        self.br.sendTransform(tf_map_odom)

        # --- odom -> base_footprint ---
        tf_odom_base = TransformStamped()
        tf_odom_base.header.stamp = now
        tf_odom_base.header.frame_id = 'odom'
        tf_odom_base.child_frame_id = 'base_footprint'
        tf_odom_base.transform.translation.x = self.initial_pos_x
        tf_odom_base.transform.translation.y = self.initial_pos_y
        tf_odom_base.transform.translation.z = 0.0
        q_odom = transforms3d.euler.euler2quat(0, 0, self.initial_pos_yaw)
        tf_odom_base.transform.rotation.x = q_odom[1]
        tf_odom_base.transform.rotation.y = q_odom[2]
        tf_odom_base.transform.rotation.z = q_odom[3]
        tf_odom_base.transform.rotation.w = q_odom[0]
        self.br.sendTransform(tf_odom_base)

        # --- camera -> marker_X ---
        for i, pose in enumerate(self.aruco_poses):
            tf_aruco = TransformStamped()
            tf_aruco.header.stamp = now
            tf_aruco.header.frame_id = 'camera'
            tf_aruco.child_frame_id = f'marker_{i}'
            tf_aruco.transform.translation.x = pose.position.x
            tf_aruco.transform.translation.y = pose.position.y
            tf_aruco.transform.translation.z = pose.position.z
            tf_aruco.transform.rotation.x = pose.orientation.x
            tf_aruco.transform.rotation.y = pose.orientation.y
            tf_aruco.transform.rotation.z = pose.orientation.z
            tf_aruco.transform.rotation.w = pose.orientation.w
            self.br.sendTransform(tf_aruco)

        # --- wheel joint states ---
        wr = (2 * self.velocity + self.angular_velocity * self.l) / (2 * self.r)
        wl = (2 * self.velocity - self.angular_velocity * self.l) / (2 * self.r)
        self.right_pos += wr * self.dt
        self.left_pos += wl * self.dt
        self.joint_msg.header.stamp = now
        self.joint_msg.position[0] = self.left_pos
        self.joint_msg.position[1] = self.right_pos
        self.joint_pub.publish(self.joint_msg)


def main(args=None):
    rclpy.init(args=args)
    node = FramePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()