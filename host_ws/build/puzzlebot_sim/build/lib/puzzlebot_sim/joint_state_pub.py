import rclpy
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState
import transforms3d
from nav_msgs.msg import Odometry
from aruco_opencv_msgs.msg import ArucoDetection
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

class FramePublisher(Node):

    def __init__(self):
        super().__init__('frame_publisher')
        
        # Define the known positions of ArUco markers in the map frame
        self.KNOWN_MARKERS = {
            1:  [1.31, 0.229],
            2:  [0.48, 0.515],
            3:  [0.412, 2.2],
            4:  [0.41, 1.48],
            5:  [1.4, 2.50],
            6:  [2.41, 2.54],
            7:  [2.6, 1.02],
            8:  [2.33, 0.268],
            9:  [0.89, 1.61],
            10: [0.93, 0.64],
            11: [1.81, 1.18],
            12: [1.02, 1.2],
            13: [2.16, 1.61],
        }

        # Initial pose from odometry
        self.initial_pos_x = 0.0
        self.initial_pos_y = 0.0
        self.initial_pos_yaw = 0.0

        # Robot parameters
        self.r = 0.05   # wheel radius [m]
        self.l = 0.159  # distance between wheels [m]
        self.dt = 0.05  # timer period [s]

        # Motion state
        self.velocity = 0.0
        self.angular_velocity = 0.0
        self.left_pos = 0.0
        self.right_pos = 0.0

        # Unified Transform Broadcaster
        self.br = TransformBroadcaster(self)
        
        # QoS Profile for reliable communication
        self.qos_profile_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # Publishers
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)

        # Subscribers
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, self.qos_profile_reliable)
        self.aruco_sub = self.create_subscription(ArucoDetection, '/aruco_detections', self.aruco_callback, self.qos_profile_reliable)
        
        # Store detected markers by their ID
        self.aruco_detections = {}
        
        # Main timer
        self.timer = self.create_timer(self.dt, self.timer_callback)

        # JointState message template
        self.joint_msg = JointState()
        self.joint_msg.name = ['wheel_left_joint', 'wheel_right_joint']
        self.joint_msg.position = [0.0, 0.0]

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
        # Store detected marker poses in a dictionary, keyed by marker_id
        self.aruco_detections = {}
        for marker in msg.markers:
            self.aruco_detections[marker.marker_id] = marker.pose

    def timer_callback(self):
        now = self.get_clock().now().to_msg() 

        # --- Publish static KNOWN marker transforms (map -> marker_ID) ---
        for marker_id, position in self.KNOWN_MARKERS.items():
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = 'map'
            t.child_frame_id = f'marker_{marker_id}'
            
            t.transform.translation.x = position[0]
            t.transform.translation.y = position[1]
            t.transform.translation.z = 0.0  # Assuming markers are on the ground plane

            # Assuming markers are upright with no rotation relative to the map
            q = transforms3d.euler.euler2quat(0, 0, 0)
            t.transform.rotation.w = q[0]
            t.transform.rotation.x = q[1]
            t.transform.rotation.y = q[2]
            t.transform.rotation.z = q[3]
            
            self.br.sendTransform(t)

        # --- map -> odom ---
        # Se comenta porque esta transformada ya esta siendo publicada por el FULL_SIM_LAUNCH
        # tf_map_odom = TransformStamped()
        # tf_map_odom.header.stamp = now
        # tf_map_odom.header.frame_id = 'map'
        # tf_map_odom.child_frame_id = 'odom'
        # tf_map_odom.transform.translation.x = 0.65
        # tf_map_odom.transform.translation.y = 0.375
        # tf_map_odom.transform.translation.z = 0.0
        # q_map = transforms3d.euler.euler2quat(0, 0, 0)
        # tf_map_odom.transform.rotation.x = q_map[1]
        # tf_map_odom.transform.rotation.y = q_map[2]
        # tf_map_odom.transform.rotation.z = q_map[3]
        # tf_map_odom.transform.rotation.w = q_map[0]
        # self.br.sendTransform(tf_map_odom)
        
        # --- odom -> base_footprint ---
        # Se comenta porque KALMAN ya esta haciendo esta transformada
        # tf_odom_base = TransformStamped()
        # tf_odom_base.header.stamp = now
        # tf_odom_base.header.frame_id = 'odom'
        # tf_odom_base.child_frame_id = 'base_footprint'
        # tf_odom_base.transform.translation.x = self.initial_pos_x
        # tf_odom_base.transform.translation.y = self.initial_pos_y
        # tf_odom_base.transform.translation.z = 0.0
        # q_odom = transforms3d.euler.euler2quat(0, 0, self.initial_pos_yaw)
        # tf_odom_base.transform.rotation.x = q_odom[1]
        # tf_odom_base.transform.rotation.y = q_odom[2]
        # tf_odom_base.transform.rotation.z = q_odom[3]
        # tf_odom_base.transform.rotation.w = q_odom[0]
        # self.br.sendTransform(tf_odom_base)

        # --- wheel joint states ---
        # Avoid division by zero if r is not set
        if self.r > 0:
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