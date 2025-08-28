import rclpy
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState, LaserScan
import transforms3d
import numpy as np
from nav_msgs.msg import Odometry

class FramePublisher(Node):

    def __init__(self):
        super().__init__('frame_publisher')
        
        # Initial position and orientation
        self.initial_pos_x = 0.0
        self.initial_pos_y = 0.0
        self.initial_pos_yaw = 0.0
        
        # Robot parameters
        self.r = 0.05
        self.l = 0.159
        self.dt = 0.05

        # Motion state
        self.velocity = 0.0
        self.angular_velocity = 0.0
        self.left_pos = 0.0
        self.right_pos = 0.0

        # TF broadcasters
        self.br_map2odom = TransformBroadcaster(self)
        self.br_odom2footprint = TransformBroadcaster(self)
        self.br_footprint2lidar = TransformBroadcaster(self)
        self.br_camera2aruco = TransformBroadcaster(self)

        # Joint state publisher
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)

        # Subscriptions
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.laser_callback, 10)

        # Joint message
        self.joint_msg = JointState()
        self.joint_msg.name = ['wheel_left_joint', 'wheel_right_joint']
        self.joint_msg.position = [0.0, 0.0]

        self.aruco_poses = []

        self.timer = self.create_timer(self.dt, self.timer_callback)

    def laser_callback(self, msg):
        pass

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

    def timer_callback(self):
        now = self.get_clock().now().to_msg()

        # base_footprint → laser
        tf_lidar = TransformStamped()
        tf_lidar.header.stamp = now
        tf_lidar.header.frame_id = 'base_footprint'
        tf_lidar.child_frame_id = 'laser'
        tf_lidar.transform.translation.x = 0.05
        tf_lidar.transform.translation.y = 0.0
        tf_lidar.transform.translation.z = 0.011

        q_lidar = transforms3d.euler.euler2quat(0, 0, 0)
        tf_lidar.transform.rotation.x = q_lidar[1]
        tf_lidar.transform.rotation.y = q_lidar[2]
        tf_lidar.transform.rotation.z = q_lidar[3]
        tf_lidar.transform.rotation.w = q_lidar[0]
        self.br_footprint2lidar.sendTransform(tf_lidar)

        # camera → marker_i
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

            self.br_camera2aruco.sendTransform(tf_aruco)

        # JointStates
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
