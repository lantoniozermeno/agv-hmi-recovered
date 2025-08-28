import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
import numpy as np
import transforms3d
import signal
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

class DeadReckoning(Node):
    def __init__(self):
        super().__init__('localisation_node')

        # Publisher for odometry
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        
        qos_profile = QoSProfile(depth=10,reliability=QoSReliabilityPolicy.BEST_EFFORT)

        # Subscriptions to encoder values
        self.encoderRsub = self.create_subscription(Float32, '/VelocityEncR', self.wr_cb, qos_profile)
        self.encoderLsub = self.create_subscription(Float32, '/VelocityEncL', self.wl_cb, qos_profile)
        self.encoderR = 0.0
        self.encoderL = 0.0

        self.tf_broadcaster = TransformBroadcaster(self)

        # Robot parameters
        self.wheel_radius = 0.05   # meters
        self.wheel_base = 0.159     # meters
        
        # Initial pose - robot starts at specified position in map
        self.wl = 0.0
        self.wr = 0.0
        self.x = 0.65   # Initial X position in map
        self.y = 0.375  # Initial Y position in map
        self.theta = 0.0
        
        # Time step
        self.dt = 0.05
        
        self.timer = self.create_timer(self.dt, self.timer_callback)

    # En DeadReckoning.py
    def wr_cb(self, msg):
        self.wr = msg.data

    def wl_cb(self, msg):
        self.wl = msg.data
        
    def timer_callback(self):
        # Compute the change in position
        v_calculada = self.wheel_radius * (self.wl + self.wr) / 2.0
        w = self.wheel_radius * (self.wr - self.wl) / self.wheel_base

        v_corregida = v_calculada
        
        # Update the robot's position
        # Alternativa de integración Euler
        dx = v_corregida * np.cos(self.theta) * self.dt
        dy = v_corregida * np.sin(self.theta) * self.dt
        self.x += dx
        self.y += dy
        self.theta += w * self.dt
        
        
        # Create a Odometry message
        Odometry_msg = Odometry()
        Odometry_msg.header.stamp = self.get_clock().now().to_msg()
        Odometry_msg.header.frame_id = 'odom' # Reference frame
        Odometry_msg.child_frame_id = 'base_footprint' # Robot frame
        
        # Set the position and orientation
        Odometry_msg.pose.pose.position.x = self.x
        Odometry_msg.pose.pose.position.y = self.y
        Odometry_msg.pose.pose.position.z = 0.0
        
        # Convert yaw (theta) to quaternion
        q = transforms3d.euler.euler2quat(0, 0, self.theta)
        Odometry_msg.pose.pose.orientation.x = q[1]
        Odometry_msg.pose.pose.orientation.y = q[2]
        Odometry_msg.pose.pose.orientation.z = q[3]
        Odometry_msg.pose.pose.orientation.w = q[0]
        
        # Set the linear and angular velocities
        Odometry_msg.twist.twist.linear.x = v_corregida
        Odometry_msg.twist.twist.angular.z = w


        # En DeadReckoning.timer_callback, después de calcular x, y, theta
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint' # O 'base_link' si lo usas como frame principal del robot
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0 # Asumiendo robot 2D

        q_robot = transforms3d.euler.euler2quat(0, 0, self.theta)
        t.transform.rotation.x = q_robot[1]
        t.transform.rotation.y = q_robot[2]
        t.transform.rotation.z = q_robot[3]
        t.transform.rotation.w = q_robot[0]

        self.tf_broadcaster.sendTransform(t)
        
        # Publish the odometry message
        self.odom_pub.publish(Odometry_msg)
        
    
def main(args=None):

    rclpy.init(args=args)

    node = DeadReckoning()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok(): 
            rclpy.shutdown()
        node.destroy_node()

if __name__ == '__main__':
    main()