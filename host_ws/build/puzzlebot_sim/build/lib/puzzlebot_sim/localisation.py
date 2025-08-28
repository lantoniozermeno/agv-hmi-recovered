import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
import numpy as np
import transforms3d # For quaternion conversion
import signal
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped



class DeadReckoning(Node):
    def __init__(self):
        super().__init__('localisation_node')
        
        qos_profile = QoSProfile(depth=10)
        qos_profile.reliability = QoSReliabilityPolicy.BEST_EFFORT

        # Subscribers for wheel velocities
        #self.wr_sub = self.create_subscription(Float32, '/wr', self.wr_cb, 10)
        #self.wl_sub = self.create_subscription(Float32, '/wl', self.wl_cb, 10)
        
        self.encoderRsub = self.create_subscription(Float32, '/VelocityEncR', self.wr_cb, qos_profile)
        self.encoderLsub = self.create_subscription(Float32, '/VelocityEncL', self.wl_cb, qos_profile)
        self.encoderR = 0.0
        self.encoderL = 0.0
        
        self.tf_broadcaster = TransformBroadcaster(self)


        # Publisher for odometry
        self.odom_pub = self.create_publisher(Odometry, '/odom_DR', 10)

        # Robot parameters
        self.wheel_radius = 0.05   # meters
        self.wheel_base = 0.159     # meters

        # Initial pose - robot starts at specified position in map
        self.wl = 0.0
        self.wr = 0.0
        self.x = 0.65   # Initial X position in map
        self.y = 0.375  # Initial Y position in map
        self.theta = 0.0

        # Initial pose covariance (start with a small, known uncertainty)
        self.current_pose_covariance = np.diag([0.01, 0.01, 0.01]) # [x_var, y_var, theta_var]

        # Time step
        self.dt = 0.05
        self.timer = self.create_timer(self.dt, self.timer_callback)

        # Motion noise parameters (tune these!)
        # These constants describe how much noise is associated with linear and angular velocity.
        # sigma_v: uncertainty in linear velocity (m/s / sqrt(m))
        # sigma_w: uncertainty in angular velocity (rad/s / sqrt(rad))
        self.alpha1 = 0.1  # Noise proportional to linear velocity (for x)
        self.alpha2 = 0.1  # Noise proportional to linear velocity (for y)
        self.alpha3 = 0.05 # Noise proportional to angular velocity (for theta)
        self.alpha4 = 0.05 # Noise proportional to angular velocity (for cross-terms if applicable)

        self.last_time = self.get_clock().now()  
        self.get_logger().info('Dead Reckoning Node Initialized')

    def wr_cb(self, msg):
        self.wr = msg.data

    def wl_cb(self, msg):
        self.wl = msg.data

    def timer_callback(self):
        current_time = self.get_clock().now()
        dt_actual = (current_time - self.last_time).nanoseconds / 1e9
        self.last_time = current_time

        # Compute the change in position
        v = self.wheel_radius * (self.wl + self.wr) / 2.0
        w = self.wheel_radius * (self.wr - self.wl) / self.wheel_base

        # Update the robot's pose (mean)
        delta_x = v * np.cos(self.theta) * self.dt
        delta_y = v * np.sin(self.theta) * self.dt
        delta_theta = w * self.dt

        self.x += delta_x
        self.y += delta_y
        self.theta += delta_theta
        self.theta = np.arctan2(np.sin(self.theta), np.cos(self.theta)) # Normalize angle
        
    
        # --- Update the Covariance Matrix ---

        # 1. Jacobian of the motion model (Fx or A)
        # Fx_k = d(g(x, u))/dx  (partial derivative of new state with respect to current state)
        Fx = np.array([
            [1.0, 0.0, -v * np.sin(self.theta) * dt_actual],
            [0.0, 1.0,  v * np.cos(self.theta) * dt_actual],
            [0.0, 0.0,  1.0]
        ])

        # 2. Jacobian of the motion model with respect to control inputs (Fu or G)
        # Fu_k = d(g(x, u))/du  (partial derivative of new state with respect to control inputs)
        # Here, control inputs are v and w
        Fu = np.array([
            [np.cos(self.theta) * dt_actual, 0.0],
            [np.sin(self.theta) * dt_actual, 0.0],
            [0.0,                            dt_actual]
        ])

        # 3. Covariance of the control inputs (Q_motion_noise)
        # This is where the noise model based on velocities comes in.
        # This matrix represents the uncertainty in our *measurement* of v and w.
        # It's common to model the noise in velocities as proportional to the absolute velocity.
        Q_motion_noise = np.diag([
            (self.alpha1 * abs(v) * dt_actual)**2 + (self.alpha2 * abs(w) * dt_actual)**2, # uncertainty in v
            (self.alpha3 * abs(v) * dt_actual)**2 + (self.alpha4 * abs(w) * dt_actual)**2  # uncertainty in w
        ])
        # A simpler, common model for Q_motion_noise if alpha values are applied directly to v and w:
        # Q_motion_noise = np.diag([
        #     (self.alpha1 * abs(v) * dt_actual)**2, # sigma_v^2
        #     (self.alpha2 * abs(w) * dt_actual)**2  # sigma_w^2
        # ])


        # Update the pose covariance: P_k = Fx_k * P_(k-1) * Fx_k^T + Fu_k * Q_motion_noise * Fu_k^T
        self.current_pose_covariance = (Fx @ self.current_pose_covariance @ Fx.T) + \
                                       (Fu @ Q_motion_noise @ Fu.T)

        # --- Prepare and Publish Odometry Message ---
        odom_msg = Odometry()
        odom_msg.header.stamp = current_time.to_msg()
        # odom_msg.header.frame_id = 'odomDR' # Reference frame
        # odom_msg.child_frame_id = 'base_footprint' # Robot frame

        # Set the position and orientation
        odom_msg.pose.pose.position.x = self.x
        odom_msg.pose.pose.position.y = self.y
        odom_msg.pose.pose.position.z = 0.0

        # Convert yaw (theta) to quaternion
        # Using transforms3d.euler.euler2quat (w, x, y, z)
        q = transforms3d.euler.euler2quat(0, 0, self.theta)
        odom_msg.pose.pose.orientation.x = q[1]
        odom_msg.pose.pose.orientation.y = q[2]
        odom_msg.pose.pose.orientation.z = q[3]
        odom_msg.pose.pose.orientation.w = q[0]

        # Set the pose covariance
        # The Odometry message uses a 6x6 covariance matrix (x, y, z, roll, pitch, yaw)
        # We need to map our 3x3 (x, y, theta) to this 6x6.
        odom_covariance_6x6 = np.zeros((6, 6))
        odom_covariance_6x6[0:2, 0:2] = self.current_pose_covariance[0:2, 0:2] # x, y covariance
        odom_covariance_6x6[5, 5] = self.current_pose_covariance[2, 2]         # theta covariance
        # Cross-covariances
        odom_covariance_6x6[0, 5] = self.current_pose_covariance[0, 2]
        odom_covariance_6x6[5, 0] = self.current_pose_covariance[2, 0]
        odom_covariance_6x6[1, 5] = self.current_pose_covariance[1, 2]
        odom_covariance_6x6[5, 1] = self.current_pose_covariance[2, 1]

        odom_msg.pose.covariance = odom_covariance_6x6.flatten().tolist()

        # Set the linear and angular velocities
        odom_msg.twist.twist.linear.x = v
        odom_msg.twist.twist.angular.z = w

        # For simplicity, set twist covariance to zero if not specifically known
        odom_msg.twist.covariance = [0.0] * 36

        # Publish the odometry message
        self.odom_pub.publish(odom_msg)
        
        # Publish odom -> base_footprint transform
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0

        q_robot = transforms3d.euler.euler2quat(0, 0, self.theta)
        t.transform.rotation.x = q_robot[1]
        t.transform.rotation.y = q_robot[2]
        t.transform.rotation.z = q_robot[3]
        t.transform.rotation.w = q_robot[0]

        self.tf_broadcaster.sendTransform(t)
        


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