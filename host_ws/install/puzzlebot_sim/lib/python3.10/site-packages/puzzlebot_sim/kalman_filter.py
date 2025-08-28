import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from std_msgs.msg import Float32
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

import numpy as np
import math
import transforms3d
import traceback # For detailed error logging

from aruco_opencv_msgs.msg import ArucoDetection, MarkerPose

KNOWN_MARKERS = {
    1:  [1.10, 0.00], 2:  [0.00, 0.25], 3:  [0.00, 2.42], 4:  [0.00, 2.11],
    5:  [1.29, 2.50], 6:  [2.23, 2.50], 7:  [2.50, 1.03], 8:  [2.24, 0.00],
    9:  [0.89, 1.61], 10: [0.93, 0.64], 11: [1.60, 0.93], 12: [0.83, 1.06],
    13: [1.93, 1.56],
}

class EKFLocalisation(Node):
    def __init__(self):
        super().__init__('ekf_localisation_node')

        self.Q = np.diag([0.05, 0.05, 0.02]) # Process noise
        self.R = np.diag([0.1, 0.05])      # Observation noise

        # Initial robot position in map coordinates  
        self.mu = np.array([[0.65], [0.375], [0.0]])  # x, y, theta
        self.Sigma = np.eye(3) * 0.01 # Start with small uncertainty

        # self.mu_hat and self.Sigma_hat are results of the prediction step
        self.mu_hat = self.mu.copy()
        self.Sigma_hat = self.Sigma.copy()

        self.encoderR = 0.0
        self.encoderL = 0.0
        self.wheel_radius = 0.05
        self.wheel_base   = 0.159
        self.dt = 0.05 # Timer period for EKF prediction

        self.z_aruco = None
        self.marker_id = None
        self.last_aruco_time = self.get_clock().now() # Initialize to prevent issues on first check

        qos = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.BEST_EFFORT)

        self.sub_odom_r = self.create_subscription(Float32, '/VelocityEncR', self.wr_cb, qos)
        self.sub_odom_l = self.create_subscription(Float32, '/VelocityEncL', self.wl_cb, qos)
        self.sub_aruco = self.create_subscription(ArucoDetection, '/aruco_detections', self.cb_aruco, qos)

        self.pub_odom_ekf = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.timer = self.create_timer(self.dt, self.timer_callback)
        self.get_logger().info('EKF Localisation Node inicializado y listo.')

    def wr_cb(self, msg: Float32): self.encoderR = msg.data
    def wl_cb(self, msg: Float32): self.encoderL = msg.data

    def timer_callback(self):
        # 1) Calculate v, w from encoders
        v = self.wheel_radius * (self.encoderL + self.encoderR) / 2.0
        w = self.wheel_radius * (self.encoderR - self.encoderL) / self.wheel_base

        # 2) Predict new state (self.mu_hat) based on current state (self.mu)
        x_prev = float(self.mu[0, 0])
        y_prev = float(self.mu[1, 0])
        theta_prev = float(self.mu[2, 0])

        dx = v * math.cos(theta_prev) * self.dt
        dy = v * math.sin(theta_prev) * self.dt
        dtheta = w * self.dt

        x_pred = x_prev + dx
        y_pred = y_prev + dy
        theta_pred = theta_prev + dtheta
        theta_pred = (theta_pred + math.pi) % (2 * math.pi) - math.pi
        self.mu_hat = np.array([[x_pred], [y_pred], [theta_pred]])

        # 3) Calculate Jacobian F for covariance prediction
        F = np.array([
            [1.0, 0.0, -v * math.sin(theta_prev) * self.dt],
            [0.0, 1.0,  v * math.cos(theta_prev) * self.dt],
            [0.0, 0.0, 1.0]
        ])
        # 4) Predict new covariance (self.Sigma_hat) based on current covariance (self.Sigma)
        self.Sigma_hat = F @ self.Sigma @ F.T + self.Q

        # --- ALWAYS PUBLISH THE RESULT OF THE PREDICTION STEP ---
        current_time_ros = self.get_clock().now().to_msg()
        # We publish mu_hat and Sigma_hat as the current best estimate until a correction happens
        self._publish_odom_and_tf(self.mu_hat, self.Sigma_hat, v, w, current_time_ros, "PREDICTED")
        # --- END OF ALWAYS PUBLISHING ---

        current_r_time_obj = self.get_clock().now() # Get current time as rclpy.time.Time object
        current_time_ros_msg = current_r_time_obj.to_msg() # For publishing

        # --- ALWAYS PUBLISH THE RESULT OF THE PREDICTION STEP ---
        self._publish_odom_and_tf(self.mu_hat, self.Sigma_hat, v, w, current_time_ros_msg, "PREDICTED")
        # --- END OF ALWAYS PUBLISHING ---

        # 5) Check if a recent ArUco measurement is available for correction
        
        # Correct way to get components from rclpy.time.Time objects
        current_seconds, current_nanoseconds = current_r_time_obj.seconds_nanoseconds()
        last_aruco_seconds, last_aruco_nanoseconds = self.last_aruco_time.seconds_nanoseconds()

        current_time_float = current_seconds + current_nanoseconds * 1e-9
        last_aruco_time_float = last_aruco_seconds + last_aruco_nanoseconds * 1e-9
        
        time_since_aruco = current_time_float - last_aruco_time_float

        if (self.z_aruco is not None and self.marker_id in KNOWN_MARKERS and time_since_aruco < 1.0):
            self.get_logger().info(f'ArUco ID {self.marker_id} reciente (age: {time_since_aruco:.3f}s), intentando corrección EKF.')
            self.correct_and_publish() 
        else:
            # Update self.mu and self.Sigma with the prediction if no correction
            self.mu = self.mu_hat.copy()
            self.Sigma = self.Sigma_hat.copy()
            
            if self.z_aruco is None:
                 self.get_logger().debug('No hay ArUco para corrección. Estado (self.mu) actualizado con predicción.')
            elif self.marker_id not in KNOWN_MARKERS and self.marker_id is not None:
                 self.get_logger().debug(f'ArUco ID {self.marker_id} desconocido. Estado (self.mu) actualizado con predicción.')
            elif time_since_aruco >= 1.0 and self.marker_id is not None : 
                 self.get_logger().debug(f'ArUco ID {self.marker_id} es muy viejo (age: {time_since_aruco:.3f}s). Estado (self.mu) actualizado con predicción.')

    def cb_aruco(self, msg: ArucoDetection):
        # ... (your existing cb_aruco logic to find closest_marker_data, set self.z_aruco, self.marker_id, self.last_aruco_time)
        # Keep this as is from your last version. The important part is that it updates self.z_aruco, self.marker_id, and self.last_aruco_time
        if not msg.markers:
            return

        closest_marker_data = None
        min_distance = float('inf')
        valid_marker_detected = False
        for marker_msg_part in msg.markers:
            m_id = int(marker_msg_part.marker_id)
            if m_id not in KNOWN_MARKERS:
                continue
            valid_marker_detected = True
            x_cam = marker_msg_part.pose.position.x
            y_cam = marker_msg_part.pose.position.y
            distance = math.hypot(x_cam, y_cam)
            if distance < min_distance:
                min_distance = distance
                closest_marker_data = marker_msg_part
        
        if not valid_marker_detected:
            return
        if closest_marker_data is None:
            return

        x_cam = float(closest_marker_data.pose.position.x)
        y_cam = float(closest_marker_data.pose.position.y)
        rho = math.hypot(x_cam, y_cam)
        theta_cam = math.atan2(y_cam, x_cam)

        self.z_aruco = np.array([[rho], [theta_cam]])
        self.marker_id = int(closest_marker_data.marker_id)
        self.last_aruco_time = self.get_clock().now().to_msg() # Store as rclpy.Time or convert to seconds for age calculation
        
        # To make last_aruco_time compatible with time_since_aruco calculation:
        self.last_aruco_time = self.get_clock().now() # Correct: stores rclpy.time.Time object

        self.get_logger().info(f'ArUco procesado: ID={self.marker_id}, rho={rho:.3f}, theta_cam={theta_cam:.3f}')


    def _publish_odom_and_tf(self, mu_to_publish, sigma_to_publish, v_val, w_val, timestamp, pub_type=""):
        # ... (this helper method from the previous response is good) ...
        odom_msg = Odometry()
        odom_msg.header.stamp = timestamp
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_footprint'

        odom_msg.pose.pose.position.x = float(mu_to_publish[0, 0])
        odom_msg.pose.pose.position.y = float(mu_to_publish[1, 0])
        odom_msg.pose.pose.position.z = 0.0
        q = transforms3d.euler.euler2quat(0, 0, float(mu_to_publish[2, 0]))
        odom_msg.pose.pose.orientation.w = q[0]
        odom_msg.pose.pose.orientation.x = q[1]
        odom_msg.pose.pose.orientation.y = q[2]
        odom_msg.pose.pose.orientation.z = q[3]

        cov6 = np.zeros((6, 6))
        cov6[0,0] = sigma_to_publish[0,0]; cov6[1,1] = sigma_to_publish[1,1]; cov6[5,5] = sigma_to_publish[2,2]
        cov6[0,1] = cov6[1,0] = sigma_to_publish[0,1]
        cov6[0,5] = cov6[5,0] = sigma_to_publish[0,2]
        cov6[1,5] = cov6[5,1] = sigma_to_publish[1,2]
        odom_msg.pose.covariance = cov6.flatten().tolist()

        odom_msg.twist.twist.linear.x = v_val
        odom_msg.twist.twist.angular.z = w_val

        self.pub_odom_ekf.publish(odom_msg)

        t = TransformStamped()
        t.header.stamp = timestamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = float(mu_to_publish[0,0])
        t.transform.translation.y = float(mu_to_publish[1,0])
        t.transform.translation.z = 0.0
        t.transform.rotation.w = q[0]; t.transform.rotation.x = q[1]; t.transform.rotation.y = q[2]; t.transform.rotation.z = q[3]
        self.tf_broadcaster.sendTransform(t)
        if pub_type: # Only log if pub_type is not empty
            self.get_logger().debug(f'Publicado /odom ({pub_type}) y TF: x={mu_to_publish[0,0]:.2f}, y={mu_to_publish[1,0]:.2f}, th={math.degrees(mu_to_publish[2,0]):.1f}')


    def correct_and_publish(self):
        # ... (this method from the previous response with detailed logging and error handling is good) ...
        # Ensure it uses self.mu_hat and self.Sigma_hat for correction input
        # and updates self.mu and self.Sigma with corrected values at the end.
        if self.z_aruco is None or self.marker_id is None:
            self.get_logger().warn("correct_and_publish llamado sin datos ArUco válidos.")
            return
        
        self.get_logger().info(f"--- Iniciando Corrección EKF para Marker ID: {self.marker_id} ---")
        try:
            mu_hat_for_correction = self.mu_hat.copy() # Use the latest prediction
            Sigma_hat_for_correction = self.Sigma_hat.copy()

            x_pred_val = float(mu_hat_for_correction[0, 0])
            y_pred_val = float(mu_hat_for_correction[1, 0])
            theta_pred_val = float(mu_hat_for_correction[2, 0])
            # ... (rest of the correct_and_publish logic from previous response)

            mx, my = KNOWN_MARKERS[self.marker_id]
            dx = mx - x_pred_val
            dy = my - y_pred_val
            q_dist_sq = dx**2 + dy**2

            if q_dist_sq < 1e-6:
                self.get_logger().warn('Predicción de marcador demasiado cerca; ignorando corrección.')
                self.z_aruco = None; self.marker_id = None
                return

            rho_hat = math.sqrt(q_dist_sq)
            theta_hat = math.atan2(dy, dx) - theta_pred_val
            theta_hat = (theta_hat + math.pi) % (2 * math.pi) - math.pi
            z_hat = np.array([[rho_hat], [theta_hat]])

            H = np.array([
                [-dx / rho_hat, -dy / rho_hat, 0.0],
                [dy / q_dist_sq, -dx / q_dist_sq, -1.0]
            ])

            S_innov = H @ Sigma_hat_for_correction @ H.T + self.R
            if np.any(np.isnan(S_innov)) or np.any(np.isinf(S_innov)) or abs(np.linalg.det(S_innov)) < 1e-9: # Check determinant for near-singularity
                self.get_logger().warn(f'S_innov inválida (NaN, Inf, o singular: det={np.linalg.det(S_innov)}), cancelando corrección.')
                self.z_aruco = None; self.marker_id = None
                return
            
            K = Sigma_hat_for_correction @ H.T @ np.linalg.inv(S_innov)
            y_innov = self.z_aruco - z_hat
            y_innov[1, 0] = (y_innov[1, 0] + math.pi) % (2 * math.pi) - math.pi

            mu_corr = mu_hat_for_correction + K @ y_innov
            mu_corr[2, 0] = (mu_corr[2, 0] + math.pi) % (2 * math.pi) - math.pi
            
            I3 = np.eye(3)
            Sigma_corr = (I3 - K @ H) @ Sigma_hat_for_correction
            if np.any(np.isnan(Sigma_corr)) or np.any(np.isinf(Sigma_corr)):
                self.get_logger().error("ERROR CRÍTICO: Sigma_corr contiene NaN/Inf después de la corrección!")
                self.Sigma = np.eye(3) * 0.1 
                self.z_aruco = None; self.marker_id = None
                return

            # Publish CORRECTED Odometry and TF
            current_v = self.wheel_radius * (self.encoderL + self.encoderR) / 2.0 # Recalculate for twist
            current_w = self.wheel_radius * (self.encoderR - self.encoderL) / self.wheel_base
            self._publish_odom_and_tf(mu_corr, Sigma_corr, current_v, current_w, self.get_clock().now().to_msg(), "CORRECTED")

            # Update EKF state with corrected values
            self.mu = mu_corr.copy()
            self.Sigma = Sigma_corr.copy()
            self.get_logger().info(f"--- Corrección EKF Completada para Marker ID: {self.marker_id} ---")

        except np.linalg.LinAlgError as lae:
            self.get_logger().warn(f"Error de Álgebra Lineal en corrección (ej. S_innov singular): {lae}")
            self.get_logger().error(traceback.format_exc())
        except Exception as e:
            self.get_logger().error(f"EXCEPCIÓN INESPERADA en correct_and_publish: {e}")
            self.get_logger().error(traceback.format_exc())
        finally:
            self.z_aruco = None # Consume/clear the measurement
            self.marker_id = None


def main(args=None): # Standard main
    rclpy.init(args=args)
    node = EKFLocalisation()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Cerrando nodo EKF Localisation por KeyboardInterrupt.")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()