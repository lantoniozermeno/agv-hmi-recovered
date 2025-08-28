import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from tf2_ros import TransformBroadcaster

from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped

import numpy as np
import math
import transforms3d

# Import corregido: ahora usamos ArucoDetection (archivo ArucoDetection.msg)
from aruco_opencv_msgs.msg import ArucoDetection, MarkerPose

# Diccionario con posiciones conocidas [x, y] de cada marcador en el mapa
KNOWN_MARKERS = {
    1: [1.10, 0.0],
    2: [0.0, 0.25],
    3: [0.0, 2.42],
    4: [0.0, 2.11],
    5: [1.29, 2.5],
    6: [2.23, 2.5],
    7: [2.5, 1.03],
    8: [2.24, 0.0],
    9: [0.89, 1.61],
    10: [0.93, 0.64],
    11: [1.6, 0.93],
    12: [0.83, 1.06],
    13: [1.93, 1.56],
}


class EKFLocalisation(Node):
    def __init__(self):
        super().__init__('ekf_localisation_node')

        # -------------------- Parámetros del EKF --------------------
        self.Q = np.diag([0.05, 0.05, 0.02])  # Covarianza de proceso (3×3)
        self.R = np.diag([0.1, 0.05])         # Covarianza de observación ([rango, ángulo])

        # Estado inicial
        self.mu = np.zeros((3, 1))             # [x, y, theta]^T
        self.Sigma = np.eye(3) * 0.01          # Covarianza inicial

        # Variables para predicción (llegan en /odom)
        self.pred_pose = None   # numpy array 3×1 = [x, y, θ]
        self.pred_cov = None    # numpy array 3×3

        # Mediciones ArUco
        self.z_aruco = None     # numpy array 2×1 = [ρ; θ_cam]
        self.marker_id = None   # ID del marcador detectado
        self.last_aruco_time = self.get_clock().now()

        # --------------- Suscripciones y Publicadores ---------------
        qos = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.BEST_EFFORT)

        # 1) Suscribirse a /odom (DeadReckoning publica pose + covarianza)
        self.sub_odom = self.create_subscription(
            Odometry, '/odom', self.cb_odom, qos
        )

        # 2) Suscribirse a detecciones ArUco (ArucoDetection.msg)
        self.sub_aruco = self.create_subscription(
            ArucoDetection, '/aruco_detections', self.cb_aruco, qos
        )

        # Publicador de la odometría filtrada
        self.pub_odom_ekf = self.create_publisher(Odometry, '/odom_ekf', 10)

        # TF broadcaster para odom → base_link
        self.tf_broadcaster = TransformBroadcaster(self)

        self.get_logger().info('EKF Localisation Node initialized')

    def cb_odom(self, msg: Odometry):
        """
        Callback para mensajes de odometría (/odom).
        Extrae la predicción de la pose (x, y, θ) y la covarianza 3×3 de msg.pose.covariance.
        """
        # 1) Extraer pose
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        # 2) Extraer θ del quaternion
        qx = msg.pose.pose.orientation.x
        qy = msg.pose.pose.orientation.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w
        _, _, theta = transforms3d.euler.quat2euler([qw, qx, qy, qz])

        self.pred_pose = np.array([[x], [y], [theta]])

        # 3) Extraer covarianza 6×6 y convertir a 3×3 [x, y, θ]
        cov6 = np.array(msg.pose.covariance).reshape((6, 6))
        self.pred_cov = np.zeros((3, 3))
        self.pred_cov[0, 0] = cov6[0, 0]    # var(x)
        self.pred_cov[1, 1] = cov6[1, 1]    # var(y)
        self.pred_cov[2, 2] = cov6[5, 5]    # var(θ)
        # términos cruzados
        self.pred_cov[0, 2] = cov6[0, 5]
        self.pred_cov[2, 0] = cov6[5, 0]
        self.pred_cov[1, 2] = cov6[1, 5]
        self.pred_cov[2, 1] = cov6[5, 1]

        self.get_logger().debug(
            f'Received /odom → pose_pred = [{x:.3f}, {y:.3f}, {theta:.3f}]'
        )
        self.get_logger().debug(f'pred_cov =\n{self.pred_pose}\n{self.pred_cov}')

        # 4) Si existe una medición ArUco reciente, aplicar corrección
        time_since_aruco = (
            (self.get_clock().now() - self.last_aruco_time).nanoseconds * 1e-9
        )
        if (
            self.z_aruco is not None
            and (self.marker_id in KNOWN_MARKERS)
            and (time_since_aruco < 1.0)
        ):
            self.get_logger().info('Applying EKF correction (from cb_odom)')
            self.correct_and_publish()
        else:
            self.get_logger().debug(
                f'No valid ArUco to correct or too old (dt={time_since_aruco:.3f}s)'
            )

    def cb_aruco(self, msg: ArucoDetection):
        """
        Callback para detecciones ArUco /
        msg.markers es un array de MarkerPose.
        Seleccionamos el marcador más cercano en coordenadas de cámara.
        """
        if not msg.markers:
            self.get_logger().debug('No ArUco markers detected in msg.markers')
            return

        # 1) Encontrar el MarkerPose más cercano (por distancia en cámara)
        closest_marker = None
        min_distance = float('inf')

        for marker in msg.markers:  # each marker es de tipo MarkerPose
            m_id = int(marker.marker_id)
            if m_id not in KNOWN_MARKERS:
                continue

            x_cam = marker.pose.position.x
            y_cam = marker.pose.position.y
            distance = math.hypot(x_cam, y_cam)

            if distance < min_distance:
                min_distance = distance
                closest_marker = marker

        if closest_marker is None:
            self.get_logger().debug('No known-marker IDs found in msg.markers')
            return

        # 2) Convertir posición relativa a polares (ρ, θ_cam)
        x_cam = closest_marker.pose.position.x
        y_cam = closest_marker.pose.position.y
        rho = math.hypot(x_cam, y_cam)
        theta_cam = math.atan2(y_cam, x_cam)

        self.z_aruco = np.array([[rho], [theta_cam]])
        self.marker_id = int(closest_marker.marker_id)
        self.last_aruco_time = self.get_clock().now()

        self.get_logger().info(
            f'ArUco detected: ID={self.marker_id}, rho={rho:.3f}, theta_cam={theta_cam:.3f}'
        )

        # 3) Si ya tenemos predicción, corregir inmediatamente
        if self.pred_pose is not None and self.pred_cov is not None:
            self.get_logger().info('Applying EKF correction (from cb_aruco)')
            self.correct_and_publish()
        else:
            self.get_logger().debug('No pred_pose available yet to apply correction')

    def correct_and_publish(self):
        """
        Realiza la corrección del EKF con la medición ArUco y
        publica /odom_ekf + TF correspondiente.
        """
        # 1) Estado predicho y su covarianza
        mu_hat = self.pred_pose.copy()       # 3×1
        Sigma_hat = self.pred_cov.copy()     # 3×3

        x_pred = float(mu_hat[0, 0])
        y_pred = float(mu_hat[1, 0])
        theta_pred = float(mu_hat[2, 0])
        self.get_logger().debug(
            f'Entering correct_and_publish: mu_hat = [{x_pred:.3f}, {y_pred:.3f}, {theta_pred:.3f}]'
        )

        # 2) Posición global del marcador detectado
        mx, my = KNOWN_MARKERS[self.marker_id]
        self.get_logger().debug(f'Marker ID={self.marker_id}, global pos = [{mx:.3f}, {my:.3f}]')

        # 3) Medición esperada z_hat = [ρ_hat; θ_hat]
        dx = mx - x_pred
        dy = my - y_pred
        q = dx**2 + dy**2

        # Evitar división por cero (o muy pequeño)
        if q < 1e-6:
            self.get_logger().warn('Marcador demasiado cerca; ignorando corrección')
            return

        rho_hat = math.sqrt(q)
        theta_hat = math.atan2(dy, dx) - theta_pred
        theta_hat = (theta_hat + math.pi) % (2 * math.pi) - math.pi  # normalizar

        z_hat = np.array([[rho_hat], [theta_hat]])
        self.get_logger().debug(f'z_hat = [rho_hat={rho_hat:.3f}, theta_hat={theta_hat:.3f}]')

        # 4) Jacobiano de observación H = ∂g/∂[x,y,θ]
        H = np.array([
            [-dx / rho_hat, -dy / rho_hat, 0.0],
            [ dy / q,       -dx / q,      -1.0]
        ])
        self.get_logger().debug(f'Jacobian H =\n{H}')

        # 5) Covarianza de la innovación S = H Σ_hat H^T + R
        S_innov = H @ Sigma_hat @ H.T + self.R
        if np.any(np.isnan(S_innov)) or np.any(np.isinf(S_innov)):
            self.get_logger().warn('Matriz de innovación inválida, cancelando corrección')
            return
        self.get_logger().debug(f'S_innov =\n{S_innov}')

        # 6) Ganancia de Kalman K = Σ_hat H^T S^{-1}
        try:
            K = Sigma_hat @ H.T @ np.linalg.inv(S_innov)
        except np.linalg.LinAlgError:
            self.get_logger().warn('Problema al invertir S_innov, cancelando corrección')
            return
        self.get_logger().debug(f'Kalman gain K =\n{K}')

        # 7) Innovación (residuo) y normalizar ángulo
        y_innov = self.z_aruco - z_hat
        y_innov[1, 0] = (y_innov[1, 0] + math.pi) % (2 * math.pi) - math.pi
        self.get_logger().debug(f'y_innov = [{y_innov[0,0]:.3f}, {y_innov[1,0]:.3f}]')

        # 8) Corrección del estado: μ_corr = μ_hat + K y
        mu_corr = mu_hat + K @ y_innov
        mu_corr[2, 0] = (mu_corr[2, 0] + math.pi) % (2 * math.pi) - math.pi
        self.get_logger().info(
            f'Corrected mu = [{mu_corr[0,0]:.3f}, {mu_corr[1,0]:.3f}, {mu_corr[2,0]:.3f}]'
        )

        # 9) Corrección de covarianza: Σ_corr = (I - K H) Σ_hat
        I3 = np.eye(3)
        Sigma_corr = (I3 - K @ H) @ Sigma_hat
        self.get_logger().debug(f'Corrected Sigma =\n{Sigma_corr}')

        # 10) Preparar y publicar mensaje Odometry corregido (/odom_ekf)
        odom_msg = Odometry()
        now = self.get_clock().now().to_msg()
        odom_msg.header.stamp = now
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_link'

        # a) Asignar pose corregida
        odom_msg.pose.pose.position.x = float(mu_corr[0, 0])
        odom_msg.pose.pose.position.y = float(mu_corr[1, 0])
        odom_msg.pose.pose.position.z = 0.0

        q = transforms3d.euler.euler2quat(0, 0, float(mu_corr[2, 0]))
        odom_msg.pose.pose.orientation.x = q[1]
        odom_msg.pose.pose.orientation.y = q[2]
        odom_msg.pose.pose.orientation.z = q[3]
        odom_msg.pose.pose.orientation.w = q[0]

        # b) Convertir covarianza 3×3 a 6×6
        cov6 = np.zeros((6, 6))
        cov6[0, 0] = Sigma_corr[0, 0]
        cov6[1, 1] = Sigma_corr[1, 1]
        cov6[5, 5] = Sigma_corr[2, 2]
        cov6[0, 5] = cov6[5, 0] = Sigma_corr[0, 2]
        cov6[1, 5] = cov6[5, 1] = Sigma_corr[1, 2]
        odom_msg.pose.covariance = cov6.flatten().tolist()

        # c) Publicar Odometry filtrado
        self.pub_odom_ekf.publish(odom_msg)
        self.get_logger().info('Published /odom_ekf with corrected pose')

        # 11) Publicar TF (odom → base_link)
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = float(mu_corr[0, 0])
        t.transform.translation.y = float(mu_corr[1, 0])
        t.transform.translation.z = 0.0
        t.transform.rotation.x = q[1]
        t.transform.rotation.y = q[2]
        t.transform.rotation.z = q[3]
        t.transform.rotation.w = q[0]
        self.tf_broadcaster.sendTransform(t)
        self.get_logger().debug('Published TF odom→base_link')

        # 12) Actualizar estado interno del EKF
        self.mu = mu_corr
        self.Sigma = Sigma_corr

        # 13) Limpiar medición ArUco para no reutilizarla
        self.z_aruco = None
        self.marker_id = None


def main(args=None):
    rclpy.init(args=args)
    node = EKFLocalisation()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
