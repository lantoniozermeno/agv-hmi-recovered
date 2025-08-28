import rclpy
from rclpy.node import Node
import numpy as np
import cv2
import yaml
from cv2 import aruco
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseWithCovarianceStamped
from cv_bridge import CvBridge
from builtin_interfaces.msg import Time
from std_msgs.msg import Header


class ArucoPoseNode(Node):
    def __init__(self):
        super().__init__('aruco_pose_node')

        # === Parámetros ===
        self.declare_parameter('camera_info_path', 'calibration_matrix.yaml')
        self.declare_parameter('marker_length', 0.06)
        self.marker_length = self.get_parameter('marker_length').value

        # === Cargar calibración ===
        calib_path = '/docker-share/manchester_robotics/ros2_ws/src/puzzlebot_sim/config/calibration_matrix.yaml'
        with open(calib_path, 'r') as file:
            calib_data = yaml.safe_load(file)
        self.K = np.array(calib_data['camera_matrix']['data']).reshape(3, 3)
        self.D = np.array(calib_data['distortion_coefficients']['data'])


        # === OpenCV ArUco setup ===
        self.dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
        self.parameters = aruco.DetectorParameters()
        self.detector = aruco.ArucoDetector(self.dictionary, self.parameters)

        # === ROS Interfaces ===
        self.bridge = CvBridge()
        self.create_subscription(Image, '/video_source/raw', self.image_callback, 10)
        self.publisher = self.create_publisher(PoseWithCovarianceStamped, '/aruco_pose', 10)

        self.get_logger().info('Aruco Pose Node initialized.')

    def image_callback(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        corners, ids, _ = self.detector.detectMarkers(gray)

        if ids is not None:
            self.get_logger().info(f"Detected {len(ids)} ArUco marker(s)")
            for i, corner in enumerate(corners):
                rvec, tvec, _ = aruco.estimatePoseSingleMarkers(corner, self.marker_length, self.K, self.D)

                pose_msg = PoseWithCovarianceStamped()
                pose_msg.header = Header()
                pose_msg.header.stamp = msg.header.stamp
                pose_msg.header.frame_id = 'camera_link'

                pose_msg.pose.pose.position.x = float(tvec[0][0][0])
                pose_msg.pose.pose.position.y = float(tvec[0][0][1])
                pose_msg.pose.pose.position.z = float(tvec[0][0][2])

                # Convertir rvec a quaternion
                rot_mat, _ = cv2.Rodrigues(rvec[0][0])
                quat = self.rotation_matrix_to_quaternion(rot_mat)
                pose_msg.pose.pose.orientation.x = quat[0]
                pose_msg.pose.pose.orientation.y = quat[1]
                pose_msg.pose.pose.orientation.z = quat[2]
                pose_msg.pose.pose.orientation.w = quat[3]

                # Covarianza empírica
                cov = [0.01]*6 + [0.0]*30  # 6 valores diagonales [x, y, z, roll, pitch, yaw]
                pose_msg.pose.covariance = cov

                self.publisher.publish(pose_msg)

                self.get_logger().info(f"[ID {ids[i][0]}] Pos: {tvec[0][0]}, Dist: {np.linalg.norm(tvec[0][0]):.2f}m")

    @staticmethod
    def rotation_matrix_to_quaternion(R):
        # Método directo y compacto para convertir matriz de rotación a quaternion
        q = np.empty(4)
        trace = np.trace(R)
        if trace > 0:
            s = 0.5 / np.sqrt(trace + 1.0)
            q[3] = 0.25 / s
            q[0] = (R[2, 1] - R[1, 2]) * s
            q[1] = (R[0, 2] - R[2, 0]) * s
            q[2] = (R[1, 0] - R[0, 1]) * s
        else:
            if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
                s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
                q[3] = (R[2, 1] - R[1, 2]) / s
                q[0] = 0.25 * s
                q[1] = (R[0, 1] + R[1, 0]) / s
                q[2] = (R[0, 2] + R[2, 0]) / s
            elif R[1, 1] > R[2, 2]:
                s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
                q[3] = (R[0, 2] - R[2, 0]) / s
                q[0] = (R[0, 1] + R[1, 0]) / s
                q[1] = 0.25 * s
                q[2] = (R[1, 2] + R[2, 1]) / s
            else:
                s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
                q[3] = (R[1, 0] - R[0, 1]) / s
                q[0] = (R[0, 2] + R[2, 0]) / s
                q[1] = (R[1, 2] + R[2, 1]) / s
                q[2] = 0.25 * s
        return q[[0, 1, 2, 3]]


def main(args=None):
    rclpy.init(args=args)
    node = ArucoPoseNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
