import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import numpy as np
import math
import transforms3d.euler 
import tf2_ros

class PathFollowerNode(Node):
    def __init__(self):
        super().__init__('path_follower_node')
        self.get_logger().info('PathFollowerNode has been started.')

        #Declarar y obtener parámetros
        self.declare_parameter('lookahead_distance', 0.3)  
        self.declare_parameter('path_tolerance', 0.1)     
        self.declare_parameter('update_frequency', 10.0)  
        self.declare_parameter('max_linear_velocity', 0.2) 
        self.declare_parameter('max_angular_velocity', 0.5) 
        self.declare_parameter('kp_angular', 2.5)         
        self.declare_parameter('kp_linear', 0.5)          

        self.lookahead_distance = self.get_parameter('lookahead_distance').get_parameter_value().double_value
        self.path_tolerance = self.get_parameter('path_tolerance').get_parameter_value().double_value
        update_frequency = self.get_parameter('update_frequency').get_parameter_value().double_value
        self.max_linear_velocity = self.get_parameter('max_linear_velocity').get_parameter_value().double_value
        self.max_angular_velocity = self.get_parameter('max_angular_velocity').get_parameter_value().double_value
        self.kp_angular = self.get_parameter('kp_angular').get_parameter_value().double_value
        self.kp_linear = self.get_parameter('kp_linear').get_parameter_value().double_value


        if update_frequency > 0:
            self.dt = 1.0 / update_frequency
        else:
            self.get_logger().warn('Update frequency is zero or negative. Setting dt to 0.1s.')
            self.dt = 0.1

        self.get_logger().info(f'Lookahead Distance: {self.lookahead_distance:.2f} m')
        self.get_logger().info(f'Path Tolerance: {self.path_tolerance:.2f} m')
        self.get_logger().info(f'Node update frequency: {1.0/self.dt:.1f} Hz (dt = {self.dt:.3f} s)')
        self.get_logger().info(f'Max Linear Velocity: {self.max_linear_velocity:.2f} m/s')
        self.get_logger().info(f'Max Angular Velocity: {self.max_angular_velocity:.2f} rad/s')
        self.get_logger().info(f'Kp Angular: {self.kp_angular:.2f}, Kp Linear: {self.kp_linear:.2f}')


        # BEST_EFFORT para datos que cambian rápido como Odometría y Path,
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1, # Solo queremos el último mensaje
            durability=DurabilityPolicy.VOLATILE # El publisher no retiene mensajes para nuevos suscriptores
        )

        self.path_sub = self.create_subscription(Path, '/planned_path', self.path_callback, qos_profile)
        self.get_logger().info('Subscribed to /planned_path')

        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, qos_profile)
        self.get_logger().info('Subscribed to /odom')

        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.get_logger().info('Publishing to /cmd_vel')

        self.goal_pose_pub = self.create_publisher(PoseStamped, '/pure_pursuit_target_point', 10)
        self.get_logger().info('Publishing target point to /pure_pursuit_target_point for visualization.')


        self.current_path = None
        self.current_robot_pose = None 
        self.path_index = 0 

        self.timer = self.create_timer(self.dt, self.timer_callback) # Frecuencia de actualización

    def path_callback(self, msg: Path):
        """
        Callback para recibir una nueva ruta planificada.
        """
        if not msg.poses:
            self.get_logger().warn('Received an empty path. Ignoring.')
            self.current_path = None
            return
        
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

        for _ in range(2):     
            new_pts = []
            for j in range(len(pts)-1):
                p0, p1 = pts[j], pts[j+1]
                new_pts += [
                    (0.75*p0[0] + 0.25*p1[0], 0.75*p0[1] + 0.25*p1[1]),
                    (0.25*p0[0] + 0.75*p1[0], 0.25*p0[1] + 0.75*p1[1])
                ]
            pts = new_pts

        smoothed = []
        for x,y in pts:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.orientation.w = 1.0
            smoothed.append(ps)
        self.current_path = smoothed

        self.path_index = 0
        self.get_logger().info(f'New path received: raw={len(msg.poses)} pts, smooth={len(self.current_path)} pts')

    def odom_callback(self, msg: Odometry):
        """
        Callback para recibir mensajes de Odometría.
        Almacena la pose actual del robot.
        """
        self.current_robot_pose = msg.pose.pose 

    def timer_callback(self):
        """
        Lógica principal del seguidor de trayectoria (Pure Pursuit).
        Se ejecuta periódicamente.
        """
        if self.current_path is None or self.current_robot_pose is None:
            # Si no hay ruta o pose del robot, el robot no puede moverse
            self.publish_zero_cmd_vel("No path or robot pose available.")
            return

        #Buscar el punto de referencia (lookahead point) en la ruta
        target_point_pose = self.find_target_point()

        if target_point_pose is None:
            # Si no se encontró un punto de referencia, se ha llegado al final de la ruta
            self.publish_zero_cmd_vel("Reached end of path or no valid target point found.")
            self.current_path = None # Marca la ruta como completada
            return

        goal_pose_msg = PoseStamped()
        goal_pose_msg.header.stamp = self.get_clock().now().to_msg()
        goal_pose_msg.header.frame_id = 'map' 
        goal_pose_msg.pose = target_point_pose
        self.goal_pose_pub.publish(goal_pose_msg)

        cmd_vel_msg = Twist()

        robot_x = self.current_robot_pose.position.x
        robot_y = self.current_robot_pose.position.y
        
        # Obtener el yaw actual del robot desde el cuaternión de la odometría
        q_robot = [self.current_robot_pose.orientation.w,
                   self.current_robot_pose.orientation.x,
                   self.current_robot_pose.orientation.y,
                   self.current_robot_pose.orientation.z]
        robot_yaw = transforms3d.euler.quat2euler(q_robot)[2] 

        target_x = target_point_pose.position.x
        target_y = target_point_pose.position.y
        
        # Calcular el ángulo desde la posición actual del robot hasta el punto de referencia
        angle_to_target = np.arctan2(target_y - robot_y, target_x - robot_x)
        
        # Calcular el error de ángulo (diferencia entre el ángulo deseado y el yaw del robot)
        angle_error = self.normalize_angle(angle_to_target - robot_yaw)

        # Calcular distancia al punto de referencia (para velocidad lineal)
        dist_to_target = np.sqrt((target_x - robot_x)**2 + (target_y - robot_y)**2)
        
        # Velocidad angular: proporcional al error de ángulo
        angular_velocity = self.kp_angular * angle_error
        
        # Velocidad lineal: proporcional a la distancia restante (o constante si prefieres)
        # Se asegura que la velocidad lineal sea positiva (ir hacia adelante)
        linear_velocity = self.kp_linear * dist_to_target 

        linear_velocity *= max(0.0, math.cos(angle_error))
        
        linear_velocity = np.clip(linear_velocity, 0, self.max_linear_velocity)
        angular_velocity = np.clip(angular_velocity, -self.max_angular_velocity, self.max_angular_velocity)

        cmd_vel_msg.linear.x = linear_velocity
        cmd_vel_msg.angular.z = angular_velocity
        self.cmd_vel_pub.publish(cmd_vel_msg)

    def find_target_point(self):
        """
        Implementación del método Pure Pursuit para encontrar el punto de referencia.
        """
        robot_x = self.current_robot_pose.position.x
        robot_y = self.current_robot_pose.position.y

        # Avanza el índice de la ruta si el robot ya ha pasado los puntos anteriores
        while self.path_index < len(self.current_path) -1:
            current_path_point_pose = self.current_path[self.path_index].pose
            dist_to_current_point = np.sqrt((current_path_point_pose.position.x - robot_x)**2 + 
                                            (current_path_point_pose.position.y - robot_y)**2)
            if dist_to_current_point < self.path_tolerance:
                self.path_index += 1
            else:
                break 

        # Buscar el punto de referencia "lookahead" desde el path_index actual
        target_point_pose = None
        for i in range(self.path_index, len(self.current_path)):
            path_point_pose = self.current_path[i].pose
            point_x = path_point_pose.position.x
            point_y = path_point_pose.position.y
            
            distance_from_robot = np.sqrt((point_x - robot_x)**2 + (point_y - robot_y)**2)
            
            # El primer punto que esté a lookahead_distance o más es nuestro objetivo
            if distance_from_robot >= self.lookahead_distance:
                target_point_pose = path_point_pose
                break 
        
        # Si no se encontró ningún punto más allá de lookahead_distance
        if target_point_pose is None and self.current_path:
            # Si el robot está cerca del ÚLTIMO punto de la ruta, consideramos que la ruta está completa.
            last_point_pose = self.current_path[-1].pose
            dist_to_last = np.sqrt((last_point_pose.position.x - robot_x)**2 + 
                                   (last_point_pose.position.y - robot_y)**2)
            
            if dist_to_last < self.path_tolerance: 
                return None 
            else:
                # Si no hemos llegado al último punto, lo establecemos como objetivo final
                target_point_pose = last_point_pose
        
        return target_point_pose

    def normalize_angle(self, angle):
        """
        Normaliza un ángulo a un rango de [-pi, pi].
        """
        return (angle + np.pi) % (2 * np.pi) - np.pi

    def publish_zero_cmd_vel(self, reason=""):
        """
        Publica un comando de velocidad cero para detener el robot.
        """
        cmd_vel_msg = Twist()
        cmd_vel_msg.linear.x = 0.0
        cmd_vel_msg.angular.z = 0.0
        self.cmd_vel_pub.publish(cmd_vel_msg)
        if reason:
            self.get_logger().info(f'Stopping robot: {reason}')


def main(args=None):
    rclpy.init(args=args)
    node = PathFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Node stopped cleanly by Ctrl-C.')
    except Exception as e:
        node.get_logger().error(f'An unexpected error occurred: {e}')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()