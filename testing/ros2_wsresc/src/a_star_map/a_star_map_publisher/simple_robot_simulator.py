import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped, TransformStamped, Quaternion # Importamos Quaternion explícitamente
from nav_msgs.msg import Odometry
from std_msgs.msg import Header
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy # Importar políticas QoS
from scipy.spatial.transform import Rotation as R
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import PoseWithCovarianceStamped

class PuzzlebotSimulator(Node):
    def __init__(self):
        super().__init__('puzzlebot_simulator')
        self.get_logger().info("Puzzlebot Simulator Node Started - Publishing Odom and TF")

        # 1. Declarar y obtener parámetros
        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('wheelbase', 0.159)
        self.declare_parameter('update_frequency', 50.0) # Hz

        self.wheel_radius = self.get_parameter('wheel_radius').get_parameter_value().double_value
        self.wheelbase = self.get_parameter('wheelbase').get_parameter_value().double_value
        update_frequency = self.get_parameter('update_frequency').get_parameter_value().double_value

        if update_frequency > 0:
            self.dt_timer = 1.0 / update_frequency # dt para el temporizador
        else:
            self.get_logger().warn('Update frequency is zero or negative. Setting dt_timer to 0.02s.')
            self.dt_timer = 0.02

        self.get_logger().info(f'Robot parameters: Wheel Radius = {self.wheel_radius:.3f} m, Wheel Base = {self.wheelbase:.3f} m')
        self.get_logger().info(f'Simulator update frequency: {1.0/self.dt_timer:.1f} Hz (dt_timer = {self.dt_timer:.3f} s)')

        # Pose inicial del robot en el frame 'odom'
        self.pose_x = 0.0
        self.pose_y = 0.0
        self.pose_theta = 0.0 # En radianes

        # Velocidades que recibirá del control.py (o path_follower_node.py en tu caso)
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0

        # QoS profile para suscripciones (comandos, pose inicial)
        # BEST_EFFORT es apropiado para datos que pueden perderse sin afectar la coherencia a largo plazo
        # (se espera un flujo continuo de actualizaciones)
        qos_profile_sub = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # QoS profile para publicaciones (Odometría)
        # RELIABLE asegura que los mensajes se entreguen (útil para odometría que otros nodos consumen)
        # Depth de 10 para mantener un buffer de los últimos mensajes
        qos_profile_pub = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE, 
            history=HistoryPolicy.KEEP_LAST,
            depth=10 
        )

        # Suscriptor de comandos de velocidad (desde /cmd_vel)
        self.cmd_subscriber = self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, qos_profile_sub)

        # Publicador de la Odometría (pose y velocidad del robot) en el tópico /odom
        self.odom_pub = self.create_publisher(Odometry, '/odom', qos_profile_pub)

        # Suscriptor a la pose inicial de RViz2 (para resetear el simulador)
        self.initial_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/initialpose',
            self.initial_pose_callback,
            qos_profile_sub
        )

        # Objeto para publicar las transformadas TF (map -> odom y odom -> base_footprint)
        self.tf_broadcaster = TransformBroadcaster(self)

        # Temporizador para actualizar la simulación y publicar la odometría
        self.timer = self.create_timer(self.dt_timer, self.update_simulation)
        self.last_time = self.get_clock().now() # Inicializa el tiempo para calcular dt

    def cmd_callback(self, msg: Twist):
        """
        Callback para recibir los comandos de velocidad (Twist) del robot.
        """
        self.linear_velocity = msg.linear.x
        self.angular_velocity = msg.angular.z
        # self.get_logger().debug(f"Received cmd_vel: v={self.linear_velocity:.2f}, w={self.angular_velocity:.2f}")

    def initial_pose_callback(self, msg: PoseWithCovarianceStamped):
        """
        Callback para recibir la pose inicial del robot desde RViz2 o similar.
        Reinicia la odometría del simulador a esta pose.
        """
        self.pose_x = msg.pose.pose.position.x
        self.pose_y = msg.pose.pose.position.y

        # Extraer yaw del cuaternión usando scipy.spatial.transform.Rotation
        r = R.from_quat([msg.pose.pose.orientation.x,
                         msg.pose.pose.orientation.y,
                         msg.pose.pose.orientation.z,
                         msg.pose.pose.orientation.w])
        # El yaw es el componente Z en Euler (roll, pitch, yaw)
        # r.as_euler('xyz') devuelve un array [roll, pitch, yaw]
        self.pose_theta = r.as_euler('xyz')[2] 

        self.get_logger().info(f"Simulator - Initial pose set to: x={self.pose_x:.2f}, y={self.pose_y:.2f}, theta={math.degrees(self.pose_theta):.2f} deg")
        self.last_time = self.get_clock().now() # Resetear el tiempo para evitar un 'dt' grande inicial al cambiar la pose

    def update_simulation(self):
        """
        Actualiza la pose del robot basándose en las velocidades actuales (cinemática directa)
        y publica la odometría y las transformadas TF.
        """
        current_time = self.get_clock().now()
        # Calcula el delta de tiempo real entre actualizaciones
        dt = (current_time - self.last_time).nanoseconds * 1e-9 
        self.last_time = current_time

        if dt <= 0: # Evitar cálculos si no ha pasado tiempo (ej. justo después de un reset o al inicio)
            return

        # Calcular el cambio en la orientación (yaw)
        delta_theta = self.angular_velocity * dt
        self.pose_theta += delta_theta
        # Normalizar el ángulo theta a [-pi, pi] para mantenerlo en un rango manejable
        self.pose_theta = math.atan2(math.sin(self.pose_theta), math.cos(self.pose_theta))

        # Calcular el cambio en la posición (x, y)
        # Se usa la pose_theta actualizada para una cinemática simple (Euler hacia adelante)
        # Asume que linear_velocity es la velocidad en el centro del robot
        delta_x = self.linear_velocity * math.cos(self.pose_theta) * dt
        delta_y = self.linear_velocity * math.sin(self.pose_theta) * dt
        self.pose_x += delta_x
        self.pose_y += delta_y
        
        # Opcional: Log de la pose del simulador para depuración, pero no saturar
        # self.get_logger().debug(f"[SIM_POSE] x={self.pose_x:.2f}, y={self.pose_y:.2f}, theta={math.degrees(self.pose_theta):.2f}")


        # Convertir el ángulo yaw (pose_theta) a un cuaternión para la pose de mensajes ROS
        # R.from_euler('z', angle) crea una rotación alrededor del eje Z
        # .as_quat() devuelve [x, y, z, w]
        q_rot = R.from_euler('z', self.pose_theta).as_quat()
        q = Quaternion(x=q_rot[0], y=q_rot[1], z=q_rot[2], w=q_rot[3])

        # --- Publicar el mensaje de Odometría (nav_msgs/Odometry) ---
        odom_msg = Odometry()
        odom_msg.header.stamp = current_time.to_msg()
        odom_msg.header.frame_id = 'odom'         # El marco padre de esta odometría
        odom_msg.child_frame_id = 'base_footprint' # El marco del robot que se está estimando

        # Pose (posición y orientación)
        odom_msg.pose.pose.position.x = self.pose_x
        odom_msg.pose.pose.position.y = self.pose_y
        odom_msg.pose.pose.position.z = 0.0 # El robot se mueve en el plano XY
        odom_msg.pose.pose.orientation = q

        # Twist (velocidades lineal y angular)
        odom_msg.twist.twist.linear.x = self.linear_velocity
        odom_msg.twist.twist.linear.y = 0.0 # No hay movimiento lateral en este modelo
        odom_msg.twist.twist.linear.z = 0.0
        odom_msg.twist.twist.angular.x = 0.0
        odom_msg.twist.twist.angular.y = 0.0
        odom_msg.twist.twist.angular.z = self.angular_velocity

        self.odom_pub.publish(odom_msg)

        # --- Publicar las Transformadas TF ---
        # 1. Transformada de 'map' a 'odom'
        # Esta TF suele ser estática o es publicada por un nodo SLAM.
        # Aquí, asumimos que 'map' y 'odom' están alineados al inicio.
        map_to_odom_tf = TransformStamped()
        map_to_odom_tf.header.stamp = current_time.to_msg()
        map_to_odom_tf.header.frame_id = 'map'
        map_to_odom_tf.child_frame_id = 'odom'
        map_to_odom_tf.transform.rotation.w = 1.0 # Cuaternión de identidad (sin rotación)
        map_to_odom_tf.transform.translation.x = 0.0
        map_to_odom_tf.transform.translation.y = 0.0
        map_to_odom_tf.transform.translation.z = 0.0
        self.tf_broadcaster.sendTransform(map_to_odom_tf)

        # 2. Transformada de 'odom' a 'base_footprint'
        # Esta TF representa la pose del robot dentro del frame 'odom'.
        # Es la pose que el simulador está calculando.
        odom_to_base_tf = TransformStamped()
        odom_to_base_tf.header.stamp = current_time.to_msg()
        odom_to_base_tf.header.frame_id = 'odom'
        odom_to_base_tf.child_frame_id = 'base_footprint' # Frame del robot (centro de la base)
        odom_to_base_tf.transform.translation.x = self.pose_x
        odom_to_base_tf.transform.translation.y = self.pose_y
        odom_to_base_tf.transform.translation.z = 0.0
        odom_to_base_tf.transform.rotation = q # Usar el cuaternión calculado
        self.tf_broadcaster.sendTransform(odom_to_base_tf)


def main(args=None):
    rclpy.init(args=args)
    node = PuzzlebotSimulator()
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