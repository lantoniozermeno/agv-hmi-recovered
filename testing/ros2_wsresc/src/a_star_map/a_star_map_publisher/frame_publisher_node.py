import rclpy
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState, LaserScan
import transforms3d # Asegúrate de tenerlo instalado: pip install transforms3d
import numpy as np
from nav_msgs.msg import Odometry

class FramePublisher(Node):

    def __init__(self):
        super().__init__('frame_publisher')
        self.get_logger().info('FramePublisher node has been started.')

        # Declarar y obtener parámetros para el robot y la frecuencia de actualización
        self.declare_parameter('wheel_radius', 0.05)   # metros
        self.declare_parameter('wheel_base', 0.159)     # metros
        self.declare_parameter('update_frequency', 20.0) # Hz, frecuencia de publicación TF/JointState

        self.r = self.get_parameter('wheel_radius').get_parameter_value().double_value
        self.l = self.get_parameter('wheel_base').get_parameter_value().double_value
        update_frequency = self.get_parameter('update_frequency').get_parameter_value().double_value

        if update_frequency > 0:
            self.dt = 1.0 / update_frequency
        else:
            self.get_logger().warn('Update frequency is zero or negative. Setting dt to 0.05s.')
            self.dt = 0.05

        self.get_logger().info(f'Robot parameters: Wheel Radius = {self.r:.3f} m, Wheel Base = {self.l:.3f} m')
        self.get_logger().info(f'Node update frequency: {1.0/self.dt:.1f} Hz (dt = {self.dt:.3f} s)')

        # Initial position and orientation (will be updated by Odometry callback)
        # Estas variables almacenan la pose del robot recibida de /odom,
        # pero no se usan directamente para publicar odom -> base_footprint TF aquí.
        # Se usan para el cálculo de las posiciones de las articulaciones de las ruedas.
        self.current_vel_linear_x = 0.0
        self.current_vel_angular_z = 0.0

        # >>>>>>>>> CORRECCIÓN CLAVE AQUÍ <<<<<<<<<
        # Inicializar las posiciones de las articulaciones de las ruedas
        self.left_pos = 0.0
        self.right_pos = 0.0

        # Transform broadcasters
        # Eliminamos br_map2odom y br_odom2footprint porque simple_robot_simulator ya los publica.
        # Solo necesitamos el broadcaster para las TFs estáticas o TFs de sensores.
        self.br_footprint2lidar = TransformBroadcaster(self)

        # JointState publisher
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)

        # Odometry subscriber - QoS por defecto (10) es suficiente
        # Se suscribe a /odom para obtener las velocidades del robot para calcular JointStates.
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        # LaserScan subscriber (Se mantiene, pero no se usa su timestamp activamente)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.laser_callback, 10)

        # Initialize JointState message
        self.joint_msg = JointState()
        self.joint_msg.name = ['wheel_left_joint', 'wheel_right_joint']
        self.joint_msg.position = [0.0, 0.0]

        # Timer for publishing transforms (base_footprint -> laser) and JointState at a fixed rate
        self.timer = self.create_timer(self.dt, self.timer_callback)

    def laser_callback(self, msg):
        # Este callback está actualmente vacío. Si no planeas usar la información del LaserScan,
        # puedes eliminar este método y la suscripción correspondiente.
        pass

    def odom_callback(self, msg):
        """
        Callback para recibir mensajes de Odometría.
        Actualiza las velocidades del robot para el cálculo de JointStates.
        """
        # Ya no necesitamos la pose (x, y, yaw) aquí para publicar TF,
        # ya que el simulador lo hace.
        # Solo necesitamos las velocidades para animar las ruedas.
        self.current_vel_linear_x = msg.twist.twist.linear.x
        self.current_vel_angular_z = msg.twist.twist.angular.z

    def timer_callback(self):
        """
        Función que se ejecuta periódicamente para publicar las transformaciones TF
        estáticas del robot y las posiciones de las articulaciones de las ruedas.
        """
        now = self.get_clock().now().to_msg()

        # --- map -> odom --- Y --- odom -> base_footprint ---
        # ESTAS TRANSFORMADAS AHORA SON PUBLICADAS POR simple_robot_simulator.py
        # NO DEBEN PUBLICARSE AQUÍ PARA EVITAR DUPLICIDAD Y CONFLICTOS DE TF.
        # Las líneas que las generaban y enviaban han sido REMOVIDAS.

        # --- base_footprint -> laser --- (Transformación del sensor, relativo a la base)
        # Esta es la TF estática que define la posición del LiDAR en tu robot.
        tf_lidar = TransformStamped()
        tf_lidar.header.stamp = now
        tf_lidar.header.frame_id = 'base_footprint'
        # Asegúrate que 'laser' o 'lidar_link' es el nombre del link del LiDAR en tu URDF.
        # Yo usaré 'laser' como en tu URDF `puzzlebot_jetson_lidar.urdf`.
        tf_lidar.child_frame_id = 'laser'

        # Estas son las posiciones y rotaciones del sensor RELATIVAS a base_footprint.
        # Ajusta estos valores para que coincidan con la configuración de tu URDF.
        # Ejemplo: Si el LiDAR está 0.1m por encima de la base y centrado:
        tf_lidar.transform.translation.x = 0.0  # Desplazamiento X desde el centro de base_footprint
        tf_lidar.transform.translation.y = 0.0  # Desplazamiento Y desde el centro de base_footprint
        tf_lidar.transform.translation.z = 0.1  # Desplazamiento Z (altura) desde el centro de base_footprint

        # Rotación del LiDAR (si no está alineado con la base, ej. si apunta hacia abajo/arriba)
        # Cuaternión para rotación cero (alineado con base_footprint)
        q_lidar = transforms3d.euler.euler2quat(0, 0, 0) # Roll, Pitch, Yaw
        tf_lidar.transform.rotation.x = q_lidar[1]
        tf_lidar.transform.rotation.y = q_lidar[2]
        tf_lidar.transform.rotation.z = q_lidar[3]
        tf_lidar.transform.rotation.w = q_lidar[0]
        self.br_footprint2lidar.sendTransform(tf_lidar)

        # --- JointStates ---
        # Calcular las velocidades angulares de las ruedas a partir de las velocidades del robot
        # obtenidas de la odometría del simulador.
        wr = (self.current_vel_linear_x + self.current_vel_angular_z * self.l / 2.0) / self.r
        wl = (self.current_vel_linear_x - self.current_vel_angular_z * self.l / 2.0) / self.r

        # Integrar las velocidades angulares para obtener la posición angular de cada rueda
        # (Esto hace que las ruedas "giren" en RViz)
        self.right_pos += wr * self.dt
        self.left_pos += wl * self.dt

        # Publicar el mensaje JointState
        self.joint_msg.header.stamp = now
        self.joint_msg.position[0] = self.left_pos  # wheel_left_joint
        self.joint_msg.position[1] = self.right_pos # wheel_right_joint
        self.joint_pub.publish(self.joint_msg)


def main(args=None):
    rclpy.init(args=args)
    node = FramePublisher()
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