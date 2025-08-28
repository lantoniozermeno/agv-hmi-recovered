import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32
import numpy as np

class CmdVelToEncodersNode(Node):
    def __init__(self):
        super().__init__('cmd_vel_to_encoders_node')
        self.get_logger().info('CmdVelToEncodersNode has been started.')

        # 1. Declarar y obtener parámetros
        # Puedes definir valores por defecto aquí. Estos pueden ser sobrescritos
        # por un archivo de parámetros YAML o argumentos en el launch file.
        self.declare_parameter('wheel_radius', 0.05)  #metros
        self.declare_parameter('wheel_base', 0.159)    #metros
        self.declare_parameter('update_frequency', 20.0) # Hz, frecuencia de publicación

        # Obtener los valores de los parámetros
        self.wheel_radius = self.get_parameter('wheel_radius').get_parameter_value().double_value
        self.wheel_base = self.get_parameter('wheel_base').get_parameter_value().double_value
        update_frequency = self.get_parameter('update_frequency').get_parameter_value().double_value

        # Calcular dt a partir de la frecuencia
        if update_frequency > 0:
            self.dt = 1.0 / update_frequency
        else:
            self.get_logger().warn('Update frequency is zero or negative. Setting dt to 0.05s.')
            self.dt = 0.05

        # Mensajes de log con los parámetros actuales
        self.get_logger().info(f'Robot parameters: Wheel Radius = {self.wheel_radius:.3f} m, Wheel Base = {self.wheel_base:.3f} m')
        self.get_logger().info(f'Node update frequency: {1.0/self.dt:.1f} Hz (dt = {self.dt:.3f} s)')

        # Suscriptor al tópico /cmd_vel (desde tu nodo de control)
        # QoS por defecto (10) es suficiente para comandos de velocidad
        self.cmd_vel_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)

        # Publicadores para las velocidades de encoder de las ruedas
        self.encoderR_pub = self.create_publisher(Float32, '/VelocityEncR', 10)
        self.encoderL_pub = self.create_publisher(Float32, '/VelocityEncL', 10)

        # Variables para almacenar las velocidades
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0

        # Temporizador para publicar las velocidades de encoder a una tasa fija (dt)
        self.timer = self.create_timer(self.dt, self.timer_callback)

    def cmd_vel_callback(self, msg):
        """
        Callback para recibir mensajes de Twist.
        Actualiza las velocidades lineal y angular deseadas del robot.
        """
        self.linear_velocity = msg.linear.x
        self.angular_velocity = msg.angular.z
        # Ignoramos msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y
        # ya que son irrelevantes para un robot diferencial 2D.

    def timer_callback(self):
        """
        Calcula las velocidades angulares de las ruedas y las publica.
        Implementa la cinemática inversa de un robot diferencial.
        """
        # Fórmula de cinemática inversa para velocidades de rueda:
        # wr = (v + w * L / 2) / r
        # wl = (v - w * L / 2) / r
        # donde:
        # v = velocidad lineal deseada
        # w = velocidad angular deseada
        # L = distancia entre ruedas (wheel_base)
        # r = radio de las ruedas (wheel_radius)
        # wr = velocidad angular de la rueda derecha
        # wl = velocidad angular de la rueda izquierda
        
        wr = (self.linear_velocity + (self.angular_velocity * self.wheel_base) / 2.0) / self.wheel_radius
        wl = (self.linear_velocity - (self.angular_velocity * self.wheel_base) / 2.0) / self.wheel_radius

        # Publica las velocidades calculadas de encoder
        self.encoderR_pub.publish(Float32(data=wr))
        self.encoderL_pub.publish(Float32(data=wl))

def main(args=None):
    rclpy.init(args=args)
    node = CmdVelToEncodersNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Node stopped cleanly by Ctrl-C.')
    except Exception as e:
        node.get_logger().error(f'An unexpected error occurred: {e}')
    finally:
        # Asegurarse de destruir el nodo y apagar rclpy
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()