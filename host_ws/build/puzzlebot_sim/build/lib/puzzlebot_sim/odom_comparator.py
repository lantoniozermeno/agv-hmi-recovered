import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
import math
import transforms3d.euler as t3e

class OdomComparator(Node):
    def __init__(self):
        super().__init__('odom_comparator')
        # Suscribirse a la odometría “cruda” que publica DeadReckoning
        self.sub_odom_raw = self.create_subscription(
            Odometry,
            '/odom',
            self.cb_odom_raw,
            10
        )
        # Suscribirse a la odometría filtrada que publica tu nodo EKF (Código 1)
        self.sub_odom_ekf = self.create_subscription(
            Odometry,
            '/odom_ekf',
            self.cb_odom_ekf,
            10
        )

        self.last_raw = None   # último mensaje recibido de /odom
        self.last_ekf = None   # último mensaje recibido de /odom_ekf

        # Cada 0.1 s calculamos y mostramos el error
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.get_logger().info('OdomComparator initialized')

    def cb_odom_raw(self, msg: Odometry):
        """Callback para odometría cruda (/odom)."""
        self.last_raw = msg

    def cb_odom_ekf(self, msg: Odometry):
        """Callback para odometría filtrada (/odom_ekf)."""
        self.last_ekf = msg

    def timer_callback(self):
        """
        Cada 0.1 s calculamos la diferencia de posición y orientación
        entre el último /odom y el último /odom_ekf.
        """
        if self.last_raw is None or self.last_ekf is None:
            return

        # Extraer posición (x,y) de /odom
        xr = self.last_raw.pose.pose.position.x
        yr = self.last_raw.pose.pose.position.y
        # Extraer yaw de /odom (xr,yr,θr)
        qr = self.last_raw.pose.pose.orientation
        _, _, theta_r = t3e.quat2euler([qr.w, qr.x, qr.y, qr.z])

        # Extraer posición (x,y) de /odom_ekf
        xe = self.last_ekf.pose.pose.position.x
        ye = self.last_ekf.pose.pose.position.y
        # Extraer yaw de /odom_ekf (xe,ye,θe)
        qe = self.last_ekf.pose.pose.orientation
        _, _, theta_e = t3e.quat2euler([qe.w, qe.x, qe.y, qe.z])

        # Error en XY (distancia euclídea)
        err_xy = math.hypot(xr - xe, yr - ye)

        # Error en θ, normalizado a [-π, +π]
        dtheta = theta_r - theta_e
        dtheta = (dtheta + math.pi) % (2 * math.pi) - math.pi
        err_deg = math.degrees(abs(dtheta))

        self.get_logger().info(
            f'Error XY = {err_xy:.3f} m,  Error θ = {err_deg:.2f}°'
        )

def main(args=None):
    rclpy.init(args=args)
    node = OdomComparator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
