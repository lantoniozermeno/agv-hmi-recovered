import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2
import numpy as np
import os

class PuzzleBotAligner(Node):
    def __init__(self):
        super().__init__('puzzlebot_aligner')
        self.bridge = CvBridge()

        # Publicador para comandos de movimiento (MOVIDO AL PRINCIPIO PARA ASEGURAR INICIALIZACIÓN)
        self.publisher_cmd_vel = self.create_publisher(Twist, '/cmd_vel', 10) # Tópico de comandos de velocidad de tu PuzzleBot

        # Declaración de parámetros para el modo de operación de la cámara
        self.declare_parameter('use_image_file', False) # Si es True, lee de archivo; si es False, usa cámara/tópico
        self.declare_parameter('image_path', 'src/puzzlebot_align_pkg/images/trailer_example.png') # Ruta a la imagen de prueba
        self.declare_parameter('use_webcam', True) # Si es True, usa la webcam de la PC (prioridad sobre tópico ROS si no es imagen)

        # Obtener los valores de los parámetros
        self.use_image_file = self.get_parameter('use_image_file').get_parameter_value().bool_value
        self.image_path = self.get_parameter('image_path').get_parameter_value().string_value
        self.use_webcam = self.get_parameter('use_webcam').get_parameter_value().bool_value

        # Lógica para seleccionar la fuente de la imagen
        if self.use_image_file:
            # Modo: Cargar imagen desde archivo
            self.get_logger().info(f"Loading image from file: {self.image_path}")
            if not os.path.exists(self.image_path):
                self.get_logger().error(f"Image file not found at: {self.image_path}. Please check the path and if the file exists.")
                rclpy.shutdown() # Terminar el nodo si la imagen no existe
                return
            self.current_image = cv2.imread(self.image_path)
            if self.current_image is None:
                self.get_logger().error(f"Failed to load image from: {self.image_path}. Check if the file is a valid image.")
                rclpy.shutdown()
                return
            # Crear un timer para procesar la imagen a una tasa fija (simulando un stream)
            self.timer = self.create_timer(0.1, self.process_static_image) # Procesa cada 100ms
        elif self.use_webcam:
            # Modo: Usar webcam de la PC
            self.get_logger().info("Using webcam as image source.")
            self.cap = cv2.VideoCapture(0) # 0 para la cámara predeterminada (puedes probar 1, 2, etc. si tienes varias)
            if not self.cap.isOpened():
                self.get_logger().error("Could not open webcam. Ensure it's connected, not in use by another application, and permissions are set (e.g., 'sudo usermod -a -G video $USER').")
                rclpy.shutdown()
                return
            # Crear un timer para capturar y procesar frames de la webcam
            self.timer = self.create_timer(0.033, self.process_webcam_frame) # Aproximadamente 30 FPS
        else:
            # Modo: Suscribirse a tópico de cámara de ROS (para el PuzzleBot real)
            self.get_logger().info("Subscribing to camera topic /camera/image_raw.")
            self.subscription = self.create_subscription(
                Image,
                '/camera/image_raw',  # Tópico de la imagen de tu cámara del robot
                self.image_callback,
                10
            )
            self.subscription  # Evita advertencia de variable no usada

        # Declaración y obtención de los parámetros de alineación
        self.declare_parameter('target_width_pixels', 300) # Ancho esperado del trailer en píxeles cuando está bien alineado
        self.declare_parameter('target_center_x_pixels', 320) # Centro X esperado del trailer en píxeles (si la imagen es 640x480, 320 es el centro)
        self.declare_parameter('distance_per_pixel_x', 0.001) # Metros por píxel de desplazamiento en X para control lineal
        self.declare_parameter('angular_speed_per_pixel_offset', 0.005) # Radianes/segundo por píxel de offset en X para giro

        self.target_width_pixels = self.get_parameter('target_width_pixels').get_parameter_value().integer_value
        self.target_center_x_pixels = self.get_parameter('target_center_x_pixels').get_parameter_value().integer_value
        self.distance_per_pixel_x = self.get_parameter('distance_per_pixel_x').get_parameter_value().double_value
        self.angular_speed_per_pixel_offset = self.get_parameter('angular_speed_per_pixel_offset').get_parameter_value().double_value

        self.get_logger().info('PuzzleBotAligner Node initialized.')

    # Método para procesar una imagen estática (si use_image_file es True)
    def process_static_image(self):
        if self.current_image is not None:
            self.process_image_frame(self.current_image.copy()) # Usa .copy() para evitar modificar la imagen original
        else:
            self.get_logger().error("No static image loaded to process.")

    # Método para procesar un frame de la webcam (si use_webcam es True)
    def process_webcam_frame(self):
        ret, frame = self.cap.read() # Captura un frame de la cámara
        if ret:
            self.process_image_frame(frame)
        else:
            self.get_logger().error("Failed to grab frame from webcam. Is the camera still connected or permissions correct?")
            # Puedes decidir si apagar el nodo o intentarlo de nuevo (mantendremos el log por ahora)

    # Método principal de procesamiento de imagen, llamado por cualquiera de las fuentes
    def process_image_frame(self, cv_image):
        # 1. Pre-procesamiento de la imagen
        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0) # Suaviza para reducir ruido

        # 2. Detección de características (ejemplo: detección de bordes y rectángulos)
        # Puedes experimentar con diferentes técnicas: Canny, Thresholding, Hough, etc.
        edges = cv2.Canny(blurred, 50, 150) # Detecta bordes
        contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE) # Encuentra contornos

        target_found = False
        target_bbox = None
        largest_area = 0

        for cnt in contours:
            # Aproximar el contorno a un polígono para simplificar
            perimeter = cv2.arcLength(cnt, True)
            approx = cv2.approxPolyDP(cnt, 0.04 * perimeter, True)

            # Si el contorno tiene 4 vértices, es un posible rectángulo (como la parte trasera de un tráiler)
            if len(approx) == 4:
                x, y, w, h = cv2.boundingRect(approx) # Obtiene el rectángulo delimitador
                area = w * h

                # Filtrar contornos por tamaño y relación de aspecto para identificar el tráiler
                # Ajusta estos valores según el tamaño real de tu imagen de tráiler y cómo se ve en la cámara
                min_area = 5000       # Área mínima de un contorno para ser considerado
                max_area = 100000     # Área máxima de un contorno
                min_aspect_ratio = 1.0  # Ancho / Alto mínimo esperado
                max_aspect_ratio = 3.0  # Ancho / Alto máximo esperado

                if min_area < area < max_area:
                    aspect_ratio = float(w) / h
                    if min_aspect_ratio < aspect_ratio < max_aspect_ratio:
                        if area > largest_area:
                            largest_area = area
                            target_bbox = (x, y, w, h)
                            target_found = True

        twist_msg = Twist()
        twist_msg.linear.x = 0.0
        twist_msg.angular.z = 0.0

        if target_found and target_bbox is not None:
            x, y, w, h = target_bbox
            cv2.rectangle(cv_image, (x, y), (x + w, y + h), (0, 255, 0), 2) # Dibuja el rectángulo detectado

            # Calcular el centro X del objeto detectado
            center_x_detected = x + w / 2

            # 3. Estimación de posición y cálculo de ajustes
            # Offset horizontal en píxeles (cuánto está desviado del centro objetivo)
            offset_x_pixels = self.target_center_x_pixels - center_x_detected

            # Control angular: girar para centrar el tráiler
            # Un offset positivo significa que el tráiler está a la izquierda del centro deseado,
            # por lo que el robot necesita girar a la derecha (velocidad angular negativa si Z+ es CCW)
            # o a la izquierda (velocidad angular positiva si Z+ es CCW). Ajusta el signo si tu robot tiene otra convención.
            twist_msg.angular.z = -offset_x_pixels * self.angular_speed_per_pixel_offset

            # Control lineal: avanzar o retroceder para alcanzar el ancho objetivo (distancia)
            # Si el ancho detectado es menor que el objetivo, el robot está lejos y necesita avanzar.
            # Si es mayor, está muy cerca y necesita retroceder.
            width_offset = self.target_width_pixels - w
            twist_msg.linear.x = width_offset * self.distance_per_pixel_x

            # Limitar las velocidades para evitar movimientos bruscos
            max_linear_speed = 0.1 # m/s
            max_angular_speed = 0.3 # rad/s
            twist_msg.linear.x = np.clip(twist_msg.linear.x, -max_linear_speed, max_linear_speed)
            twist_msg.angular.z = np.clip(twist_msg.angular.z, -max_angular_speed, max_angular_speed)

            # Detener el robot si está lo suficientemente cerca y centrado (dentro de la tolerancia)
            tolerance_x_pixels = 10 # Umbral de tolerancia en píxeles para el centrado horizontal
            tolerance_width_pixels = 20 # Umbral de tolerancia en píxeles para el ancho (distancia)
            if abs(offset_x_pixels) < tolerance_x_pixels and abs(width_offset) < tolerance_width_pixels:
                twist_msg.linear.x = 0.0
                twist_msg.angular.z = 0.0
                self.get_logger().info("Alineación completada!")

            # Imprimir información de depuración
            self.get_logger().info(f"Offset X: {offset_x_pixels:.2f}px, Width: {w}px (Target: {self.target_width_pixels}px), Cmd Lin X: {twist_msg.linear.x:.2f}, Cmd Ang Z: {twist_msg.angular.z:.2f}")
        else:
            # Si el tráiler no se detecta, detener el robot
            self.get_logger().warn("Tráiler no detectado. Deteniendo PuzzleBot.")
            twist_msg.linear.x = 0.0
            twist_msg.angular.z = 0.0

        # 4. Publicación de comandos de movimiento
        self.publisher_cmd_vel.publish(twist_msg)

        # Mostrar la imagen con las detecciones (para depuración visual)
        cv2.imshow("PuzzleBot Alignment", cv_image)
        cv2.waitKey(1) # Espera 1ms para actualizar la ventana

    # Callback para cuando el nodo se suscribe a un tópico de imagen de ROS
    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            self.process_image_frame(cv_image)
        except Exception as e:
            self.get_logger().error(f"Error converting ROS image message to OpenCV image: {e}")
            return

    # Método llamado cuando el nodo se destruye (para liberar recursos de la webcam)
    def destroy_node(self):
        if self.use_webcam and hasattr(self, 'cap'):
            self.cap.release() # Libera la cámara web
        cv2.destroyAllWindows() # Cierra todas las ventanas de OpenCV
        super().destroy_node() # Llama al destructor de la clase base Node

def main(args=None):
    rclpy.init(args=args) # Inicializa la librería ROS2 para Python
    puzzlebot_aligner = PuzzleBotAligner() # Crea una instancia de tu nodo
    rclpy.spin(puzzlebot_aligner) # Mantiene el nodo activo y procesando callbacks
    puzzlebot_aligner.destroy_node() # Destruye el nodo limpiamente al salir
    rclpy.shutdown() # Cierra la librería ROS2 para Python

if __name__ == '__main__':
    main()