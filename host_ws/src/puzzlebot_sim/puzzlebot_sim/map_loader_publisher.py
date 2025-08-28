import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Header
import yaml
import numpy as np
from PIL import Image 
import os
from ament_index_python.packages import get_package_share_directory
from tf2_ros import TransformBroadcaster 
from geometry_msgs.msg import TransformStamped 


class MapLoaderPublisher(Node):
    def __init__(self):
        super().__init__('map_loader_publisher')
        self.get_logger().info('MapLoaderPublisher node has been started.')

        self.publisher_ = self.create_publisher(OccupancyGrid, '/map', 1)

        # Obtener la ruta del directorio 'share' de tu paquete
        package_share_directory = get_package_share_directory('puzzlebot_sim')


        # Construir la ruta completa a los archivos .yaml y .pgm
        # Asumiendo que los has movido a la carpeta 'maps' dentro de tu paquete
        map_yaml_path = os.path.join(package_share_directory, 'maps', 'mapa_ahorasideveritas3.yaml')

        self.get_logger().info(f"Attempting to load map from: {map_yaml_path}")

        self.map_data = self._load_map(map_yaml_path)

        if self.map_data:
            # Publicar el mapa una vez al inicio
            self.publish_map()
            self.get_logger().info("Map published successfully on startup.")
            # Opcional: Si quieres que el mapa se republique continuamente, puedes añadir un timer.
            self.timer = self.create_timer(5.0, self.publish_map)        
        else:
            self.get_logger().error("Failed to load map. Exiting.")
            rclpy.shutdown()

    def _load_map(self, yaml_file_path):
        try:
            with open(yaml_file_path, 'r') as f:
                map_metadata = yaml.safe_load(f)

            image_file_name = map_metadata['image']
            # Obtener la ruta de la imagen .pgm (debe estar en el mismo directorio que el .yaml)
            map_pgm_path = os.path.join(os.path.dirname(yaml_file_path), image_file_name)

            self.get_logger().info(f"Loading PGM image from: {map_pgm_path}")
            img = Image.open(map_pgm_path).convert('L') # Convertir a escala de grises
            arr = np.array(img)

            # Convertir los valores de la imagen a un formato de OccupancyGrid
            # Valores de imagen (0-255) a valores de OccupancyGrid (0-100, -1)
            # Ocupado (negro) -> 100
            # Libre (blanco) -> 0
            # Desconocido (gris) -> -1

            # Asumiendo que:
            # 0 (negro en PGM) es ocupado
            # 255 (blanco en PGM) es libre
            # Otros valores (grises) son desconocidos

            # Puedes ajustar estos umbrales según cómo se generó tu mapa SLAM
            occupied_thresh = map_metadata.get('occupied_thresh', 0.65) * 255 # Valor de píxel para ocupado
            free_thresh = map_metadata.get('free_thresh', 0.196) * 255     # Valor de píxel para libre

            occupancy_data = []
            for row in arr[::-1]: # Las imágenes PGM suelen estar invertidas en Y, se invierte para coincidir con ROS
                for pixel in row:
                    if pixel < occupied_thresh: # Más oscuro (negro) = ocupado
                        occupancy_data.append(100)
                    elif pixel > free_thresh: # Más claro (blanco) = libre
                        occupancy_data.append(0)
                    else: # Gris = desconocido
                        occupancy_data.append(-1)

            # Crear el mensaje OccupancyGrid
            grid_msg = OccupancyGrid()
            grid_msg.header = Header()
            grid_msg.header.stamp = self.get_clock().now().to_msg()
            grid_msg.header.frame_id = map_metadata.get('frame_id', 'map') # 'map' es el default

            grid_msg.info.map_load_time = grid_msg.header.stamp
            grid_msg.info.resolution = float(map_metadata['resolution'])
            grid_msg.info.width = arr.shape[1]
            grid_msg.info.height = arr.shape[0]

            # Origen del mapa (generalmente la esquina inferior izquierda)
            grid_msg.info.origin.position.x = float(map_metadata['origin'][0])
            grid_msg.info.origin.position.y = float(map_metadata['origin'][1])
            grid_msg.info.origin.position.z = float(map_metadata['origin'][2])
            grid_msg.info.origin.orientation.x = 0.0
            grid_msg.info.origin.orientation.y = 0.0
            grid_msg.info.origin.orientation.z = 0.0
            grid_msg.info.origin.orientation.w = 1.0

            grid_msg.data = occupancy_data

            self.get_logger().info(f"Map loaded: {grid_msg.info.width}x{grid_msg.info.height} at {grid_msg.info.resolution} m/cell.")
            return grid_msg

        except FileNotFoundError:
            self.get_logger().error(f"Map file not found: {yaml_file_path}")
            return None
        except KeyError as e:
            self.get_logger().error(f"Missing key in map YAML file: {e}")
            return None
        except Exception as e:
            self.get_logger().error(f"An unexpected error occurred while loading map: {e}")
            return None

    def publish_map(self):
        if self.map_data:
            self.map_data.header.stamp = self.get_clock().now().to_msg()
            self.publisher_.publish(self.map_data)
            # self.get_logger().info("Map published.") # Descomentar para ver cada publicación
        else:
            self.get_logger().warn("No map data to publish.")

def main(args=None):
    rclpy.init(args=args)
    map_loader_publisher = MapLoaderPublisher()
    rclpy.spin(map_loader_publisher)
    map_loader_publisher.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()