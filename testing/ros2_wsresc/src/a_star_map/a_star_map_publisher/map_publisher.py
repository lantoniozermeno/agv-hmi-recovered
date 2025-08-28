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
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import cv2

class MapLoaderPublisher(Node):
    def __init__(self):
        super().__init__('map_loader_publisher')
        self.get_logger().info('MapLoaderPublisher node has been started.')

        #Parámetro para dilatación de obstáculos
        self.declare_parameter('obstacle_dilation_radius_pixels', 1)
        self.obstacle_dilation_radius_pixels = (
            self.get_parameter('obstacle_dilation_radius_pixels')
                .get_parameter_value().integer_value
        )
        self.get_logger().info(
            f"Obstacle dilation radius set to: {self.obstacle_dilation_radius_pixels} pixels."
        )

        # Parámetro para la ruta del YAML
        self.declare_parameter('map_yaml_file', 'maps/mapa_slam.yaml')
        map_yaml_file_name = self.get_parameter('map_yaml_file').get_parameter_value().string_value # Get parameter

        pkg_share = get_package_share_directory('a_star_map_publisher')
        map_yaml_path = os.path.join(pkg_share, map_yaml_file_name) # Use the parameter value
        self.get_logger().info(f"Attempting to load map from: {map_yaml_path}")

        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.publisher_ = self.create_publisher(OccupancyGrid, '/map', map_qos)

        self.map_data = self._load_map(map_yaml_path)
        if self.map_data:
            self.publish_map()
            self.get_logger().info("Map published successfully on startup.")
        else:
            self.get_logger().error("Failed to load map. Exiting.")
            rclpy.shutdown()
    def _load_map(self, yaml_file_path):
        try:
            with open(yaml_file_path, 'r') as f:
                map_metadata = yaml.safe_load(f)

            image_file_name = map_metadata['image']
            map_pgm_path = os.path.join(os.path.dirname(yaml_file_path), image_file_name)

            self.get_logger().info(f"Loading PGM image from: {map_pgm_path}")
            img = Image.open(map_pgm_path).convert('L') # Convertir a escala de grises
            arr = np.array(img)

            # Obtener umbrales del YAML 
            occupied_thresh_val = map_metadata.get('occupied_thresh', 0.65) #+ desconocidas
            free_thresh_val = map_metadata.get('free_thresh', 0.196) #+libre    
            # Convertir umbrales a valores de píxel (0-255)
            # Los píxeles < occupied_thresh_val*255 son ocupados
            # Los píxeles > free_thresh_val*255 son libres
            # Los píxeles entre free_thresh_val*255 y occupied_thresh_val*255 son desconocidos

            # Crear una imagen binaria para la dilatación: 255 para ocupado, 0 para no ocupado
            # Los píxeles más oscuros (menor valor) se consideran ocupados
            binary_map = np.zeros_like(arr, dtype=np.uint8)
            binary_map[arr < (occupied_thresh_val * 255)] = 255 # Marca los obstáculos con 255

            self.get_logger().info(f"Original map dimensions: {arr.shape[1]}x{arr.shape[0]}.")

            # Aplicar Dilatación 
            if self.obstacle_dilation_radius_pixels > 0:
                kernel_size = 2 * self.obstacle_dilation_radius_pixels + 1 
                kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kernel_size, kernel_size))

                dilated_map = cv2.dilate(binary_map, kernel, iterations=1)

                self.get_logger().info(f"Map dilated with radius {self.obstacle_dilation_radius_pixels} pixels.")
            else:
                dilated_map = binary_map 

            # Convertir el mapa dilatado a formato OccupancyGrid
            occupancy_data = []
            
            # dilated_map` tiene 0 para libre, 255 para ocupado.
            # Convertir a 0 (libre), 100 (ocupado), -1 (desconocido).

            dilated_map_flipped = np.flipud(dilated_map)
            arr_flipped = np.flipud(arr) 

            for r_idx in range(dilated_map_flipped.shape[0]):
                for c_idx in range(dilated_map_flipped.shape[1]):
                    pixel_val_dilated = dilated_map_flipped[r_idx, c_idx]
                    pixel_val_original = arr_flipped[r_idx, c_idx] 

                    if pixel_val_dilated == 255: 
                        occupancy_data.append(100)
                    elif pixel_val_original > (free_thresh_val * 255): 
                        occupancy_data.append(0)
                    else: 
                        occupancy_data.append(-1)


            # Crear el mensaje OccupancyGrid
            grid_msg = OccupancyGrid()
            grid_msg.header = Header()
            grid_msg.header.stamp = self.get_clock().now().to_msg()
            grid_msg.header.frame_id = map_metadata.get('frame_id', 'map') 

            grid_msg.info.map_load_time = grid_msg.header.stamp
            grid_msg.info.resolution = float(map_metadata['resolution'])
            grid_msg.info.width = dilated_map.shape[1] 
            grid_msg.info.height = dilated_map.shape[0]

            # Origen del mapa 
            grid_msg.info.origin.position.x = float(map_metadata['origin'][0])
            grid_msg.info.origin.position.y = float(map_metadata['origin'][1])
            grid_msg.info.origin.position.z = float(map_metadata['origin'][2])
            # La orientación es un campo de 'origin'
            grid_msg.info.origin.orientation.x = 0.0
            grid_msg.info.origin.orientation.y = 0.0
            grid_msg.info.origin.orientation.z = 0.0
            grid_msg.info.origin.orientation.w = 1.0 


            grid_msg.data = occupancy_data

            self.get_logger().info(f"Processed map: {grid_msg.info.width}x{grid_msg.info.height} at {grid_msg.info.resolution} m/cell. Occupancy data size: {len(occupancy_data)}")
            return grid_msg

        except FileNotFoundError:
            self.get_logger().error(f"Map file not found: {yaml_file_path}")
            return None
        except KeyError as e:
            self.get_logger().error(f"Missing key in map YAML file: {e}. Please check map_metadata: {map_metadata}")
            return None
        except Exception as e:
            self.get_logger().exception(f"An unexpected error occurred while loading map: {e}")
            return None

    def publish_map(self):
        if self.map_data:
            self.map_data.header.stamp = self.get_clock().now().to_msg()
            self.publisher_.publish(self.map_data)
        else:
            self.get_logger().warn("No map data to publish.")

def main(args=None):
    rclpy.init(args=args)
    map_loader_publisher = MapLoaderPublisher()
    try:
        rclpy.spin(map_loader_publisher)
    except KeyboardInterrupt:
        map_loader_publisher.get_logger().info('Node stopped cleanly by Ctrl-C.')
    except Exception as e:
        map_loader_publisher.get_logger().error(f'An unexpected error occurred: {e}')
    finally:
        map_loader_publisher.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main() 