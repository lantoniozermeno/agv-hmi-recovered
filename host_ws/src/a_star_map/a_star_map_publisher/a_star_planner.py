import numpy as np
import heapq
import math

class Node:
    """
    Clase para representar un nodo en el grid para el algoritmo A*.
    Cada nodo corresponde a una celda del OccupancyGrid.
    """
    def __init__(self, x, y, cost_g=float('inf'), cost_h=float('inf'), parent=None):
        self.x = x # Coordenada x de la celda (columna)
        self.y = y # Coordenada y de la celda (fila)
        self.cost_g = cost_g # Costo real desde el inicio hasta este nodo
        self.cost_h = cost_h # Costo heurístico desde este nodo hasta el objetivo
        self.cost_f = self.cost_g + self.cost_h # Costo total (f = g + h)
        self.parent = parent # Nodo padre en el camino óptimo


    def __lt__(self, other):
        """
        Necesario para comparar nodos en la cola de prioridad (heapq).
        Los nodos con menor cost_f tendrán mayor prioridad.
        """
        return self.cost_f < other.cost_f

    def __eq__(self, other):
        """
        Necesario para comparar nodos (para verificar si ya está en la lista).
        Dos nodos son iguales si tienen las mismas coordenadas.
        """
        return self.x == other.x and self.y == other.y

    def __hash__(self):
        """
        Necesario para usar nodos como claves en diccionarios o sets (lista cerrada).
        """
        return hash((self.x, self.y))

class AStarPlanner:
    """
    Implementación del algoritmo de búsqueda A*.
    """
    def __init__(self, occupancy_grid_info, logger=None): # Añadido 'logger' al constructor
        """
        Inicializa el planificador A*.
        :param occupancy_grid_info: nav_msgs/OccupancyGrid.info del mapa.
        :param logger: Opcional, un logger de rclpy para imprimir mensajes.
        """
        self.occupancy_grid_info = occupancy_grid_info # Guardar el objeto info completo
        self.width = self.occupancy_grid_info.width
        self.height = self.occupancy_grid_info.height
        self.resolution = self.occupancy_grid_info.resolution # Acceder directamente desde info

        # Origen del OccupancyGrid en el frame del mapa (inferior izquierda)
        self.origin_x = self.occupancy_grid_info.origin.position.x
        self.origin_y = self.occupancy_grid_info.origin.position.y
        self.logger = logger # Almacenar el logger

        # NOTA: self.inflated_map_data NO se inicializa aquí
        # Se pasa directamente a plan_path cuando se llama.
        self.inflated_map_data = None # Se usará temporalmente dentro de plan_path

        # Definir los movimientos posibles (8 direcciones)
        # (dx, dy, cost_multiplier)
        # El costo real se multiplica por la resolución más el factor de distancia
        # Costos normalizados a 1 para movimientos ortogonales y sqrt(2) para diagonales
        self.movements = [
            (0, 1, 1.0),     # Arriba (ROS Y+)
            (0, -1, 1.0),    # Abajo (ROS Y-)
            (1, 0, 1.0),     # Derecha (ROS X+)
            (-1, 0, 1.0),    # Izquierda (ROS X-)
            (1, 1, np.sqrt(2)),   # Diagonal arriba-derecha
            (1, -1, np.sqrt(2)),  # Diagonal abajo-derecha
            (-1, 1, np.sqrt(2)),  # Diagonal arriba-izquierda
            (-1, -1, np.sqrt(2))  # Diagonal abajo-izquierda
        ]

    def _calculate_heuristic(self, node, goal_node):
        """
        Calcula la heurística (distancia euclidiana) entre el nodo actual y el objetivo.
        Esto es en unidades de celda, luego se multiplica por la resolución.
        """
        return np.sqrt((node.x - goal_node.x)**2 + (node.y - goal_node.y)**2) * self.resolution

    def plan_path(self, inflated_map_data_from_node, start_coords_m, goal_coords_m):
        """
        Encuentra un camino desde el punto de inicio al punto objetivo usando A*.
        :param inflated_map_data_from_node: Array NumPy 2D de datos del mapa inflado (0-100).
                                            (height, width) - filas, columnas.
        :param start_coords_m: (x, y) en metros del punto de inicio.
        :param goal_coords_m: (x, y) en metros del punto objetivo.
        :return: Una lista de (x, y) en metros representando el camino, o None si no se encuentra.
        """
        self.inflated_map_data = inflated_map_data_from_node # Usar el mapa pasado por el nodo

        if self.inflated_map_data is None:
            if self.logger:
                self.logger.error("AStarPlanner: Mapa inflado no disponible para planificación.")
            return None

        # Convertir coordenadas de inicio y objetivo de metros a índices de celda
        # (col, row)
        start_col, start_row = self._coords_to_grid_idx(start_coords_m[0], start_coords_m[1])
        goal_col, goal_row = self._coords_to_grid_idx(goal_coords_m[0], goal_coords_m[1])

        # Bounds check for start and goal
        if not (0 <= start_col < self.width and 0 <= start_row < self.height):
            if self.logger:
                self.logger.error(f"AStarPlanner: Start world ({start_coords_m[0]:.2f}, {start_coords_m[1]:.2f}) -> grid ({start_col},{start_row}) is out of map bounds ({self.width}x{self.height}). Cannot plan.")
            return None
        if not (0 <= goal_col < self.width and 0 <= goal_row < self.height):
            if self.logger:
                self.logger.error(f"AStarPlanner: Goal world ({goal_coords_m[0]:.2f}, {goal_coords_m[1]:.2f}) -> grid ({goal_col},{goal_row}) is out of map bounds ({self.width}x{self.height}). Cannot plan.")
            return None

        # Create initial and goal nodes
        start_node = Node(start_col, start_row)
        goal_node = Node(goal_col, goal_row)

        # Check if start or goal are in an obstacle (using the inflated map)
        if self._is_obstacle(start_node.x, start_node.y):
            if self.logger:
                self.logger.error(f"AStarPlanner: Start point ({start_coords_m[0]:.2f}, {start_coords_m[1]:.2f}) (grid: {start_node.x},{start_node.y}) is in an inflated obstacle. Value: {self.inflated_map_data[start_node.y, start_node.x]}. Cannot plan.")
            return None
        if self._is_obstacle(goal_node.x, goal_node.y):
            if self.logger:
                self.logger.error(f"AStarPlanner: Goal point ({goal_coords_m[0]:.2f}, {goal_coords_m[1]:.2f}) (grid: {goal_node.x},{goal_node.y}) is in an inflated obstacle. Value: {self.inflated_map_data[goal_node.y, goal_node.x]}. Cannot plan.")
            return None

        open_list = [] # Priority queue for nodes to explore
        start_node.cost_g = 0 # Cost from start to start is 0
        start_node.cost_h = self._calculate_heuristic(start_node, goal_node)
        start_node.cost_f = start_node.cost_g + start_node.cost_h
        heapq.heappush(open_list, start_node)

        # Usar tuplas (x,y) para closed_list y g_score para eficiencia
        closed_list_coords = set() # Nodos ya explorados

        # Almacenar el g_score (costo desde inicio) para cada celda
        g_score = {(start_node.x, start_node.y): 0}
        # Diccionario para almacenar el padre de cada nodo en el camino óptimo (Node objects)
        came_from = {}

        while open_list:
            current_node = heapq.heappop(open_list)
            current_coords = (current_node.x, current_node.y)

            # Si este nodo ya ha sido procesado con un mejor camino, saltar
            # Esto es un poco redundante si siempre se añade al open_list con el mejor g_score
            # pero es una buena salvaguarda si un nodo se re-añade con un g_score más alto
            if current_coords in closed_list_coords:
                 continue

            if current_node == goal_node:
                # Camino encontrado, reconstruirlo
                if self.logger:
                    self.logger.info("AStarPlanner: Path found!")
                return self._reconstruct_path(came_from, current_node)

            closed_list_coords.add(current_coords) # Añadir coordenadas a la lista cerrada

            # Explorar vecinos
            for dx, dy, cost_multiplier in self.movements:
                neighbor_x, neighbor_y = current_node.x + dx, current_node.y + dy
                neighbor_coords = (neighbor_x, neighbor_y)

                # Comprobar límites de la cuadrícula y si es un obstáculo (usando el mapa inflado)
                if not (0 <= neighbor_x < self.width and 0 <= neighbor_y < self.height):
                    continue # Fuera de límites, no es un obstáculo pero no se puede mover ahí
                if self._is_obstacle(neighbor_x, neighbor_y):
                    continue

                # Si el vecino ya está en la lista cerrada, saltar
                if neighbor_coords in closed_list_coords:
                    continue

                # Calcular el g_score para el vecino a través del nodo actual
                # Multiplicar por resolution para tener el costo en metros
                tentative_g_score = g_score.get(current_coords, float('inf')) + (cost_multiplier * self.resolution)

                # Si este camino hacia el vecino es mejor que cualquier camino encontrado previamente
                if tentative_g_score < g_score.get(neighbor_coords, float('inf')):
                    neighbor_node = Node(neighbor_x, neighbor_y) # Crear nodo del vecino para almacenar parent
                    came_from[neighbor_node] = current_node # Almacenar padre
                    g_score[neighbor_coords] = tentative_g_score # Almacenar g_score usando coordenadas

                    # Actualizar costos del nodo vecino y añadir a la lista abierta
                    neighbor_node.cost_g = tentative_g_score
                    neighbor_node.cost_h = self._calculate_heuristic(neighbor_node, goal_node)
                    neighbor_node.cost_f = neighbor_node.cost_g + neighbor_node.cost_h

                    heapq.heappush(open_list, neighbor_node)

        if self.logger:
            self.logger.warn("AStarPlanner: No path found.")
        return None # No path found

    def _reconstruct_path(self, came_from, current_node):
        """
        Reconstruye el camino desde el nodo objetivo hasta el nodo de inicio.
        """
        path = []
        # La reconstrucción del camino debe comenzar desde el nodo objetivo e ir hacia el inicio
        while current_node in came_from:
            path.append((current_node.x, current_node.y)) # Coordenadas de la celda
            current_node = came_from[current_node]
        path.append((current_node.x, current_node.y)) # Añadir el nodo de inicio (último en la reconstrucción)

        # Convertir índices de celda a coordenadas de mundo (metros)
        world_path = []
        for col, row in reversed(path): # Invertir para ir del inicio al objetivo
            x_world, y_world = self._grid_idx_to_coords(col, row)
            world_path.append((x_world, y_world))
        return world_path

    def _is_obstacle(self, col, row):
        """
        Comprueba si una celda es un obstáculo utilizando los datos del mapa inflado.
        """
        # Ya hay un check de límites en plan_path. Este solo verifica el valor de la celda.
        # Si (col, row) no están en los límites, el caller _plan_path() ya lo maneja.
        # Si se llama directamente, la excepción de índice fuera de rango sería un problema.
        # Por seguridad, puedes añadir un chequeo aquí también, pero asumiendo que es llamado
        # solo después de verificar límites:

        # Acceder al array NumPy 2D (fila, columna)
        # Los valores de OccupancyGrid son 0 (libre), 100 (ocupado).
        # En a_star_node.py, -1 se convierte a 100 para la inflación.
        # Aquí solo nos interesa si es 100.
        return self.inflated_map_data[row, col] == 100

    def _coords_to_grid_idx(self, x_world, y_world):
        """
        Convierte coordenadas de mundo (metros) a índices de celda (col, row).
        Asume que x_world, y_world están en el frame del mapa de ROS (X+ derecha, Y+ arriba, origen en map_origin_x, map_origin_y).
        Usa floor para manejar coordenadas negativas consistentemente.
        """
        # >>>>>>>>> POSIBLE AJUSTE AQUÍ: math.floor es correcto, pero se puede clarificar <<<<<<<<<
        # También el origen del mapa es el centro del pixel (0,0) según algunas convenciones,
        # o la esquina inferior izquierda. Si es la esquina inferior izquierda, floor es correcto.
        col = int((x_world - self.origin_x) / self.resolution)
        row = int((y_world - self.origin_y) / self.resolution)
        return col, row

    def _grid_idx_to_coords(self, col, row):
        """
        Convierte índices de celda (col, row) a coordenadas de mundo (metros).
        Devuelve la coordenada central de la celda.
        """
        x_world = self.origin_x + (col + 0.5) * self.resolution
        y_world = self.origin_y + (row + 0.5) * self.resolution
        return x_world, y_world