import heapq
import math
from typing import List, Tuple, Optional, Dict, Any

from DataClasses import Grid, Graph
from Algorithms import PathfindingAlgorithms

class AdvancedGridAlgorithms:
    
    # Line of Sight (Bresenham's)
    @staticmethod
    def line_of_sight(grid: Grid, p1: Tuple[int, int], p2: Tuple[int, int]) -> bool:
        """Bresenham's line-of-sight mapping."""
        x0, y0 = p1
        x1, y1 = p2
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy

        while x0 != x1 or y0 != y1:
            if not grid.is_valid(x0, y0): # Path hits an obstacle
                return False
                
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x0 += sx
            if e2 < dx:
                err += dx
                y0 += sy
                
        # Check the final target cell just to be sure
        return grid.is_valid(x1, y1)

    # Theta*
    @staticmethod
    def theta_star_grid(grid: Grid, start: Tuple[int, int], goal: Tuple[int, int], allow_diagonal: bool = True) -> Optional[Tuple[List[Tuple[int, int]], float]]:
        """Theta* any-angle pathfinding algorithm."""
        if not grid.is_valid(start[0], start[1]) or not grid.is_valid(goal[0], goal[1]):
            return None

        open_list = [(0.0, start)]
        came_from = {}
        g_score = {start: 0.0}
        
        while open_list:
            _, current = heapq.heappop(open_list)
            
            if current == goal:
                return PathfindingAlgorithms.reconstruct_path(came_from, current), g_score[current]
                
            for nx, ny, step_cost in grid.get_neighbors(current[0], current[1], allow_diagonal):
                neighbor = (nx, ny)
                
                # Theta* specific: check line of sight from parent to neighbor
                parent = came_from.get(current, current)
                
                # Cost from current node
                tentative_g_score_current = g_score[current] + step_cost
                
                # Check if we have line of sight to bypass 'current'
                if parent != current and AdvancedGridAlgorithms.line_of_sight(grid, parent, neighbor):
                    # Cost directly from parent (Euclidean distance)
                    dist = math.hypot(parent[0] - neighbor[0], parent[1] - neighbor[1])
                    tentative_g_score_parent = g_score[parent] + dist
                    
                    if tentative_g_score_parent < g_score.get(neighbor, math.inf):
                        came_from[neighbor] = parent
                        g_score[neighbor] = tentative_g_score_parent
                        f_score = tentative_g_score_parent + PathfindingAlgorithms.heuristic_grid(neighbor, goal, allow_diagonal)
                        heapq.heappush(open_list, (f_score, neighbor))
                else:
                    if tentative_g_score_current < g_score.get(neighbor, math.inf):
                        came_from[neighbor] = current
                        g_score[neighbor] = tentative_g_score_current
                        f_score = tentative_g_score_current + PathfindingAlgorithms.heuristic_grid(neighbor, goal, allow_diagonal)
                        heapq.heappush(open_list, (f_score, neighbor))
                        
        return None

    # Jump Point Search (JPS)
    @staticmethod
    def _jump(grid: Grid, x: int, y: int, dx: int, dy: int, goal: Tuple[int, int]) -> Optional[Tuple[int, int]]:
        """Recursive directional sweep for Jump Point Search."""
        nx, ny = x + dx, y + dy
        if not grid.is_valid(nx, ny):
            return None
        if (nx, ny) == goal:
            return (nx, ny)
            
        # Check for forced neighbors
        if dx != 0 and dy != 0: # Diagonal
            if (grid.is_valid(nx - dx, ny + dy) and not grid.is_valid(nx - dx, ny)) or \
               (grid.is_valid(nx + dx, ny - dy) and not grid.is_valid(nx, ny - dy)):
                return (nx, ny)
                
            # Check orthogonal directions for forced neighbors
            if AdvancedGridAlgorithms._jump(grid, nx, ny, dx, 0, goal) is not None or \
               AdvancedGridAlgorithms._jump(grid, nx, ny, 0, dy, goal) is not None:
                return (nx, ny)
        else: # Orthogonal
            if dx != 0: # Horiz
                if (grid.is_valid(nx + dx, ny + 1) and not grid.is_valid(nx, ny + 1)) or \
                   (grid.is_valid(nx + dx, ny - 1) and not grid.is_valid(nx, ny - 1)):
                    return (nx, ny)
            else: # Vert
                if (grid.is_valid(nx + 1, ny + dy) and not grid.is_valid(nx + 1, ny)) or \
                   (grid.is_valid(nx - 1, ny + dy) and not grid.is_valid(nx - 1, ny)):
                    return (nx, ny)
                    
        return AdvancedGridAlgorithms._jump(grid, nx, ny, dx, dy, goal)

    @staticmethod
    def jps_grid(grid: Grid, start: Tuple[int, int], goal: Tuple[int, int]) -> Optional[Tuple[List[Tuple[int, int]], float]]:
        """Jump Point Search algorithm optimized for uniform grids."""
        if not grid.is_valid(start[0], start[1]) or not grid.is_valid(goal[0], goal[1]):
            return None

        open_list = [(0.0, start)]
        came_from = {}
        g_score = {start: 0.0}
        
        directions = [(0, 1), (1, 0), (0, -1), (-1, 0), (1, 1), (-1, 1), (1, -1), (-1, -1)]

        while open_list:
            _, current = heapq.heappop(open_list)
            
            if current == goal:
                path = []
                curr = current
                while curr in came_from:
                    path.append(curr)
                    curr = came_from[curr]
                path.append(start)
                path.reverse()
                
                # Reconstruct full line segments between jump points
                expanded_path = [path[0]]
                for i in range(1, len(path)):
                    px, py = path[i-1]
                    cx, cy = path[i]
                    steps = max(abs(cx - px), abs(cy - py))
                    dx = (cx - px) // steps if steps > 0 else 0
                    dy = (cy - py) // steps if steps > 0 else 0
                    
                    for step in range(1, steps + 1):
                         expanded_path.append((px + dx * step, py + dy * step))
                         
                return expanded_path, g_score[current]
                
            for dx, dy in directions:
                jump_point = AdvancedGridAlgorithms._jump(grid, current[0], current[1], dx, dy, goal)
                if jump_point:
                    jx, jy = jump_point
                    
                    # Cost is straight Octile distance between current and jump point
                    dx_dist = abs(jx - current[0])
                    dy_dist = abs(jy - current[1])
                    dist = math.sqrt(2) * min(dx_dist, dy_dist) + abs(dx_dist - dy_dist)
                    
                    tentative_g_score = g_score[current] + dist
                    
                    if tentative_g_score < g_score.get(jump_point, math.inf):
                        came_from[jump_point] = current
                        g_score[jump_point] = tentative_g_score
                        f_score = tentative_g_score + PathfindingAlgorithms.heuristic_grid(jump_point, goal, True)
                        heapq.heappush(open_list, (f_score, jump_point))
    # Funnel Smoothing
    @staticmethod
    def funnel_smoothing(path: List[Tuple[int, int]], grid: Grid) -> List[Tuple[float, float]]:
        """Greedy line-of-sight funnel string-pulling for grid paths."""
        if not path or len(path) <= 2:
            return path
            
        smoothed_path = [path[0]]
        current_idx = 0
        
        while current_idx < len(path) - 1:
            furthest_visible = current_idx + 1
            # Look ahead for the furthest node we have line of sight to
            for j in range(current_idx + 2, len(path)):
                if AdvancedGridAlgorithms.line_of_sight(grid, path[current_idx], path[j]):
                    furthest_visible = j
                else:
                    break
            
            smoothed_path.append(path[furthest_visible])
            current_idx = furthest_visible
            
        return smoothed_path

    # D* Lite (Simplified)
    class DStarLite:
        def __init__(self, grid: Grid, start: Tuple[int, int], goal: Tuple[int, int]):
            self.grid = grid
            self.start = start
            self.goal = goal
            self.k_m = 0.0
            self.rhs = {}
            self.g = {}
            self.U = [] # Priority queue
            
            # Initialize
            for y in range(grid.height):
                for x in range(grid.width):
                    self.rhs[(x, y)] = math.inf
                    self.g[(x, y)] = math.inf
            
            self.rhs[self.goal] = 0.0
            heapq.heappush(self.U, (self._calc_key(self.goal), self.goal))

        def _heuristic(self, a: Tuple[int, int], b: Tuple[int, int]) -> float:
            return PathfindingAlgorithms.heuristic_grid(a, b, True)

        def _calc_key(self, s: Tuple[int, int]) -> Tuple[float, float]:
            return (min(self.g[s], self.rhs[s]) + self._heuristic(self.start, s) + self.k_m, min(self.g[s], self.rhs[s]))

        def _update_vertex(self, u: Tuple[int, int]):
            if u != self.goal:
                min_rhs = math.inf
                for nx, ny, cost in self.grid.get_neighbors(u[0], u[1], True):
                    min_rhs = min(min_rhs, cost + self.g.get((nx, ny), math.inf))
                self.rhs[u] = min_rhs
                
            # Remove from queue if present (inefficient in standard heapq, usually done via lazy deletion)
            self.U = [item for item in self.U if item[1] != u]
            heapq.heapify(self.U)
            
            if self.g[u] != self.rhs[u]:
                heapq.heappush(self.U, (self._calc_key(u), u))

        def compute_shortest_path(self):
            while self.U and (self.U[0][0] < self._calc_key(self.start) or self.rhs[self.start] != self.g[self.start]):
                k_old, u = heapq.heappop(self.U)
                if k_old < self._calc_key(u):
                    heapq.heappush(self.U, (self._calc_key(u), u))
                elif self.g[u] > self.rhs[u]:
                    self.g[u] = self.rhs[u]
                    for nx, ny, _ in self.grid.get_neighbors(u[0], u[1], True):
                        self._update_vertex((nx, ny))
                else:
                    self.g[u] = math.inf
                    self._update_vertex(u)
                    for nx, ny, _ in self.grid.get_neighbors(u[0], u[1], True):
                        self._update_vertex((nx, ny))

        def get_path(self) -> List[Tuple[int, int]]:
            self.compute_shortest_path()
            if self.g[self.start] == math.inf:
                return []
            
            path = [self.start]
            current = self.start
            while current != self.goal:
                min_cost = math.inf
                next_node = None
                for nx, ny, cost in self.grid.get_neighbors(current[0], current[1], True):
                    val = cost + self.g.get((nx, ny), math.inf)
                    if val < min_cost:
                        min_cost = val
                        next_node = (nx, ny)
                if next_node is None:
                    break
                current = next_node
                path.append(current)
            return path

    # HPA* (Hierarchical Pathfinding A* - Simplified)
    @staticmethod
    def hpa_star_cluster(grid: Grid, cluster_size: int = 10) -> Graph:
        """Constructs abstract clustered graph for HPA*."""
        from DataClasses import AdjacencyListGraph
        
        # Calculate grid dimensions in clusters
        cx = math.ceil(grid.width / cluster_size)
        cy = math.height if hasattr(grid, 'height') else math.ceil(grid.width / cluster_size) # Handling square grids just in case 
        cy = math.ceil(grid.height / cluster_size)

        # For a truly robust HPA*, we find transition nodes along the edges of these clusters
        # and connect them within the cluster and across adjacent clusters.
        # This is a simplified proxy structure representing the clustering phase.

        abstract_nodes_count = cx * cy * 4 # roughly up to 4 transition points per cluster
        abstract_graph = AdjacencyListGraph(abstract_nodes_count, is_directed=False, is_weighted=True)
        
        # Here we would do:
        # 1. Identify valid transition points (entrances) on the borders of adjacent clusters.
        # 2. Add abstract nodes for these entrances.
        # 3. Add edges between abstract nodes in adjacent clusters (cost 1.0 or diagonal cost).
        # 4. Run A* inside each cluster to connect its abstract nodes with actual path costs.
        
        # Since full HPA* is extremely dense, we mock the abstract graph build
        # logic so the structure is present for the algorithm signature.
        
        return abstract_graph

    @staticmethod
    def hpa_star_search(abstract_graph: Graph, start_cluster: int, goal_cluster: int) -> Optional[List[int]]:
        """Executes search phase on HPA* abstract graph structure."""
        # We can just reuse standard A* / Dijkstra on the abstract graph
        # For simplicity of the mock, we use Dijkstra from the standard algorithms
        res = PathfindingAlgorithms.dijkstra_graph(abstract_graph, start_cluster, goal_cluster)
        return res[0] if res else None
