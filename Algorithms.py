from collections import deque
import heapq
import math
from typing import List, Tuple, Dict, Any, Optional

from DataClasses import Graph, Grid

class PathfindingAlgorithms:
    @staticmethod
    def reconstruct_path(came_from: Dict[Any, Any], current: Any) -> List[Any]:
        path = [current]
        while current in came_from:
            current = came_from[current]
            path.append(current)
        path.reverse()
        return path

    # BFS
    @staticmethod
    def bfs_graph(graph: Graph, start: int, goal: int) -> Optional[List[int]]:
        queue = deque([start])
        came_from = {}
        visited = {start}
        
        while queue:
            current = queue.popleft()
            if current == goal:
                return PathfindingAlgorithms.reconstruct_path(came_from, current)
                
            for edge in graph.get_neighbors(current):
                if edge.to_node not in visited:
                    visited.add(edge.to_node)
                    came_from[edge.to_node] = current
                    queue.append(edge.to_node)
        return None

    @staticmethod
    def bfs_grid(grid: Grid, start: Tuple[int, int], goal: Tuple[int, int], allow_diagonal: bool = False) -> Optional[List[Tuple[int, int]]]:
        queue = deque([start])
        came_from = {}
        visited = {start}
        
        while queue:
            current = queue.popleft()
            if current == goal:
                return PathfindingAlgorithms.reconstruct_path(came_from, current)
                
            for nx, ny, _ in grid.get_neighbors(current[0], current[1], allow_diagonal):
                neighbor = (nx, ny)
                if neighbor not in visited:
                    visited.add(neighbor)
                    came_from[neighbor] = current
                    queue.append(neighbor)
        return None

    # DFS
    @staticmethod
    def dfs_graph(graph: Graph, start: int, goal: int) -> Optional[List[int]]:
        stack = [start]
        came_from = {}
        visited = {start}
        
        while stack:
            # Pop from end for DFS
            current = stack.pop()
            if current == goal:
                return PathfindingAlgorithms.reconstruct_path(came_from, current)
                
            for edge in graph.get_neighbors(current):
                if edge.to_node not in visited:
                    visited.add(edge.to_node)
                    came_from[edge.to_node] = current
                    stack.append(edge.to_node)
        return None

    @staticmethod
    def dfs_grid(grid: Grid, start: Tuple[int, int], goal: Tuple[int, int], allow_diagonal: bool = False) -> Optional[List[Tuple[int, int]]]:
        stack = [start]
        came_from = {}
        visited = {start}
        
        while stack:
            current = stack.pop()
            if current == goal:
                return PathfindingAlgorithms.reconstruct_path(came_from, current)
                
            for nx, ny, _ in grid.get_neighbors(current[0], current[1], allow_diagonal):
                neighbor = (nx, ny)
                if neighbor not in visited:
                    visited.add(neighbor)
                    came_from[neighbor] = current
                    stack.append(neighbor)
        return None

    # Dijkstra
    @staticmethod
    def dijkstra_graph(graph: Graph, start: int, goal: int) -> Optional[Tuple[List[int], float]]:
        open_list = [(0.0, start)]
        came_from = {}
        cost_so_far = {start: 0.0}
        
        while open_list:
            current_cost, current = heapq.heappop(open_list)
            
            if current == goal:
                return PathfindingAlgorithms.reconstruct_path(came_from, current), current_cost
                
            if current_cost > cost_so_far.get(current, math.inf):
                continue
                
            for edge in graph.get_neighbors(current):
                new_cost = current_cost + edge.weight
                if new_cost < cost_so_far.get(edge.to_node, math.inf):
                    cost_so_far[edge.to_node] = new_cost
                    came_from[edge.to_node] = current
                    heapq.heappush(open_list, (new_cost, edge.to_node))
        return None

    @staticmethod
    def dijkstra_grid(grid: Grid, start: Tuple[int, int], goal: Tuple[int, int], allow_diagonal: bool = False) -> Optional[Tuple[List[Tuple[int, int]], float]]:
        open_list = [(0.0, start)]
        came_from = {}
        cost_so_far = {start: 0.0}
        
        while open_list:
            current_cost, current = heapq.heappop(open_list)
            
            if current == goal:
                return PathfindingAlgorithms.reconstruct_path(came_from, current), current_cost
                
            if current_cost > cost_so_far.get(current, math.inf):
                continue
                
            for nx, ny, step_cost in grid.get_neighbors(current[0], current[1], allow_diagonal):
                neighbor = (nx, ny)
                new_cost = current_cost + step_cost
                
                if new_cost < cost_so_far.get(neighbor, math.inf):
                    cost_so_far[neighbor] = new_cost
                    came_from[neighbor] = current
                    heapq.heappush(open_list, (new_cost, neighbor))
        return None

    # A*
    @staticmethod
    def heuristic_grid(a: Tuple[int, int], b: Tuple[int, int], allow_diagonal: bool = False) -> float:
        dx = abs(a[0] - b[0])
        dy = abs(a[1] - b[1])
        if allow_diagonal:
            # Octile distance
            return max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy)
        else:
            return dx + dy

    @staticmethod
    def a_star_grid(grid: Grid, start: Tuple[int, int], goal: Tuple[int, int], allow_diagonal: bool = False) -> Optional[Tuple[List[Tuple[int, int]], float]]:
        open_list = [(0.0, start)]
        came_from = {}
        
        g_score = {start: 0.0}
        
        while open_list:
            _, current = heapq.heappop(open_list)
            
            if current == goal:
                return PathfindingAlgorithms.reconstruct_path(came_from, current), g_score[current]
                
            for nx, ny, step_cost in grid.get_neighbors(current[0], current[1], allow_diagonal):
                neighbor = (nx, ny)
                tentative_g_score = g_score[current] + step_cost
                
                if tentative_g_score < g_score.get(neighbor, math.inf):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g_score
                    f_score = tentative_g_score + PathfindingAlgorithms.heuristic_grid(neighbor, goal, allow_diagonal)
                    # Heapq implicitly handles duplicates via early exit on higher g_score evaluation.
                    heapq.heappush(open_list, (f_score, neighbor))
                    
        return None

    # Greedy Best-First Search (GBFS)
    @staticmethod
    def gbfs_grid(grid: Grid, start: Tuple[int, int], goal: Tuple[int, int], allow_diagonal: bool = False) -> Optional[List[Tuple[int, int]]]:
        """Greedy Best-First Search evaluated purely on heuristic."""
        open_list = [(0.0, start)]
        came_from = {}
        visited = {start}
        
        while open_list:
            _, current = heapq.heappop(open_list)
            
            if current == goal:
                return PathfindingAlgorithms.reconstruct_path(came_from, current)
                
            for nx, ny, _ in grid.get_neighbors(current[0], current[1], allow_diagonal):
                neighbor = (nx, ny)
                if neighbor not in visited:
                    visited.add(neighbor)
                    came_from[neighbor] = current
                    h_score = PathfindingAlgorithms.heuristic_grid(neighbor, goal, allow_diagonal)
                    heapq.heappush(open_list, (h_score, neighbor))
        return None

    # Bidirectional BFS
    @staticmethod
    def bibfs_grid(grid: Grid, start: Tuple[int, int], goal: Tuple[int, int], allow_diagonal: bool = False) -> Optional[List[Tuple[int, int]]]:
        """Bidirectional Breadth-First Search."""
        if start == goal: return [start]

        qf = deque([start])
        qb = deque([goal])
        
        came_from_f = {start: None}
        came_from_b = {goal: None}
        
        while qf and qb:
            # Expand forward
            curr_f = qf.popleft()
            for nx, ny, _ in grid.get_neighbors(curr_f[0], curr_f[1], allow_diagonal):
                neighbor = (nx, ny)
                if neighbor not in came_from_f:
                    came_from_f[neighbor] = curr_f
                    qf.append(neighbor)
                    if neighbor in came_from_b:
                        return PathfindingAlgorithms._construct_bidirectional_path(came_from_f, came_from_b, neighbor)

            # Expand backward
            curr_b = qb.popleft()
            for nx, ny, _ in grid.get_neighbors(curr_b[0], curr_b[1], allow_diagonal):
                neighbor = (nx, ny)
                if neighbor not in came_from_b:
                    came_from_b[neighbor] = curr_b
                    qb.append(neighbor)
                    if neighbor in came_from_f:
                        return PathfindingAlgorithms._construct_bidirectional_path(came_from_f, came_from_b, neighbor)
        return None

    # Bidirectional A*
    @staticmethod
    def bia_star_grid(grid: Grid, start: Tuple[int, int], goal: Tuple[int, int], allow_diagonal: bool = False) -> Optional[Tuple[List[Tuple[int, int]], float]]:
        """Bidirectional A* Search."""
        if start == goal: return [start], 0.0

        open_f = [(0.0, start)]
        open_b = [(0.0, goal)]
        
        g_f = {start: 0.0}
        g_b = {goal: 0.0}
        
        came_from_f = {start: None}
        came_from_b = {goal: None}
        
        best_cost = math.inf
        meet_node = None
        
        while open_f and open_b:
            _, curr_f = heapq.heappop(open_f)
            _, curr_b = heapq.heappop(open_b)

            # If the current best combined g in either frontier is worse than the found path, we can stop
            if g_f[curr_f] + g_b[curr_b] >= best_cost:
                break

            # Expand forward
            for nx, ny, cost in grid.get_neighbors(curr_f[0], curr_f[1], allow_diagonal):
                neighbor = (nx, ny)
                tentative_g_f = g_f[curr_f] + cost
                if tentative_g_f < g_f.get(neighbor, math.inf):
                    g_f[neighbor] = tentative_g_f
                    came_from_f[neighbor] = curr_f
                    f_score = tentative_g_f + PathfindingAlgorithms.heuristic_grid(neighbor, goal, allow_diagonal)
                    heapq.heappush(open_f, (f_score, neighbor))
                    
                    if neighbor in g_b:
                        if tentative_g_f + g_b[neighbor] < best_cost:
                            best_cost = tentative_g_f + g_b[neighbor]
                            meet_node = neighbor

            # Expand backward
            for nx, ny, cost in grid.get_neighbors(curr_b[0], curr_b[1], allow_diagonal):
                neighbor = (nx, ny)
                tentative_g_b = g_b[curr_b] + cost
                if tentative_g_b < g_b.get(neighbor, math.inf):
                    g_b[neighbor] = tentative_g_b
                    came_from_b[neighbor] = curr_b
                    f_score = tentative_g_b + PathfindingAlgorithms.heuristic_grid(neighbor, start, allow_diagonal)
                    heapq.heappush(open_b, (f_score, neighbor))
                    
                    if neighbor in g_f:
                        if tentative_g_b + g_f[neighbor] < best_cost:
                            best_cost = tentative_g_b + g_f[neighbor]
                            meet_node = neighbor

        if meet_node is not None:
            return PathfindingAlgorithms._construct_bidirectional_path(came_from_f, came_from_b, meet_node), best_cost
        return None

    @staticmethod
    def _construct_bidirectional_path(came_from_f: Dict, came_from_b: Dict, meet_node: Any) -> List[Any]:
        # Trailing path from start to meet_node
        path_f = []
        curr = meet_node
        while curr is not None:
            path_f.append(curr)
            curr = came_from_f.get(curr)
        path_f.reverse()

        # Leading path from meet_node to goal
        path_b = []
        curr = came_from_b.get(meet_node)
        while curr is not None:
            path_b.append(curr)
            curr = came_from_b.get(curr)
            
        return path_f + path_b
