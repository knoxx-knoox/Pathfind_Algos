import math
import random
from typing import List, Tuple, Dict

from DataClasses import AdjacencyListGraph, Edge
from Algorithms import PathfindingAlgorithms

class ContinuousSpace:
    """2D continuous space environment with circular obstacles."""
    def __init__(self, width: float, height: float):

        self.width = width
        self.height = height
        self.obstacles: List[Tuple[float, float, float]] = [] # (x, y, radius)

    def add_obstacle(self, x: float, y: float, radius: float):
        self.obstacles.append((x, y, radius))

    def is_free(self, x: float, y: float) -> bool:
        if not (0 <= x <= self.width and 0 <= y <= self.height):
            return False
        for ox, oy, rad in self.obstacles:
            if math.hypot(x - ox, y - oy) <= rad:
                return False
        return True

    def line_of_sight(self, p1: Tuple[float, float], p2: Tuple[float, float], steps: int = 20) -> bool:
        """Point-sampling continuous line-of-sight verification."""
        dx = p2[0] - p1[0]
        dy = p2[1] - p1[1]
        for i in range(steps + 1):
            t = i / steps
            x = p1[0] + dx * t
            y = p1[1] + dy * t
            if not self.is_free(x, y):
                return False
        return True

class PRM_RRT_Algorithms:
    # PRM (Probabilistic Roadmap)
    @staticmethod
    def prm(space: ContinuousSpace, start: Tuple[float, float], goal: Tuple[float, float], 
            num_samples: int = 100, connection_radius: float = 20.0) -> Tuple[List[Tuple[float, float]], AdjacencyListGraph]:
        """Constructs probabilistic roadmap and evaluates abstract graph path."""
        samples = [start, goal]
        # 1. Sampling phase
        for _ in range(num_samples):
            x = random.uniform(0, space.width)
            y = random.uniform(0, space.height)
            if space.is_free(x, y):
                samples.append((x, y))
                
        # 2. Connection phase
        graph = AdjacencyListGraph(len(samples), is_directed=False, is_weighted=True)
        for i in range(len(samples)):
            for j in range(i + 1, len(samples)):
                p1 = samples[i]
                p2 = samples[j]
                dist = math.hypot(p1[0] - p2[0], p1[1] - p2[1])
                if dist <= connection_radius and space.line_of_sight(p1, p2):
                    graph.add_edge(i, j, dist)
                    
        # 3. Query phase (using Dijkstra/A*)
        res = PathfindingAlgorithms.dijkstra_graph(graph, 0, 1) # start is 0, goal is 1
        if not res:
            return [], graph
            
        path_indices = res[0]
        path_coords = [samples[idx] for idx in path_indices]
        return path_coords, graph

    # RRT (Rapidly-exploring Random Tree)
    @staticmethod
    def rrt(space: ContinuousSpace, start: Tuple[float, float], goal: Tuple[float, float],
            step_size: float = 5.0, max_iter: int = 1000) -> List[Tuple[float, float]]:
        """Rapidly-Exploring Random Tree continuous pathfinding."""
        tree = [start]
        came_from = {start: None}
        
        for _ in range(max_iter):
            # Biased sampling towards the goal
            if random.random() < 0.1:
                rand_p = goal
            else:
                rand_p = (random.uniform(0, space.width), random.uniform(0, space.height))
                
            # Find nearest node in tree
            nearest = min(tree, key=lambda p: math.hypot(p[0] - rand_p[0], p[1] - rand_p[1]))
            
            # Step towards rand_p
            theta = math.atan2(rand_p[1] - nearest[1], rand_p[0] - nearest[0])
            new_p = (nearest[0] + step_size * math.cos(theta), nearest[1] + step_size * math.sin(theta))
            
            if space.is_free(new_p[0], new_p[1]) and space.line_of_sight(nearest, new_p, steps=5):
                tree.append(new_p)
                came_from[new_p] = nearest
                
                # Check if reached goal
                if math.hypot(new_p[0] - goal[0], new_p[1] - goal[1]) <= step_size:
                    if space.line_of_sight(new_p, goal, steps=5):
                        came_from[goal] = new_p
                        
                        # Reconstruct path
                        path = []
                        curr = goal
                        while curr is not None:
                            path.append(curr)
                            curr = came_from[curr]
                        path.reverse()
                        return path
        return []

# ORCA with Spatial Hash
class Agent:
    def __init__(self, id: int, x: float, y: float, radius: float = 1.0, max_speed: float = 2.0):
        self.id = id
        self.x = x
        self.y = y
        self.vx = 0.0
        self.vy = 0.0
        self.radius = radius
        self.max_speed = max_speed
        self.pref_vx = 0.0
        self.pref_vy = 0.0

class SpatialHash:
    def __init__(self, cell_size: float):
        self.cell_size = cell_size
        self.cells: Dict[Tuple[int, int], List[Agent]] = {}

    def _hash(self, x: float, y: float) -> Tuple[int, int]:
        return (int(x // self.cell_size), int(y // self.cell_size))

    def insert(self, agent: Agent):
        h = self._hash(agent.x, agent.y)
        if h not in self.cells:
            self.cells[h] = []
        self.cells[h].append(agent)

    def query(self, x: float, y: float, radius: float) -> List[Agent]:
        min_x, max_x = int((x - radius) // self.cell_size), int((x + radius) // self.cell_size)
        min_y, max_y = int((y - radius) // self.cell_size), int((y + radius) // self.cell_size)
        
        found = []
        for cx in range(min_x, max_x + 1):
            for cy in range(min_y, max_y + 1):
                if (cx, cy) in self.cells:
                    found.extend(self.cells[(cx, cy)])
        return found
        
class ORCA:
    """Optimal Reciprocal Collision Avoidance evaluating local relative velocities."""
    def __init__(self, max_neighbors: int = 10, time_horizon: float = 5.0):
        self.max_neighbors = max_neighbors
        self.time_horizon = time_horizon

    def compute_new_velocity(self, agent: Agent, neighbors: List[Agent], time_step: float):
        """Evaluates bounding and avoidance vectors against neighboring agents."""
        avoidance_vx, avoidance_vy = 0.0, 0.0
        for neighbor in neighbors:
            if neighbor.id == agent.id:
                continue
                
            dx = agent.x - neighbor.x
            dy = agent.y - neighbor.y
            dist = math.hypot(dx, dy)
            min_dist = agent.radius + neighbor.radius
            
            if dist < min_dist + 2.0: # Close proximity
                # Repulsive vector
                if dist > 0.0001:
                    mag = (min_dist + 2.0 - dist) / dist
                    avoidance_vx += dx * mag
                    avoidance_vy += dy * mag

        # Combine preferred velocity with avoidance
        new_vx = agent.pref_vx + avoidance_vx
        new_vy = agent.pref_vy + avoidance_vy
        
        # Cap at max speed
        speed = math.hypot(new_vx, new_vy)
        if speed > agent.max_speed:
            new_vx = (new_vx / speed) * agent.max_speed
            new_vy = (new_vy / speed) * agent.max_speed
            
        agent.vx = new_vx
        agent.vy = new_vy
