import math
from typing import List, Tuple

class Node:
    """Graph node holding state for pathfinding evaluations."""
    def __init__(self, index: int, weight: float = math.inf, parent_index: int = -1):
        self.index = index
        self.weight = weight
        self.parent_index = parent_index

    # For priority queue comparison
    def __lt__(self, other):
        return self.weight < other.weight

    def __eq__(self, other):
        return self.index == other.index

class Edge:
    """Directed, weighted edge."""
    def __init__(self, to_node: int, weight: float = 1.0):
        self.to_node = to_node
        self.weight = weight

    def __repr__(self):
        return f"Edge({self.to_node}, weight={self.weight})"

class Graph:
    """Base graph representation."""
    def __init__(self, num_nodes: int, is_directed: bool = False, is_weighted: bool = False):
        self.num_nodes = num_nodes
        self.is_directed = is_directed
        self.is_weighted = is_weighted

    def add_edge(self, from_node: int, to_node: int, weight: float = 1.0):
        raise NotImplementedError

    def get_neighbors(self, node_index: int) -> List[Edge]:
        raise NotImplementedError

class AdjacencyListGraph(Graph):
    """Adjacency list graph."""
    def __init__(self, num_nodes: int, is_directed: bool = False, is_weighted: bool = False):
        super().__init__(num_nodes, is_directed, is_weighted)
        self.adj_list: List[List[Edge]] = [[] for _ in range(num_nodes)]

    def add_edge(self, from_node: int, to_node: int, weight: float = 1.0):
        if not self.is_weighted:
            weight = 1.0
        
        self.adj_list[from_node].append(Edge(to_node, weight))
        if not self.is_directed:
            self.adj_list[to_node].append(Edge(from_node, weight))

    def get_neighbors(self, node_index: int) -> List[Edge]:
        return self.adj_list[node_index]

class MatrixGraph(Graph):
    """Adjacency matrix graph."""
    def __init__(self, num_nodes: int, is_directed: bool = False, is_weighted: bool = False):
        super().__init__(num_nodes, is_directed, is_weighted)
        # math.inf indicates no connection
        self.matrix: List[List[float]] = [[math.inf for _ in range(num_nodes)] for _ in range(num_nodes)]
        for i in range(num_nodes):
            self.matrix[i][i] = 0.0

    def add_edge(self, from_node: int, to_node: int, weight: float = 1.0):
        if not self.is_weighted:
            weight = 1.0
            
        self.matrix[from_node][to_node] = weight
        if not self.is_directed:
            self.matrix[to_node][from_node] = weight

    def get_neighbors(self, node_index: int) -> List[Edge]:
        neighbors = []
        for to_node in range(self.num_nodes):
            if to_node != node_index and self.matrix[node_index][to_node] != math.inf:
                neighbors.append(Edge(to_node, self.matrix[node_index][to_node]))
        return neighbors

class CSRGraph(Graph):
    """Compressed Sparse Row (CSR) graph for optimized traversal."""
    def __init__(self, num_nodes: int, is_directed: bool = False, is_weighted: bool = False):
        super().__init__(num_nodes, is_directed, is_weighted)
        self.row_ptr: List[int] = [0] * (num_nodes + 1)
        self.col_ind: List[int] = []
        self.val: List[float] = []
        self._temp_edges: List[Tuple[int, int, float]] = []
        self._is_built = False

    def add_edge(self, from_node: int, to_node: int, weight: float = 1.0):
        if self._is_built:
            raise RuntimeError("Cannot add edges after CSR internal structures are built.")
        
        if not self.is_weighted:
            weight = 1.0

        self._temp_edges.append((from_node, to_node, weight))
        if not self.is_directed:
            self._temp_edges.append((to_node, from_node, weight))

    def build(self):
        """Constructs CSR arrays. Required before neighbor queries."""
        # Sort primarily by source, secondarily by destination
        self._temp_edges.sort(key=lambda x: (x[0], x[1]))
        
        self.col_ind = [e[1] for e in self._temp_edges]
        self.val = [e[2] for e in self._temp_edges]
        
        self.row_ptr = [0] * (self.num_nodes + 1)
        current_row = 0
        for i, edge in enumerate(self._temp_edges):
            u = edge[0]
            while current_row <= u:
                self.row_ptr[current_row] = i
                current_row += 1
        
        # Fill remaining rows if any
        while current_row <= self.num_nodes:
            self.row_ptr[current_row] = len(self._temp_edges)
            current_row += 1
            
        self._is_built = True
        self._temp_edges = [] # Free memory to save space

    def get_neighbors(self, node_index: int) -> List[Edge]:
        if not self._is_built:
             self.build()
        start = self.row_ptr[node_index]
        end = self.row_ptr[node_index + 1]
        
        neighbors = []
        for i in range(start, end):
            neighbors.append(Edge(self.col_ind[i], self.val[i]))
        return neighbors

class Grid:
    """2D uniform grid environment."""
    def __init__(self, width: int, height: int):
        self.width = width
        self.height = height
        # 1.0 = clear, math.inf = blocked
        self.grid: List[List[float]] = [[1.0 for _ in range(width)] for _ in range(height)]
        
    def set_obstacle(self, x: int, y: int, is_obstacle: bool = True):
        self.grid[y][x] = math.inf if is_obstacle else 1.0
        
    def set_weight(self, x: int, y: int, weight: float):
        self.grid[y][x] = weight

    def is_valid(self, x: int, y: int) -> bool:
        return 0 <= x < self.width and 0 <= y < self.height and self.grid[y][x] != math.inf

    def get_neighbors(self, x: int, y: int, allow_diagonal: bool = False) -> List[Tuple[int, int, float]]:
        """Returns valid adjacent cells and movement cost."""
        neighbors = []
        directions = [(0, 1), (1, 0), (0, -1), (-1, 0)]
        if allow_diagonal:
            directions.extend([(1, 1), (-1, 1), (1, -1), (-1, -1)])
            
        for dx, dy in directions:
            nx, ny = x + dx, y + dy
            if self.is_valid(nx, ny):
                # Base step cost is 1 for orthogonal, sqrt(2) for diagonal
                base_cost = 1.0 if dx == 0 or dy == 0 else math.sqrt(2.0)
                # Multiply by the intrinsic weight of the target node
                cost = base_cost * self.grid[ny][nx]
                neighbors.append((nx, ny, cost))
        return neighbors