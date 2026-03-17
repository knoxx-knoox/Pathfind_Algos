import random
from DataClasses import AdjacencyListGraph, MatrixGraph, CSRGraph, Graph, Grid

class GraphGenerator:
    """Generates randomized graph and grid structures."""

    @staticmethod
    def generate_random_graph(
        num_nodes: int,
        edge_probability: float,
        is_directed: bool = False,
        is_weighted: bool = False,
        weight_range: tuple = (1.0, 10.0),
        graph_type: str = "adj_list"
    ) -> Graph:
        """Generates a random graph structure based on specified parameters."""
        if graph_type == "adj_list":
            graph = AdjacencyListGraph(num_nodes, is_directed, is_weighted)
        elif graph_type == "matrix":
            graph = MatrixGraph(num_nodes, is_directed, is_weighted)
        elif graph_type == "csr":
            graph = CSRGraph(num_nodes, is_directed, is_weighted)
        else:
            raise ValueError(f"Invalid graph_type: '{graph_type}'. Choose 'adj_list', 'matrix', or 'csr'.")

        for i in range(num_nodes):
            for j in range(num_nodes):
                if i == j:
                    continue
                
                # If undirected, only go through upper triangle to avoid adding edge twice
                if not is_directed and j < i:
                    continue
                    
                if random.random() < edge_probability:
                    weight = random.uniform(*weight_range) if is_weighted else 1.0
                    graph.add_edge(i, j, weight)
                        
        if graph_type == "csr":
            # Must build CSR structure after all edges are added
            graph.build()
            
        return graph

    @staticmethod
    def generate_grid(width: int, height: int, obstacle_probability: float = 0.2) -> Grid:
        """Generates a random 2D grid populated with obstacles."""
        grid = Grid(width, height)
        for y in range(height):
            for x in range(width):
                if random.random() < obstacle_probability:
                    grid.set_obstacle(x, y, True)
                    
        # Guarantee clear start and goal nodes.
        grid.set_obstacle(0, 0, False)
        grid.set_obstacle(width - 1, height - 1, False)
        
        return grid
