from DataClasses import Graph, Grid
from CreateGraph import GraphGenerator
from Algorithms import PathfindingAlgorithms
from AdvancedGridAlgorithms import AdvancedGridAlgorithms
from ContinuousSpace import ContinuousSpace, PRM_RRT_Algorithms

def main():
    print("--- Graph Pathfinding Demonstration ---")
    print("1. Creating a random CSR Graph...")
    # Instantiate randomized dense graph with 30% edge probability
    graph = GraphGenerator.generate_random_graph(num_nodes=10, edge_probability=0.3, is_directed=False, is_weighted=True, graph_type="csr")
    
    start_node = 0
    goal_node = 9
    
    bfs_res = PathfindingAlgorithms.bfs_graph(graph, start_node, goal_node)
    print(f"BFS Path ({start_node} -> {goal_node}):", bfs_res)
    
    dfs_res = PathfindingAlgorithms.dfs_graph(graph, start_node, goal_node)
    print(f"DFS Path ({start_node} -> {goal_node}):", dfs_res)
    
    dijkstra_res = PathfindingAlgorithms.dijkstra_graph(graph, start_node, goal_node)
    if dijkstra_res:
        path, cost = dijkstra_res
        print(f"Dijkstra Path ({start_node} -> {goal_node}), Cost = {cost:.2f}: {path}")
    else:
        print(f"Dijkstra: No path to {goal_node} found.")
    
    print("\n--- Grid Pathfinding Demonstration ---")
    print("2. Creating a 10x10 Grid with obstacles (20% chance)...")
    grid = GraphGenerator.generate_grid(width=10, height=10, obstacle_probability=0.2)
    start_pos = (0, 0)
    goal_pos = (9, 9)
    
    bfs_grid_res = PathfindingAlgorithms.bfs_grid(grid, start_pos, goal_pos, allow_diagonal=False)
    print(f"Grid BFS Path (Orthogonal):", bfs_grid_res)
    
    astar_res = PathfindingAlgorithms.a_star_grid(grid, start_pos, goal_pos, allow_diagonal=True)
    if astar_res:
        path, cost = astar_res
        print(f"Grid A* Path (Diagonal allowed), Cost = {cost:.2f}:")
        print(path)
    else:
        print("No A* path found.")

    print("\n--- Advanced Grid Pathfinding ---")
    jps_res = AdvancedGridAlgorithms.jps_grid(grid, start_pos, goal_pos)
    if jps_res:
        path, cost = jps_res
        print(f"JPS Path, Cost = {cost:.2f}: {path}")
    else:
        print("No JPS path found.")
        
    theta_res = AdvancedGridAlgorithms.theta_star_grid(grid, start_pos, goal_pos)
    if theta_res:
        path, cost = theta_res
        print(f"Theta* Path, Cost = {cost:.2f}: {path}")
        smoothed = AdvancedGridAlgorithms.funnel_smoothing(path, grid)
        print(f"Funnel Smoothed Path: {smoothed}")
    else:
        print("No Theta* path found.")

    print("\n--- Continuous Space Pathfinding Validation ---")
    space = ContinuousSpace(width=100.0, height=100.0)
    space.add_obstacle(50.0, 50.0, radius=10.0)
    
    start_c = (10.0, 10.0)
    goal_c = (90.0, 90.0)
    
    prm_path, _ = PRM_RRT_Algorithms.prm(space, start_c, goal_c, num_samples=100, connection_radius=30.0)
    print(f"PRM Path ({len(prm_path)} nodes): {prm_path}")
    
    rrt_path = PRM_RRT_Algorithms.rrt(space, start_c, goal_c, step_size=5.0, max_iter=2000)
    print(f"RRT Path ({len(rrt_path)} nodes): {rrt_path}")

if __name__ == "__main__":
    main()
