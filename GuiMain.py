import tkinter as tk
from tkinter import ttk, messagebox
import math

from DataClasses import Grid
from Algorithms import PathfindingAlgorithms
from AdvancedGridAlgorithms import AdvancedGridAlgorithms
from MazeGenerators import MazeGenerators

class PathfindingGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("PathFindLibrary GUI")
        
        self.cols = 30
        self.rows = 20
        self.cell_size = 25
        
        # UI State
        self.start_pos = (2, 10)
        self.goal_pos = (27, 10)
        self.obstacles = set()
        self.path = []
        
        self.mode = "obstacle" # "obstacle", "start", "goal"
        
        self.control_frame = tk.Frame(self.root, padx=10, pady=10)
        self.control_frame.pack(side=tk.TOP, fill=tk.X)
        self.canvas_frame = tk.Frame(self.root)
        self.canvas_frame.pack(padx=10, pady=10, expand=True, fill=tk.BOTH)
        
        self.setup_ui()
        self.create_canvas()

    def setup_ui(self):
        # Primary toolbar
        row1 = tk.Frame(self.control_frame)
        row1.pack(fill=tk.X, pady=2)
        
        # Mode Selection
        tk.Label(row1, text="Draw Mode:").pack(side=tk.LEFT)
        self.mode_var = tk.StringVar(value="obstacle")
        tk.Radiobutton(row1, text="Obstacle", variable=self.mode_var, value="obstacle", command=self.update_mode).pack(side=tk.LEFT)
        tk.Radiobutton(row1, text="Start Node", variable=self.mode_var, value="start", command=self.update_mode).pack(side=tk.LEFT)
        tk.Radiobutton(row1, text="Goal Node", variable=self.mode_var, value="goal", command=self.update_mode).pack(side=tk.LEFT)
        
        tk.Button(row1, text="Clear Path", command=self.clear_path).pack(side=tk.LEFT, padx=10)
        tk.Button(row1, text="Clear All", command=self.clear_all).pack(side=tk.LEFT, padx=5)

        # Algorithm selection
        row2 = tk.Frame(self.control_frame)
        row2.pack(fill=tk.X, pady=2)
        
        tk.Label(row2, text="Algorithm:").pack(side=tk.LEFT)
        self.algo_var = tk.StringVar(value="A*")
        algorithms = ["A*", "Dijkstra", "BFS", "DFS", "JPS", "Theta*", "GBFS", "Bi-BFS", "Bi-A*"]
        self.algo_dropdown = ttk.Combobox(row2, textvariable=self.algo_var, values=algorithms, state="readonly", width=12)
        self.algo_dropdown.pack(side=tk.LEFT, padx=5)
        tk.Button(row2, text="Run Pathfinding", command=self.run_pathfinding, bg="#4CAF50", fg="white").pack(side=tk.LEFT, padx=10)
        
        # Grid configuration
        row3 = tk.Frame(self.control_frame)
        row3.pack(fill=tk.X, pady=2)
        
        # Grid Size Inputs
        tk.Label(row3, text="Cols:").pack(side=tk.LEFT)
        self.cols_var = tk.IntVar(value=self.cols)
        tk.Entry(row3, textvariable=self.cols_var, width=4).pack(side=tk.LEFT, padx=2)
        tk.Label(row3, text="Rows:").pack(side=tk.LEFT)
        self.rows_var = tk.IntVar(value=self.rows)
        tk.Entry(row3, textvariable=self.rows_var, width=4).pack(side=tk.LEFT, padx=2)
        tk.Button(row3, text="Resize Board", command=self.resize_board).pack(side=tk.LEFT, padx=(5, 20))
        
        # Maze Generation
        tk.Label(row3, text="Maze:").pack(side=tk.LEFT)
        self.maze_var = tk.StringVar(value="Recursive Backtracker")
        mazes = ["Recursive Backtracker", "Prim's Algorithm", "Recursive Division", "Random Scatter"]
        self.maze_dropdown = ttk.Combobox(row3, textvariable=self.maze_var, values=mazes, state="readonly", width=20)
        self.maze_dropdown.pack(side=tk.LEFT, padx=5)
        tk.Button(row3, text="Generate Maze", command=self.generate_maze, bg="#2196F3", fg="white").pack(side=tk.LEFT, padx=5)

    def create_canvas(self):
        if hasattr(self, 'canvas'):
            self.canvas.destroy()
            
        canvas_width = self.cols * self.cell_size
        canvas_height = self.rows * self.cell_size
        self.canvas = tk.Canvas(self.canvas_frame, width=canvas_width, height=canvas_height, bg="white", borderwidth=1, relief="solid")
        self.canvas.pack()
        
        # Event bindings
        self.canvas.bind("<Button-1>", self.on_canvas_click)
        self.canvas.bind("<B1-Motion>", self.on_canvas_drag)
        self.canvas.bind("<Button-3>", self.on_canvas_right_click) # Secondary binding for erase
        self.canvas.bind("<B3-Motion>", self.on_canvas_right_drag)

    def update_mode(self):
        self.mode = self.mode_var.get()

    def get_cell(self, event):
        x = event.x // self.cell_size
        y = event.y // self.cell_size
        if 0 <= x < self.cols and 0 <= y < self.rows:
            return x, y
        return None

    def on_canvas_click(self, event):
        cell = self.get_cell(event)
        if not cell: return
        
        if self.mode == "start":
            if cell != self.goal_pos and cell not in self.obstacles:
                self.start_pos = cell
        elif self.mode == "goal":
            if cell != self.start_pos and cell not in self.obstacles:
                self.goal_pos = cell
        elif self.mode == "obstacle":
            if cell != self.start_pos and cell != self.goal_pos:
                self.obstacles.add(cell)
                
        self.clear_path()
        self.draw_grid()

    def on_canvas_drag(self, event):
        if self.mode == "obstacle":
            cell = self.get_cell(event)
            if cell and cell != self.start_pos and cell != self.goal_pos:
                self.obstacles.add(cell)
                self.draw_grid()

    def on_canvas_right_click(self, event):
        cell = self.get_cell(event)
        if cell in self.obstacles:
            self.obstacles.remove(cell)
            self.clear_path()
            self.draw_grid()

    def on_canvas_right_drag(self, event):
        cell = self.get_cell(event)
        if cell in self.obstacles:
            self.obstacles.remove(cell)
            self.draw_grid()

    def clear_path(self):
        self.path = []
        self.draw_grid()

    def clear_all(self):
        self.obstacles.clear()
        self.path = []
        self.draw_grid()

    def resize_board(self):
        try:
            new_cols = int(self.cols_var.get())
            new_rows = int(self.rows_var.get())
            if new_cols < 5 or new_rows < 5:
                messagebox.showwarning("Invalid Size", "Grid dimensions must be at least 5.")
                return
            if new_cols > 100 or new_rows > 100:
                if not messagebox.askyesno("Large Grid", "Large grids might be slow to render. Continue?"):
                    return
            self.cols = new_cols
            self.rows = new_rows
            
            # Constrain markers within new bounds
            self.start_pos = (min(self.start_pos[0], self.cols - 1), min(self.start_pos[1], self.rows - 1))
            self.goal_pos = (min(self.goal_pos[0], self.cols - 1), min(self.goal_pos[1], self.rows - 1))
            
            # Prune invalid obstacles
            self.obstacles = {(x, y) for (x, y) in self.obstacles if x < self.cols and y < self.rows}
            self.path = []
            
            self.create_canvas()
            self.draw_grid()
        except ValueError:
            messagebox.showerror("Error", "Please enter valid integer dimensions.")

    def generate_maze(self):
        maze_type = self.maze_var.get()
        grid = Grid(self.cols, self.rows)
        
        if maze_type == "Recursive Backtracker":
            MazeGenerators.recursive_backtracker(grid)
        elif maze_type == "Prim's Algorithm":
            MazeGenerators.prims_maze(grid)
        elif maze_type == "Random Scatter":
            MazeGenerators.random_scatter(grid)
        elif maze_type == "Recursive Division":
            MazeGenerators.recursive_division(grid)
            
        self.obstacles.clear()
        for y in range(self.rows):
            for x in range(self.cols):
                if grid.grid[y][x] == math.inf:
                    self.obstacles.add((x, y))
                    
        # Guarantee unblocked markers
        if self.start_pos in self.obstacles: self.obstacles.remove(self.start_pos)
        if self.goal_pos in self.obstacles: self.obstacles.remove(self.goal_pos)
        
        self.path = []
        self.draw_grid()

    def draw_grid(self):
        self.canvas.delete("all")
        
        # Draw grid lines
        for r in range(self.rows):
            for c in range(self.cols):
                x0 = c * self.cell_size
                y0 = r * self.cell_size
                x1 = x0 + self.cell_size
                y1 = y0 + self.cell_size
                
                # Default cell
                fill_color = "white"
                
                if (c, r) in self.obstacles:
                    fill_color = "#333333" # Dark gray obstacle
                elif (c, r) == self.start_pos:
                    fill_color = "#4CAF50" # Green start
                elif (c, r) == self.goal_pos:
                    fill_color = "#F44336" # Red goal
                elif (c, r) in self.path:
                    fill_color = "#2196F3" # Blue path
                    
                self.canvas.create_rectangle(x0, y0, x1, y1, fill=fill_color, outline="#eeeeee")

        # Render continuous path overlay
        if self.path and len(self.path) > 1:
            pts = []
            for point in self.path:
                # Handle mixed data types (int/float)
                px, py = point[0], point[1]
                pts.append(px * self.cell_size + self.cell_size / 2)
                pts.append(py * self.cell_size + self.cell_size / 2)
            self.canvas.create_line(pts, fill="#FFC107", width=3) # Amber line

    def run_pathfinding(self):
        grid = Grid(self.cols, self.rows)
        for ox, oy in self.obstacles:
            grid.set_obstacle(ox, oy, True)
            
        algo = self.algo_var.get()
        result = None
        
        self.clear_path()

        try:
            if algo == "A*":
                res = PathfindingAlgorithms.a_star_grid(grid, self.start_pos, self.goal_pos, allow_diagonal=True)
                if res: result = res[0]
            elif algo == "Dijkstra":
                res = PathfindingAlgorithms.dijkstra_grid(grid, self.start_pos, self.goal_pos, allow_diagonal=True)
                if res: result = res[0]
            elif algo == "BFS":
                result = PathfindingAlgorithms.bfs_grid(grid, self.start_pos, self.goal_pos, allow_diagonal=False)
            elif algo == "DFS":
                result = PathfindingAlgorithms.dfs_grid(grid, self.start_pos, self.goal_pos, allow_diagonal=False)
            elif algo == "JPS":
                res = AdvancedGridAlgorithms.jps_grid(grid, self.start_pos, self.goal_pos)
                if res: result = res[0]
            elif algo == "GBFS":
                result = PathfindingAlgorithms.gbfs_grid(grid, self.start_pos, self.goal_pos, allow_diagonal=False)
            elif algo == "Bi-BFS":
                result = PathfindingAlgorithms.bibfs_grid(grid, self.start_pos, self.goal_pos, allow_diagonal=False)
            elif algo == "Bi-A*":
                res = PathfindingAlgorithms.bia_star_grid(grid, self.start_pos, self.goal_pos, allow_diagonal=True)
                if res: result = res[0]
            elif algo == "Theta*":
                res = AdvancedGridAlgorithms.theta_star_grid(grid, self.start_pos, self.goal_pos, allow_diagonal=True)
                if res:
                    # Apply funnel algorithm
                    result = AdvancedGridAlgorithms.funnel_smoothing(res[0], grid)
        except Exception as e:
            messagebox.showerror("Error", f"Pathfinding failed: {e}")
            return
            
        if result:
            self.path = result
            # Layer rendering order maintained in draw_grid
            self.draw_grid()
        else:
            messagebox.showinfo("No Path", "No path could be found to the goal!")

if __name__ == "__main__":
    root = tk.Tk()
    app = PathfindingGUI(root)
    root.mainloop()
