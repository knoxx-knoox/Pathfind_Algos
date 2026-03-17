import random
from typing import Set, Tuple, List
from DataClasses import Grid

class MazeGenerators:
    """Procedural maze generation algorithms for Grid structures."""

    @staticmethod
    def _fill_grid_with_walls(grid: Grid):
        """Initializes grid with obstacles for carving."""
        for y in range(grid.height):
            for x in range(grid.width):
                grid.set_obstacle(x, y, True)
                
    @staticmethod
    def _get_carve_neighbors(grid: Grid, x: int, y: int) -> List[Tuple[int, int]]:
        """Retrieves valid jump-by-2 neighbors for carving."""
        neighbors = []
        for dx, dy in [(0, 2), (2, 0), (0, -2), (-2, 0)]:
            nx, ny = x + dx, y + dy
            if 0 <= nx < grid.width and 0 <= ny < grid.height:
                neighbors.append((nx, ny))
        return neighbors

    # Recursive Backtracker
    @staticmethod
    def recursive_backtracker(grid: Grid):
        """Recursive Backtracker maze generation."""
        MazeGenerators._fill_grid_with_walls(grid)
        
        # Start carving from (0,0) or odd offset depending on grid borders. Let's carve from (1,1) if possible
        start_x = 1 if grid.width > 2 else 0
        start_y = 1 if grid.height > 2 else 0
        
        grid.set_obstacle(start_x, start_y, False)
        stack = [(start_x, start_y)]
        
        while stack:
            cx, cy = stack[-1]
            unvisited_neighbors = []
            
            for nx, ny in MazeGenerators._get_carve_neighbors(grid, cx, cy):
                # Check if it's currently a wall (unvisited)
                if not grid.is_valid(nx, ny):
                    unvisited_neighbors.append((nx, ny))
                    
            if unvisited_neighbors:
                nx, ny = random.choice(unvisited_neighbors)
                # Carve the passage between current and neighbor
                grid.set_obstacle(nx, ny, False)
                grid.set_obstacle(cx + (nx - cx) // 2, cy + (ny - cy) // 2, False)
                stack.append((nx, ny))
            else:
                stack.pop()

    # Prim's Algorithm
    @staticmethod
    def prims_maze(grid: Grid):
        """Prim's Algorithm maze generation."""
        MazeGenerators._fill_grid_with_walls(grid)
        
        start_x = 1 if grid.width > 2 else 0
        start_y = 1 if grid.height > 2 else 0
        
        grid.set_obstacle(start_x, start_y, False)
        
        # Store walls as ((x1, y1), (wx, wy), (x2, y2))
        walls = []
        for nx, ny in MazeGenerators._get_carve_neighbors(grid, start_x, start_y):
            walls.append(((start_x, start_y), (start_x + (nx - start_x) // 2, start_y + (ny - start_y) // 2), (nx, ny)))
            
        while walls:
            wall_idx = random.randint(0, len(walls) - 1)
            cell1, wall, cell2 = walls.pop(wall_idx)
            
            # If cell2 is unvisited (is a wall)
            if not grid.is_valid(cell2[0], cell2[1]):
                grid.set_obstacle(wall[0], wall[1], False)
                grid.set_obstacle(cell2[0], cell2[1], False)
                
                # Add walls of cell2
                for nx, ny in MazeGenerators._get_carve_neighbors(grid, cell2[0], cell2[1]):
                    if not grid.is_valid(nx, ny):
                         walls.append((cell2, (cell2[0] + (nx - cell2[0]) // 2, cell2[1] + (ny - cell2[1]) // 2), (nx, ny)))

    # Random Scatter
    @staticmethod
    def random_scatter(grid: Grid, density: float = 0.3):
        """Uniform random obstacle scattering."""
        # Clear grid first
        for y in range(grid.height):
            for x in range(grid.width):
                grid.set_obstacle(x, y, False)
                
        for y in range(grid.height):
            for x in range(grid.width):
                if random.random() < density:
                    grid.set_obstacle(x, y, True)
                    
        # Ensure corners are clear
        grid.set_obstacle(0, 0, False)
        grid.set_obstacle(grid.width - 1, grid.height - 1, False)

    # Recursive Division
    @staticmethod
    def recursive_division(grid: Grid):
        """Recursive Division maze generation."""
        # Clear grid first
        for y in range(grid.height):
            for x in range(grid.width):
                grid.set_obstacle(x, y, False)
                
        MazeGenerators._divide(grid, 0, 0, grid.width, grid.height)

    @staticmethod
    def _divide(grid: Grid, x, y, w, h):
        if w < 3 or h < 3:
            return
            
        horizontal = random.random() < 0.5
        if w > h:
            horizontal = False
        elif h > w:
            horizontal = True

        if horizontal:
            # Wall runs horizontally, y is wall Y
            wall_y = random.choice(range(y + 1, y + h - 1, 2)) if h > 3 else y + 1
            door_x = random.choice(range(x, x + w, 2)) if w > 2 else x
            
            for cx in range(x, x + w):
                if cx != door_x:
                    grid.set_obstacle(cx, wall_y, True)
                    
            MazeGenerators._divide(grid, x, y, w, wall_y - y)
            MazeGenerators._divide(grid, x, wall_y + 1, w, y + h - wall_y - 1)
        else:
            # Wall runs vertically, x is wall X
            wall_x = random.choice(range(x + 1, x + w - 1, 2)) if w > 3 else x + 1
            door_y = random.choice(range(y, y + h, 2)) if h > 2 else y
            
            for cy in range(y, y + h):
                if cy != door_y:
                    grid.set_obstacle(wall_x, cy, True)
                    
            MazeGenerators._divide(grid, x, y, wall_x - x, h)
            MazeGenerators._divide(grid, wall_x + 1, y, x + w - wall_x - 1, h)
