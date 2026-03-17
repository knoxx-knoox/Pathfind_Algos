# Pathfind Algos

A Python pathfinding project focused on comparing and visualizing different traversal and route-planning techniques across multiple environments.

This repository includes:
- classic graph pathfinding
- grid-based pathfinding
- advanced grid optimizations
- continuous-space planning
- a Tkinter GUI for interactive testing
- maze generation utilities for benchmarking

## Features

### Graph pathfinding
- BFS
- DFS
- Dijkstra
- support for multiple graph representations:
  - adjacency list
  - adjacency matrix
  - CSR (Compressed Sparse Row)

### Grid pathfinding
- BFS
- DFS
- Dijkstra
- A*
- Greedy Best-First Search
- Bidirectional BFS
- Bidirectional A*

### Advanced grid algorithms
- Jump Point Search (JPS)
- Theta*
- line-of-sight checks
- funnel-based path smoothing
- simplified D* Lite structure

### Continuous-space planning
- PRM (Probabilistic Roadmap)
- RRT (Rapidly-exploring Random Tree)
- circular obstacle handling

### Extra simulation components
- maze generation
- basic ORCA-style collision avoidance utilities
- interactive board editing through Tkinter

## Project structure

PathFindLibrary/
├── Main.py
├── GuiMain.py
├── Algorithms.py
├── AdvancedGridAlgorithms.py
├── ContinuousSpace.py
├── CreateGraph.py
├── DataClasses.py
└── MazeGenerators.py

## How it works

The project is split into separate modules so algorithms, data structures, and visualization stay independent.

- DataClasses.py defines graph, edge, node, and grid structures.
- Algorithms.py contains the core pathfinding algorithms.
- AdvancedGridAlgorithms.py adds more advanced grid techniques like JPS and Theta*.
- ContinuousSpace.py handles non-grid planning such as PRM and RRT.
- CreateGraph.py generates random graphs and obstacle grids.
- MazeGenerators.py builds test environments.
- GuiMain.py provides an interactive GUI to draw obstacles, choose algorithms, resize the board, and generate mazes.
- Main.py runs a console-based demonstration of several algorithms.

## Running the project

### 1. Clone the repository

git clone https://github.com/knoxx-knoox/Pathfind_Algos.git
cd Pathfind_Algos

### 2. Run the console demo

python Main.py

### 3. Run the GUI

python GuiMain.py

## GUI capabilities

The Tkinter interface allows you to:
- place and remove obstacles
- set start and goal nodes
- switch between different pathfinding algorithms
- resize the grid
- generate mazes
- visually inspect the produced path

## Educational value

This project is useful for:
- learning differences between uninformed and informed search
- comparing graph and grid representations
- testing how heuristics affect path quality
- experimenting with continuous-space planning methods
- building a base for later game AI or robotics projects

## Requirements

- Python 3.x
- Tkinter

Most Python installations already include Tkinter.

## Notes

This project looks like a library-style learning project rather than a fully packaged pip module. It is best presented as an algorithm sandbox / educational toolkit.

Also, remove __pycache__ before uploading if it is already inside your folder, because that should not be tracked.

## Future improvements

- add weighted terrain editing in GUI
- add runtime / node-expansion comparisons between algorithms
- export generated mazes and paths
- add animation for frontier expansion
- package the project properly for reuse
- add test coverage
