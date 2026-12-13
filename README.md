# Maze Solver Robot (C++17 Pathfinding + ROS)

![C++17](https://img.shields.io/badge/Language-C%2B%2B17%20(-Wall%20-Werror)-00599C)
![ROS](https://img.shields.io/badge/ROS-Autonomous%20Maze%20Navigation-005A9C)
![CI](https://github.com/tastangh/maze_solver_robot/actions/workflows/ci.yml/badge.svg)
![License](https://img.shields.io/badge/License-Unlicensed-lightgrey)

Autonomous maze-solving library and ROS1 TurtleBot3 controller. Isolates the pure C++17 pathfinding engine (`include/maze_solver/solver.hpp`, `src/solver.cpp`) — implementing Right-Hand Wall Following (reactive, zero prior map), Breadth-First Search (BFS), and A* with Manhattan heuristic — alongside the original ROS1 LaserScan wall-follower package preserved under `ros/solve_maze/`.

## Visual Proof

### 16x16 Maze Pathfinding: Reactive Wall Follower vs. Optimal BFS & A*
![Maze Solver Comparison](docs/assets/maze-solver-comparison.png)

## System Architecture

```mermaid
flowchart LR
    A["MazeGrid (16x16)<br/>Start (1,1) -> Goal (14,14)"] --> B1["Right-Hand Wall Follower<br/>Reactive Local Rule"]
    A --> B2["BFS Shortest Path<br/>Unweighted Graph Search"]
    A --> B3["A* Search<br/>Manhattan Heuristic"]
    B1 --> C["SolveResult & C++17 Tests<br/>Path Length & Node Expansions"]
    B2 --> C
    B3 --> C
```

## Repository Structure

```text
.
├── .github/workflows/ci.yml
├── docs/assets/
│   └── maze-solver-comparison.png
├── include/maze_solver/
│   └── solver.hpp
├── ros/solve_maze/
│   ├── src/solver.cpp
│   ├── CMakeLists.txt
│   └── package.xml
├── src/
│   ├── demo_main.cpp
│   └── solver.cpp
├── tests/
│   └── test_solver.cpp
├── Makefile
└── README.md
```

## Quick Start

```bash
# Build standalone C++17 solvers and run unit tests
make all
make test

# Run 16x16 benchmark comparing Wall Follower, BFS, and A*
./build/solver_demo | head -n 5

# Clean build artifacts
make clean
```

## Verified Results & Benchmarks

Executed on the `16x16` maze (`Start=(1,1)` to `Goal=(14,14)`) with compiled `./build/solver_demo`:

| Algorithm | Prior Map Required | Path Length (cells) | Steps / Expanded Nodes |
| :--- | :---: | :---: | :---: |
| Right-Hand Wall Follower | No | `63` | `62` steps |
| BFS | Yes | **`27`** (optimal) | `85` nodes |
| A* (Manhattan Heuristic) | Yes | **`27`** (optimal) | **`52`** nodes (`-38.8%` vs. BFS) |

## Limitations

- **Simply-Connected Maze Assumption for Wall Follower:** Right-hand wall following guarantees exit only in simply-connected mazes without disconnected interior wall islands; BFS and A* handle arbitrary graph topologies once the occupancy map is known.

## License

No `LICENSE` file is currently present in this repository. All rights remain with the author unless an open-source license is added.
