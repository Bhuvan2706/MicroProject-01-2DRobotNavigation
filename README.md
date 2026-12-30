# 2D Robot Navigation
A Python-based 2D autonomous robot navigation simulation using vector mathematics, graph search, NumPy, and Matplotlib.

The robot plans a path around obstacles on an occupancy grid with BFS, DFS, Dijkstra, or A*, then follows it step by step.

![Paths and explored cells of BFS, DFS, Dijkstra and A* on the same map](results/algorithm_comparison.png)

## Project Evolution

This project grows version by version from a basic idea. Each version is kept in its own branch, and `main` always has the newest one.

| Version | What it adds | Code |
| ------- | ------------ | ---- |
| V1 | Robot moves in a straight line to a target | [feature/v1-basic-navigation](https://github.com/Bhuvan2706/MicroProject-01-2DRobotNavigation/tree/feature/v1-basic-navigation) |
| V2 | Path planning around obstacles with BFS, DFS, Dijkstra, and A* | [feature/v2-path-planning](https://github.com/Bhuvan2706/MicroProject-01-2DRobotNavigation/tree/feature/v2-path-planning) |
| V3 | Localization with a Kalman filter, EKF, and particle filter | Planned |

## Features

**Version 2: path planning**

- Occupancy grid map with free and occupied cells
- BFS, DFS, Dijkstra, and A* implemented from scratch
- Robot that follows the planned path around obstacles
- Plots of the path and the cells each algorithm explored
- Benchmark on reproducible random maps

**Version 1: straight-line navigation**

- User-defined starting and target coordinates
- Euclidean distance and displacement calculations
- Unit direction vector computation
- Configurable step size and arrival threshold
- Overshoot prevention
- 2D trajectory visualization

## Technologies

- Python 3.10 or newer
- NumPy
- Matplotlib
- pytest

## Project Structure

```text
2DRobotNavigation/
├── main.py
├── src/
│   ├── navigation.py
│   ├── occupancy_grid.py
│   ├── path_planning.py
│   ├── benchmarking.py
│   └── visualization.py
├── tests/
│   ├── test_navigation.py
│   ├── test_occupancy_grid.py
│   └── test_path_planning.py
├── results/
│   ├── robot_navigation_path.png
│   ├── planned_path.png
│   └── algorithm_comparison.png
├── CHANGELOG.md
└── requirements.txt
```

## Installation

Clone the repository and navigate into the project folder.

Create and activate a virtual environment:

```bash
python3 -m venv .venv
source .venv/bin/activate
```

Install dependencies:

```bash
python -m pip install -r requirements.txt
```

## Usage

Run the simulation:

```bash
python main.py
```

Then choose a mode:

1. **Straight-line navigation:** enter the start, target, step size, and arrival threshold.
2. **Path planning around obstacles:** choose an algorithm and a step size. The robot follows the planned path.
3. **Compare BFS, DFS, Dijkstra and A\*:** run all four on the same map.

Every mode saves its graph in the `results` folder.

Run the benchmark on random maps:

```bash
python -m src.benchmarking
```

## How It Works

### Straight-line motion

The robot at position $p$ moves toward the target $t$ along the unit direction vector. The step $s$ is limited by the remaining distance, so the robot never overshoots:

$$p_{new} = p + \min(s, \lVert t - p \rVert) \cdot \frac{t - p}{\lVert t - p \rVert}$$

### Path planning

Each free cell of the grid is a node. The robot moves in 4 directions and every move costs 1. The algorithms differ in which cell they expand next:

| Algorithm | Expands next | Shortest path |
| --------- | ------------ | ------------- |
| BFS | Oldest cell in the queue | Yes, because all moves cost the same |
| DFS | Newest cell on the stack | No |
| Dijkstra | Smallest $g(n)$ | Yes |
| A* | Smallest $f(n) = g(n) + h(n)$ | Yes |

Here $g(n)$ is the cost from the start to cell $n$, and $h(n)$ is the estimated cost from $n$ to the goal. A* uses the Manhattan distance:

$$h(n) = |x_n - x_{goal}| + |y_n - y_{goal}|$$

With 4-directional movement, the real path can never be shorter than this. The heuristic is therefore admissible, and A* always finds a shortest path.

## Results

Random 100 x 100 map with 25% obstacles, from corner to corner:

| Algorithm | Path length | Nodes expanded |
| --------- | ----------: | -------------: |
| BFS | 198 | 7408 |
| DFS | 3332 | 6121 |
| Dijkstra | 198 | 7408 |
| A* | 198 | 685 |

A* finds a path as short as BFS and Dijkstra while expanding about 11 times fewer nodes. BFS and Dijkstra expand the same number because every move has the same cost.

The robot following the A* path:

![Robot following the A* path around obstacles](results/planned_path.png)

## Testing

Run the automated tests:

```bash
python -m pytest tests/ -v
```

## Limitations

- The map is known in advance and does not change
- The robot is treated as a point and moves in 4 directions
- The robot's position is always known exactly

## Future Improvements

- Localization with a Kalman filter, EKF, and particle filter
- Mapping and SLAM with simulated LiDAR
- Autonomous navigation with ROS 2, Nav2, and Gazebo
- Dynamic obstacle avoidance

## Project Status

Version 2.0: path planning on an occupancy grid implemented. See [CHANGELOG.md](CHANGELOG.md) for the history.
