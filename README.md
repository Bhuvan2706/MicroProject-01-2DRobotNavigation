# 2D Robot Navigation
A Python-based 2D autonomous robot navigation simulation using vector mathematics, NumPy, and Matplotlib.

## Features

- User-defined starting and target coordinates
- Euclidean distance and displacement calculations
- Unit direction vector computation
- Step-by-step autonomous robot movement
- Configurable step size and arrival threshold
- Overshoot prevention
- 2D trajectory visualization
- Automatic saving of trajectory graphs
- Automated unit testing using pytest

## Technologies

- Python
- NumPy
- Matplotlib
- pytest

## Project Structure

```text
2DRobotNavigation/
├── main.py
├── src/
│   ├── navigation.py
│   └── visualization.py
├── tests/
│   └── test_navigation.py
├── requirements.txt
└── results/
    └── robot_trajectory.png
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

Run the navigation simulation:

```bash
python main.py
```

Enter the robot's starting coordinates, target coordinates, step size, and arrival threshold when prompted.

The program displays the navigation steps and generates a trajectory graph.

## Testing

Run the automated tests:

```bash
python -m pytest tests/ -v
```

## Future Improvements

- Multiple-waypoint navigation
- Obstacle detection and avoidance
- A* path planning
- Animated robot movement
- Interactive 2D environment

## Project Status

Version 1.0 — Basic 2D navigation and visualization implemented.
