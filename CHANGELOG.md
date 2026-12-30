# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

## [2.0.0] - Unreleased

### Added

- Occupancy grid map with free and occupied cells (`src/occupancy_grid.py`)
- BFS, DFS, Dijkstra and A* path planning with 4-directional movement (`src/path_planning.py`)
- Manhattan distance heuristic for A*
- Benchmark comparing path length, nodes expanded and run time on random maps (`src/benchmarking.py`)
- Robot that follows a planned path (`follow_path` in `src/navigation.py`)
- Plots of the planned path and of the cells explored by each algorithm
- Unit tests for the occupancy grid, the path planning algorithms and path following

### Changed

- `main.py` now starts with a menu: straight-line navigation, path planning or algorithm comparison

### Fixed

- Stray `#` in the title of the trajectory plot
- Dependency file renamed to `requirements.txt` to match the installation instructions

## [1.0.0] - 2026-11-11

### Added

- 2D robot navigation from a start position to a target position
- Euclidean distance, displacement and unit direction vector calculations
- Configurable step size and arrival threshold
- Overshoot prevention
- Trajectory plot saved to the `results` folder
- Unit tests for the navigation functions
