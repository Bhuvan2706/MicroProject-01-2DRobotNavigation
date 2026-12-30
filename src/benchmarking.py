# Usage: python -m src.benchmarking

import statistics
import time
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from src.occupancy_grid import OccupancyGrid
from src.path_planning import ALGORITHMS, Position, SearchResult, bfs


@dataclass
class BenchmarkResult:
    algorithm: str
    path_length: float
    nodes_expanded: int
    time_ms: float


def create_random_grid(
    width: int,
    height: int,
    obstacle_ratio: float,
    start: Position,
    goal: Position,
    seed: int = 42,
    max_attempts: int = 100,
) -> OccupancyGrid:
    if not 0 <= obstacle_ratio < 1:
        raise ValueError("Obstacle ratio must be at least 0 and below 1.")

    rng = np.random.default_rng(seed)
    obstacle_count = int(obstacle_ratio * width * height)
    cells = [
        (x, y)
        for y in range(height)
        for x in range(width)
        if (x, y) not in (start, goal)
    ]

    for _ in range(max_attempts):
        grid = OccupancyGrid(width, height)
        order = rng.permutation(len(cells))
        grid.add_obstacles([cells[i] for i in order[:obstacle_count]])

        if bfs(grid, start, goal).found:
            return grid

    raise RuntimeError(
        f"No solvable map found in {max_attempts} attempts. "
        "Use a lower obstacle ratio."
    )


def benchmark_algorithm(
    name: str,
    algorithm: Callable[[OccupancyGrid, Position, Position], SearchResult],
    grid: OccupancyGrid,
    start: Position,
    goal: Position,
    repeats: int = 10,
) -> BenchmarkResult:
    if repeats <= 0:
        raise ValueError("Repeats must be a positive integer.")

    times = []

    for _ in range(repeats):
        start_time = time.perf_counter()
        result = algorithm(grid, start, goal)
        times.append((time.perf_counter() - start_time) * 1000)

    return BenchmarkResult(
        algorithm=name,
        path_length=result.path_length,
        nodes_expanded=result.nodes_expanded,
        time_ms=statistics.median(times),
    )


def compare_algorithms(
    grid: OccupancyGrid, start: Position, goal: Position, repeats: int = 10
) -> list[BenchmarkResult]:
    return [
        benchmark_algorithm(name, algorithm, grid, start, goal, repeats)
        for name, algorithm in ALGORITHMS.items()
    ]


def print_results(results: list[BenchmarkResult]) -> None:
    print(
        f"{'Algorithm':<12}{'Path length':>12}"
        f"{'Nodes expanded':>17}{'Time (ms)':>12}"
    )
    print("-" * 53)

    for result in results:
        print(
            f"{result.algorithm:<12}{result.path_length:>12}"
            f"{result.nodes_expanded:>17}{result.time_ms:>12.3f}"
        )


def main() -> None:
    obstacle_ratio = 0.25

    for size in (20, 50, 100):
        start = (0, 0)
        goal = (size - 1, size - 1)
        grid = create_random_grid(size, size, obstacle_ratio, start, goal)

        print(f"\n{size} x {size} grid, {grid.occupancy_ratio():.0%} obstacles")
        print_results(compare_algorithms(grid, start, goal))


if __name__ == "__main__":
    main()
