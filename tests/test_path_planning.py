import math

import numpy as np
import pytest

from src.navigation import follow_path
from src.occupancy_grid import OccupancyGrid
from src.path_planning import (
    ALGORITHMS,
    astar,
    bfs,
    dfs,
    dijkstra,
    manhattan_distance,
)

all_algorithms = pytest.mark.parametrize(
    "algorithm", ALGORITHMS.values(), ids=ALGORITHMS.keys()
)
optimal_algorithms = pytest.mark.parametrize(
    "algorithm", [bfs, dijkstra, astar], ids=["BFS", "Dijkstra", "A*"]
)


@pytest.fixture
def empty_grid():
    return OccupancyGrid(width=5, height=5)


@pytest.fixture
def wall_grid():
    grid = OccupancyGrid(width=5, height=5)
    grid.add_obstacles([(2, 0), (2, 1), (2, 2), (2, 3)])

    return grid


@pytest.fixture
def blocked_grid():
    grid = OccupancyGrid(width=5, height=5)
    grid.add_obstacles([(2, y) for y in range(5)])

    return grid


def random_grid(seed):

    rng = np.random.default_rng(seed)
    grid = OccupancyGrid(width=12, height=9)

    for y in range(grid.height):
        for x in range(grid.width):
            if (x, y) not in ((0, 0), (11, 8)) and rng.random() < 0.3:
                grid.add_obstacle(x, y)

    return grid


def assert_valid_path(grid, path, start, goal):

    assert path[0] == start
    assert path[-1] == goal
    assert len(path) == len(set(path))
    assert all(grid.is_free(x, y) for x, y in path)

    for current, following in zip(path, path[1:]):
        assert manhattan_distance(current, following) == 1


def test_manhattan_distance():

    assert manhattan_distance((0, 0), (3, 4)) == 7
    assert manhattan_distance((3, 4), (0, 0)) == 7
    assert manhattan_distance((2, 2), (2, 2)) == 0


@all_algorithms
def test_path_is_valid(algorithm, wall_grid):

    result = algorithm(wall_grid, (0, 0), (4, 0))

    assert result.found
    assert_valid_path(wall_grid, result.path, (0, 0), (4, 0))


@optimal_algorithms
def test_shortest_path_on_empty_grid(algorithm, empty_grid):

    result = algorithm(empty_grid, (0, 0), (4, 4))

    assert result.path_length == 8


@optimal_algorithms
def test_shortest_path_around_wall(algorithm, wall_grid):

    result = algorithm(wall_grid, (0, 0), (4, 0))

    assert result.path_length == 12
    assert (2, 4) in result.path


@all_algorithms
def test_start_equals_goal(algorithm, empty_grid):

    result = algorithm(empty_grid, (2, 2), (2, 2))

    assert result.path == [(2, 2)]
    assert result.path_length == 0


@all_algorithms
def test_no_path(algorithm, blocked_grid):

    result = algorithm(blocked_grid, (0, 0), (4, 0))

    assert not result.found
    assert result.path == []
    assert result.path_length == math.inf
    assert result.nodes_expanded == 10


@all_algorithms
@pytest.mark.parametrize(
    "start, goal",
    [((-1, 0), (4, 4)), ((0, 0), (5, 5))]
)
def test_position_outside_grid(algorithm, empty_grid, start, goal):

    with pytest.raises(ValueError):
        algorithm(empty_grid, start, goal)


@all_algorithms
@pytest.mark.parametrize(
    "start, goal",
    [((2, 0), (4, 4)), ((0, 0), (2, 0))]
)
def test_position_on_obstacle(algorithm, wall_grid, start, goal):

    with pytest.raises(ValueError):
        algorithm(wall_grid, start, goal)


@all_algorithms
def test_expanded_cells(algorithm, wall_grid):

    result = algorithm(wall_grid, (0, 0), (4, 0))

    assert result.expanded[0] == (0, 0)
    assert result.expanded[-1] == (4, 0)
    assert len(result.expanded) == len(set(result.expanded))
    assert set(result.path) <= set(result.expanded)


@all_algorithms
def test_robot_avoids_obstacles(algorithm, wall_grid):

    result = algorithm(wall_grid, (0, 0), (4, 0))
    trajectory = follow_path(result.path, step_size=0.3)

    for x, y in trajectory:
        assert wall_grid.is_free(round(x), round(y))

    np.testing.assert_allclose(trajectory[-1], (4, 0))


@all_algorithms
def test_grid_is_not_modified(algorithm, wall_grid):

    before = wall_grid.get_grid()

    algorithm(wall_grid, (0, 0), (4, 0))

    np.testing.assert_array_equal(wall_grid.get_grid(), before)


@pytest.mark.parametrize("seed", range(20))
def test_algorithms_agree_on_random_grids(seed):

    grid = random_grid(seed)
    start, goal = (0, 0), (11, 8)

    results = {
        name: algorithm(grid, start, goal)
        for name, algorithm in ALGORITHMS.items()
    }
    shortest = results["BFS"].path_length

    assert results["Dijkstra"].path_length == shortest
    assert results["A*"].path_length == shortest
    assert results["DFS"].path_length >= shortest
    assert results["DFS"].found == results["BFS"].found

    for result in results.values():
        if result.found:
            assert_valid_path(grid, result.path, start, goal)


@pytest.mark.parametrize("seed", range(20))
def test_astar_never_expands_more_than_dijkstra(seed):

    grid = random_grid(seed)
    start, goal = (0, 0), (11, 8)

    assert (
        astar(grid, start, goal).nodes_expanded
        <= dijkstra(grid, start, goal).nodes_expanded
    )


def test_astar_goes_straight_to_goal_on_empty_grid(empty_grid):

    assert astar(empty_grid, (0, 0), (4, 4)).nodes_expanded == 9
    assert dijkstra(empty_grid, (0, 0), (4, 4)).nodes_expanded == 25
