import numpy as np
import pytest

from src.occupancy_grid import OccupancyGrid


@pytest.fixture
def grid():
    return OccupancyGrid(width=5, height=5)


def test_grid_initialization(grid):

    assert grid.width == 5
    assert grid.height == 5
    assert grid.grid.shape == (5, 5)
    assert np.all(grid.grid == 0)


def test_rectangular_grid():

    grid = OccupancyGrid(8, 4)

    assert grid.grid.shape == (4, 8)


@pytest.mark.parametrize(
    "width, height",
    [(0, 5), (5, 0), (-1, 5), (5, -1)]
)
def test_invalid_dimensions(width, height):

    with pytest.raises(ValueError):
        OccupancyGrid(width, height)


@pytest.mark.parametrize(
    "x, y",
    [(0, 0), (4, 4), (2, 3)]
)
def test_valid_coordinates(grid, x, y):

    assert grid.is_inside(x, y)


@pytest.mark.parametrize(
    "x, y",
    [(-1, 0), (0, -1), (5, 0), (0, 5)]
)
def test_invalid_coordinates(grid, x, y):

    assert not grid.is_inside(x, y)


def test_free_cell(grid):

    assert grid.is_free(2, 2)


def test_outside_cell_is_not_free(grid):

    assert not grid.is_free(-1, 0)


def test_add_obstacle(grid):

    grid.add_obstacle(2, 3)

    assert grid.grid[3, 2] == 1
    assert not grid.is_free(2, 3)


def test_remove_obstacle(grid):

    grid.add_obstacle(2, 2)
    grid.remove_obstacle(2, 2)

    assert grid.is_free(2, 2)


def test_add_multiple_obstacles(grid):

    obstacles = [(1, 1), (2, 2), (3, 3)]

    grid.add_obstacles(obstacles)

    assert grid.obstacle_count() == 3


def test_invalid_obstacle(grid):

    with pytest.raises(ValueError):
        grid.add_obstacle(10, 10)


def test_invalid_obstacle_removal(grid):

    with pytest.raises(ValueError):
        grid.remove_obstacle(-1, 0)


def test_center_neighbors(grid):

    expected = {
        (3, 2),
        (1, 2),
        (2, 3),
        (2, 1),
    }

    assert set(grid.get_neighbors((2, 2))) == expected


def test_neighbor_order_is_fixed(grid):

    assert grid.get_neighbors((2, 2)) == [(3, 2), (1, 2), (2, 3), (2, 1)]


def test_corner_neighbors(grid):

    expected = {(1, 0), (0, 1)}

    assert set(grid.get_neighbors((0, 0))) == expected


def test_neighbors_with_obstacles(grid):

    grid.add_obstacle(3, 2)
    grid.add_obstacle(2, 3)

    expected = {(1, 2), (2, 1)}

    assert set(grid.get_neighbors((2, 2))) == expected


def test_blocked_position_neighbors(grid):

    grid.add_obstacle(2, 2)

    assert grid.get_neighbors((2, 2)) == []


def test_outside_position_neighbors(grid):

    assert grid.get_neighbors((-1, 0)) == []


def test_obstacle_count(grid):

    grid.add_obstacles([(1, 1), (2, 2)])

    assert grid.obstacle_count() == 2


def test_duplicate_obstacle(grid):

    grid.add_obstacle(1, 1)
    grid.add_obstacle(1, 1)

    assert grid.obstacle_count() == 1


def test_occupancy_ratio(grid):

    grid.add_obstacles([(1, 1), (2, 2)])

    assert grid.occupancy_ratio() == pytest.approx(2 / 25)


def test_clear_grid(grid):

    grid.add_obstacles([(1, 1), (2, 2)])
    grid.clear()

    assert grid.obstacle_count() == 0
    assert np.all(grid.grid == 0)


def test_get_grid_returns_copy(grid):

    copied_grid = grid.get_grid()

    copied_grid[0, 0] = 1

    assert grid.grid[0, 0] == 0