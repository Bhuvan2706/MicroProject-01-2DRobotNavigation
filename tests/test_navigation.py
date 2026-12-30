
import numpy as np
import pytest

from src.navigation import (
    calculate_displacement,
    calculate_distance,
    calculate_direction,
    move_robot,
    has_reached_target,
    follow_path
)


def test_displacement():
    robot_pos = np.array([2.0, 3.0])
    target_pos = np.array([5.0, 7.0])

    result = calculate_displacement(robot_pos, target_pos)

    np.testing.assert_allclose(result, [3.0, 4.0], rtol=1e-5)


def test_distance():
    robot_pos = np.array([2.0, 3.0])
    target_pos = np.array([5.0, 7.0])

    result = calculate_distance(robot_pos, target_pos)

    assert np.isclose(result, 5.0, rtol=1e-5)


def test_direction():
    robot_pos = np.array([2.0, 3.0])
    target_pos = np.array([5.0, 7.0])

    result = calculate_direction(robot_pos, target_pos)

    np.testing.assert_allclose(result, [0.6, 0.8], rtol=1e-5)


def test_zero_distance_direction():
    robot_pos = np.array([2.0, 3.0])

    result = calculate_direction(robot_pos, robot_pos)

    np.testing.assert_allclose(result, [0.0, 0.0], rtol=1e-5)


def test_move_robot():
    robot_pos = np.array([2.0, 3.0])
    target_pos = np.array([5.0, 7.0])

    result = move_robot(robot_pos, target_pos, step_size=1.0)

    np.testing.assert_allclose(result, [2.6, 3.8], rtol=1e-5)


def test_no_overshooting():
    robot_pos = np.array([2.0, 3.0])
    target_pos = np.array([2.5, 3.5])

    result = move_robot(robot_pos, target_pos, step_size=1.0)

    np.testing.assert_allclose(result, target_pos, rtol=1e-5)


def test_has_reached_target():
    robot_pos = np.array([2.0, 3.0])

    result = move_robot(robot_pos, robot_pos)

    assert has_reached_target(
        result, robot_pos, threshold=1e-5
    )


def test_has_not_reached_target():
    robot_pos = np.array([2.0, 3.0])
    target_pos = np.array([5.0, 7.0])

    assert not has_reached_target(
        robot_pos, target_pos, threshold=1e-5
    )


def test_move_robot_with_zero_step_size():
    robot_pos = np.array([2.0, 3.0])
    target_pos = np.array([5.0, 7.0])

    with pytest.raises(ValueError):
        move_robot(robot_pos, target_pos, step_size=0.0)


def test_invalid_threshold():
    robot_pos = np.array([2.0, 3.0])
    target_pos = np.array([5.0, 7.0])

    with pytest.raises(ValueError):
        has_reached_target(
            robot_pos, target_pos, threshold=-1.0
        )


@pytest.mark.parametrize("step_size", [0.3, 0.5, 1.0, 5.0])
def test_follow_path_visits_every_waypoint(step_size):
    path = [(0, 0), (1, 0), (1, 1), (1, 2)]

    trajectory = follow_path(path, step_size=step_size)

    np.testing.assert_allclose(trajectory[0], path[0])
    np.testing.assert_allclose(trajectory[-1], path[-1])
    for waypoint in path:
        assert any(np.allclose(position, waypoint) for position in trajectory)


def test_follow_path_respects_step_size():
    trajectory = follow_path([(0, 0), (1, 0), (1, 1)], step_size=0.3)

    steps = np.linalg.norm(np.diff(trajectory, axis=0), axis=1)

    assert np.all(steps <= 0.3 + 1e-9)


def test_follow_path_with_single_position():
    trajectory = follow_path([(2, 3)])

    assert len(trajectory) == 1
    np.testing.assert_allclose(trajectory[0], [2.0, 3.0])


def test_follow_empty_path():
    with pytest.raises(ValueError):
        follow_path([])
