
import numpy as np
import pytest

from src.navigation import (
    calculate_displacement,
    calculate_distance,
    calculate_direction,
    move_robot,
    has_reached_target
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
