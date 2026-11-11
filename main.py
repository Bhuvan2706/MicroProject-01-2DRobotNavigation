
import numpy as np

from src.navigation import (
    move_robot,
    has_reached_target,
    calculate_distance
)
from src.visualization import plot_robot_path


def get_position(name):
    while True:
        try:
            x = float(input(f"Enter the x-coordinate for {name}: "))
            y = float(input(f"Enter the y-coordinate for {name}: "))

            if not np.isfinite([x, y]).all():
                raise ValueError("Coordinates must be finite numbers.")

            return np.array([x, y], dtype=float)

        except ValueError as e:
            print(f"Invalid input: {e}. Please enter valid numeric coordinates.")


def get_positive_number(prompt):
    while True:
        try:
            value = float(input(prompt))

            if not np.isfinite(value) or value <= 0:
                raise ValueError("The number must be positive and finite.")

            return value

        except ValueError as e:
            print(f"Invalid input: {e}. Please enter a positive number.")


def main():
    print("=" * 50)
    print("        2D Autonomous Robot Navigation Simulation")
    print("=" * 50)

    print("\nEnter robot starting position:")
    robot_pos = get_position("Robot")

    print("\nEnter target position:")
    target_pos = get_position("Target")

    step_size = get_positive_number(
        "\nEnter the step size for robot movement: "
    )

    threshold_distance = get_positive_number(
        "\nEnter the threshold distance to consider the target reached: "
    )

    initial_distance = calculate_distance(robot_pos, target_pos)

    trajectory = [robot_pos.copy()]
    step_count = 0

    print("\nStarting robot navigation...\n")
    print(f"Initial distance to target: {initial_distance:.4f}")

    while not has_reached_target(
        robot_pos, target_pos, threshold=threshold_distance
    ):
        robot_pos = move_robot(
            robot_pos, target_pos, step_size=step_size
        )

        trajectory.append(robot_pos.copy())
        step_count += 1

        current_distance = calculate_distance(robot_pos, target_pos)

        print(
            f"Step {step_count}: "
            f"X Position: {robot_pos[0]:.4f}, "
            f"Y Position: {robot_pos[1]:.4f}, "
            f"Distance to Target: {current_distance:.4f}"
        )

    final_distance = calculate_distance(robot_pos, target_pos)

    total_distance = sum(
        calculate_distance(trajectory[i - 1], trajectory[i])
        for i in range(1, len(trajectory))
    )

    print("\n--- Navigation Completed ---")
    print(f"Final position: {robot_pos}")
    print(f"Total steps: {step_count}")
    print(f"Total distance traveled: {total_distance:.4f}")
    print(f"Final distance to target: {final_distance:.6f}")

    plot_robot_path(trajectory, target_pos, save_path=True)


if __name__ == "__main__":
    main()
