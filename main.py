
import numpy as np

from src.benchmarking import compare_algorithms, print_results
from src.navigation import (
    move_robot,
    has_reached_target,
    calculate_distance,
    follow_path
)
from src.occupancy_grid import OccupancyGrid
from src.path_planning import ALGORITHMS
from src.visualization import (
    plot_robot_path,
    plot_planned_path,
    plot_algorithm_comparison
)

MAP_WIDTH = 24
MAP_HEIGHT = 16
START = (1, 1)
TARGET = (22, 14)
WALLS = [
    (6, 0, 6, 9),
    (12, 6, 12, 15),
    (16, 3, 20, 4),
    (16, 8, 20, 9)
]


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


def get_choice(title, options):
    print(f"\n{title}")
    for number, option in enumerate(options, start=1):
        print(f"  {number}. {option}")

    while True:
        choice = input(f"Enter a number from 1 to {len(options)}: ").strip()

        if choice in [str(n) for n in range(1, len(options) + 1)]:
            return int(choice) - 1

        print("Invalid choice.")


def create_demo_map():
    grid = OccupancyGrid(MAP_WIDTH, MAP_HEIGHT)

    for x_min, y_min, x_max, y_max in WALLS:
        grid.add_obstacles([
            (x, y)
            for x in range(x_min, x_max + 1)
            for y in range(y_min, y_max + 1)
        ])

    return grid


def run_straight_line_navigation():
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


def run_path_planning():
    names = list(ALGORITHMS)
    name = names[get_choice("Choose an algorithm:", names)]

    step_size = get_positive_number(
        "\nEnter the step size for robot movement: "
    )

    grid = create_demo_map()
    result = ALGORITHMS[name](grid, START, TARGET)
    trajectory = follow_path(result.path, step_size=step_size)

    print(f"\n--- {name} Navigation Completed ---")
    print(f"Start: {START}, Target: {TARGET}")
    print(f"Path length: {result.path_length} moves")
    print(f"Cells explored: {result.nodes_expanded}")
    print(f"Robot steps: {len(trajectory) - 1}")
    print(f"Final position: {trajectory[-1]}")

    plot_planned_path(grid, result, trajectory, name)


def run_algorithm_comparison():
    grid = create_demo_map()
    results = {
        name: algorithm(grid, START, TARGET)
        for name, algorithm in ALGORITHMS.items()
    }

    print(f"\nStart: {START}, Target: {TARGET}\n")
    print_results(compare_algorithms(grid, START, TARGET))

    plot_algorithm_comparison(grid, results, START, TARGET)


def main():
    print("=" * 50)
    print("        2D Autonomous Robot Navigation Simulation")
    print("=" * 50)

    modes = {
        "Straight-line navigation": run_straight_line_navigation,
        "Path planning around obstacles": run_path_planning,
        "Compare BFS, DFS, Dijkstra and A*": run_algorithm_comparison,
    }
    choice = get_choice("Choose a mode:", modes)
    list(modes.values())[choice]()


if __name__ == "__main__":
    main()
