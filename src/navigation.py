import numpy as np

def calculate_displacement(robot_pos, target_pos):

    displacement = target_pos - robot_pos
    
    return displacement

def calculate_distance(robot_pos, target_pos):

    displacement = calculate_displacement(robot_pos, target_pos)
    
    return float(np.linalg.norm(displacement))

def calculate_direction(robot_pos, target_pos):
    displacement = calculate_displacement(robot_pos, target_pos)
    distance     = calculate_distance(robot_pos, target_pos)
    if distance == 0:
        return np.zeros(2)

    return displacement / distance

def move_robot(robot_pos, target_pos, step_size = 0.5):
    if step_size <= 0:
        raise ValueError("Step size must be positive.")

    distance = calculate_distance(robot_pos, target_pos)
    if distance == 0:
        return robot_pos.copy()
    direction = calculate_direction(robot_pos, target_pos)
    actual_step_size = min(step_size, distance)
    new_pos = robot_pos + direction * actual_step_size
    
    return new_pos

def has_reached_target(robot_pos, target_pos, threshold=0.1):
    
    if threshold < 0:
        raise ValueError("Threshold must be non-negative.")
    distance = calculate_distance(robot_pos, target_pos)
    
    return distance <= threshold

def follow_path(path, step_size=0.5):

    if len(path) == 0:
        raise ValueError("Path must not be empty.")

    robot_pos = np.array(path[0], dtype=float)
    trajectory = [robot_pos.copy()]

    for waypoint in path[1:]:
        target_pos = np.array(waypoint, dtype=float)

        while not has_reached_target(robot_pos, target_pos, threshold=1e-9):
            robot_pos = move_robot(robot_pos, target_pos, step_size=step_size)
            trajectory.append(robot_pos.copy())

    return trajectory
