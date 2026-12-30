import heapq
import math
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass

from src.occupancy_grid import OccupancyGrid

Position = tuple[int, int]

MOVE_COST = 1


@dataclass
class SearchResult:

    path: list[Position]
    expanded: list[Position]

    @property
    def found(self) -> bool:
        return len(self.path) > 0

    @property
    def nodes_expanded(self) -> int:
        return len(self.expanded)

    @property
    def path_length(self) -> float:

        if not self.found:
            return math.inf

        return len(self.path) - 1


def manhattan_distance(a: Position, b: Position) -> int:
    # Admissible heuristic for 4-directional movement
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def _validate_positions(
    grid: OccupancyGrid, start: Position, goal: Position
) -> None:
    for name, position in (("Start", start), ("Goal", goal)):
        if not grid.is_inside(*position):
            raise ValueError(f"{name} {position} is outside the grid.")

        if not grid.is_free(*position):
            raise ValueError(f"{name} {position} is on an obstacle.")


def _reconstruct_path(
    parents: dict[Position, Position | None], goal: Position
) -> list[Position]:
    path = []
    current = goal

    while current is not None:
        path.append(current)
        current = parents[current]

    path.reverse()

    return path


def bfs(grid: OccupancyGrid, start: Position, goal: Position) -> SearchResult:

    _validate_positions(grid, start, goal)

    frontier = deque([start])
    parents = {start: None}
    expanded = []

    while frontier:
        current = frontier.popleft()
        expanded.append(current)

        if current == goal:
            return SearchResult(_reconstruct_path(parents, goal), expanded)

        for neighbor in grid.get_neighbors(current):
            if neighbor not in parents:
                parents[neighbor] = current
                frontier.append(neighbor)

    return SearchResult([], expanded)


def dfs(grid: OccupancyGrid, start: Position, goal: Position) -> SearchResult:

    _validate_positions(grid, start, goal)

    frontier = [(start, None)]
    parents = {}
    expanded = []

    while frontier:
        current, parent = frontier.pop()

        if current in parents:
            continue

        parents[current] = parent
        expanded.append(current)

        if current == goal:
            return SearchResult(_reconstruct_path(parents, goal), expanded)

        for neighbor in grid.get_neighbors(current):
            if neighbor not in parents:
                frontier.append((neighbor, current))

    return SearchResult([], expanded)


def _best_first_search(
    grid: OccupancyGrid,
    start: Position,
    goal: Position,
    heuristic: Callable[[Position, Position], int],
) -> SearchResult:
    _validate_positions(grid, start, goal)

    h_start = heuristic(start, goal)

    # Heap entries: (f, h, position)
    frontier = [(h_start, h_start, start)]
    g_cost = {start: 0}
    parents = {start: None}
    closed = set()
    expanded = []

    while frontier:
        _, _, current = heapq.heappop(frontier)

        if current in closed:
            continue

        closed.add(current)
        expanded.append(current)

        if current == goal:
            return SearchResult(_reconstruct_path(parents, goal), expanded)

        for neighbor in grid.get_neighbors(current):
            new_cost = g_cost[current] + MOVE_COST

            if new_cost < g_cost.get(neighbor, math.inf):
                g_cost[neighbor] = new_cost
                parents[neighbor] = current
                h = heuristic(neighbor, goal)
                heapq.heappush(frontier, (new_cost + h, h, neighbor))

    return SearchResult([], expanded)


def dijkstra(
    grid: OccupancyGrid, start: Position, goal: Position
) -> SearchResult:
    return _best_first_search(grid, start, goal, lambda a, b: 0)


def astar(grid: OccupancyGrid, start: Position, goal: Position) -> SearchResult:
    return _best_first_search(grid, start, goal, manhattan_distance)


ALGORITHMS = {
    "BFS": bfs,
    "DFS": dfs,
    "Dijkstra": dijkstra,
    "A*": astar,
}
