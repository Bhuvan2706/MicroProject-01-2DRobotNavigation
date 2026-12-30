import numpy as np

class OccupancyGrid:

    FREE = 0
    OCCUPIED = 1
    DIRECTIONS = (
        (1,0),
        (-1,0),
        (0,1),
        (0,-1),
    )

    def __init__(self, width: int, height: int):

        if width <= 0 or height <= 0:
            raise ValueError("Width and height must be positive integers.")

        self.width = width
        self.height = height

        self.grid = np.zeros((height, width), dtype=np.uint8)

    def is_inside(self, x: int, y: int) -> bool:
        return 0 <= x < self.width and 0 <= y < self.height

    def is_free(self, x: int, y: int) -> bool:
        if not self.is_inside(x, y):
            return False

        return bool(self.grid[y, x] == self.FREE)

    def add_obstacle(self, x: int, y: int) -> None:
        if not self.is_inside(x, y):
            raise ValueError("Coordinates are out of bounds.")

        self.grid[y, x] = self.OCCUPIED

    def remove_obstacle(self, x: int, y: int) -> None:
        if not self.is_inside(x, y):
            raise ValueError("Coordinates are out of bounds.")

        self.grid[y, x] = self.FREE

    def add_obstacles(self, obstacles: list[tuple[int,int]]) -> None:
        for x, y in obstacles:
            self.add_obstacle(x, y)

    def get_neighbors(self, position: tuple[int,int]) -> list[tuple[int,int]]:
        x, y = position
        if not self.is_free(x, y):
            return []
        
        neighbors = []

        for dx, dy in self.DIRECTIONS:
            nx, ny = x + dx, y + dy
            if self.is_inside(nx, ny) and self.is_free(nx, ny):
                neighbors.append((nx, ny))

        return neighbors

    def obstacle_count(self) -> int:
        return int(np.count_nonzero(self.grid == self.OCCUPIED))

    def occupancy_ratio(self) -> float:

        return self.obstacle_count() / (self.width * self.height)

    def clear(self) -> None:
        self.grid.fill(self.FREE)

    def get_grid(self) -> np.ndarray:
        return self.grid.copy()