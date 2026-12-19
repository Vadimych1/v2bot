from dataclasses import dataclass
from collections import deque
import numpy as np


@dataclass(slots=True)
class FrontierCluster:
    cells: np.ndarray
    centroid: tuple[float, float]
    unknown_centroid: tuple[float, float]
    size: int


class FrontierDetector:
    def __init__(
        self,
        free_lower_threshold: float,
        obstacle_upper_threshold: float,
        min_cluster_size: int = 5,
        min_clearance: float = 0.0,
        connectivity: int = 8,
    ) -> None:
        self.free_lower_threshold = free_lower_threshold
        self.obstacle_upper_threshold = obstacle_upper_threshold
        self.min_cluster_size = min_cluster_size
        self.min_clearance = min_clearance

        if connectivity not in (4, 8):
            raise ValueError("connectivity must be either 4 or 8")

        self.connectivity = connectivity

        self._neighbors = [(-1, 0), (1, 0), (0, -1), (0, 1)]
        if connectivity == 8:
            self._neighbors += [(-1, -1), (-1, 1), (1, -1), (1, 1)]

        self.min_frontier_size = 10
        self.unknown_search_radius = 10
        self.information_lookup_coefficient = 2

    def local_unknown_gain(
        self, unknown: np.ndarray, cluster: np.ndarray, radius: int = 10
    ):
        x = cluster[:, 0]
        y = cluster[:, 1]

        x0 = max(0, x.min() - radius)
        x1 = min(unknown.shape[1], x.max() + radius + 1)

        y0 = max(0, y.min() - radius)
        y1 = min(unknown.shape[0], y.max() + radius + 1)

        region = unknown[y0:y1, x0:x1]

        return np.count_nonzero(region)

    def _classify_map(self, grid: np.ndarray):
        fin = np.isfinite(grid)
        unknown = (
            (grid < self.free_lower_threshold) & (grid > self.obstacle_upper_threshold)
        ) | ~fin
        free = fin & (grid >= self.free_lower_threshold)
        obstacle = fin & (grid <= self.obstacle_upper_threshold)

        return free, obstacle, unknown

    def detect_frontiers(self, free, unknown):
        height, width = free.shape
        unknown_neighbors = np.zeros((height, width), dtype=bool)

        for dx, dy in self._neighbors:
            shifted = np.zeros_like(unknown)
            x_start = max(0, -dx)
            x_end = min(width, width - dx)

            y_start = max(0, -dy)
            y_end = min(height, height - dy)

            shifted[y_start:y_end, x_start:x_end] = unknown[
                y_start + dy : y_end + dy, x_start + dx : x_end + dx
            ]

            unknown_neighbors |= shifted

        return free & unknown_neighbors

    def cluster_frontiers(self, frontier_mask: np.ndarray, unknown_mask: np.ndarray):
        height, width = frontier_mask.shape

        visited = np.zeros_like(frontier_mask, dtype=bool)

        clusters = []

        for py, px in zip(*np.where(frontier_mask)):
            if visited[py, px]:
                continue

            queue = deque([(px, py)])
            visited[py, px] = True

            cells = []

            while queue:
                x, y = queue.popleft()
                cells.append((x, y))

                for dx, dy in self._neighbors:
                    nx = x + dx
                    ny = y + dy

                    if not (0 <= nx < width and 0 <= ny < height):
                        continue

                    if visited[ny, nx]:
                        continue

                    if not frontier_mask[ny, nx]:
                        continue

                    visited[ny, nx] = True
                    queue.append((nx, ny))

            unknown_cells = set()
            for x, y in cells:
                for dx, dy in self._neighbors:
                    nx = x + dx
                    ny = y + dy

                    if 0 <= nx < width and 0 <= ny < height and unknown_mask[ny, nx]:
                        unknown_cells.add((nx, ny))

            if not unknown_cells:
                continue

            if len(cells) < self.min_cluster_size:
                continue

            cells = np.asarray(cells, dtype=np.int32)
            centroid = tuple(cells.mean(axis=0))
            unknown_centroid = tuple(np.asarray(list(unknown_cells)).mean(axis=0))

            clusters.append(
                FrontierCluster(
                    cells=cells,
                    centroid=centroid,
                    unknown_centroid=unknown_centroid,
                    size=len(cells),
                )
            )

        clusters = [
            c
            for c in clusters
            if c.size > self.min_frontier_size
            and self.local_unknown_gain(
                unknown_mask, c.cells, self.unknown_search_radius
            )
            > c.size * self.information_lookup_coefficient
        ]

        return clusters

    def detect(self, grid: np.ndarray):
        free, _, unknown = self._classify_map(grid)
        frontier_mask = self.detect_frontiers(free, unknown)
        return self.cluster_frontiers(frontier_mask, unknown)
