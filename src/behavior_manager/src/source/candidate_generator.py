from .frontier_detector import FrontierCluster
from dataclasses import dataclass
import numpy as np
import math


@dataclass(slots=True)
class ExplorationCandidate:
    x: float
    y: float
    theta: float
    cluster_size: int
    cluster: np.ndarray
    clearance: float
    frontier_centroid: tuple[float, float]


class CandidateGenerator:
    def __init__(
        self,
        robot_radius: float,
        safety_margin: float = 0.05,
    ) -> None:
        self.robot_radius = robot_radius
        self.safety_margin = safety_margin

        self.min_clearance = robot_radius + safety_margin

    def generate(
        self,
        clusters: list[FrontierCluster],
        obstacle_distance_map: np.ndarray,
        resolution: float,
        offset_x: int,
        offset_y: int,
    ) -> list[ExplorationCandidate]:
        candidates = []

        if obstacle_distance_map is None:
            raise ValueError("obstacle distance map is required")

        for cluster in clusters:
            cells = cluster.cells

            px = cells[:, 0]
            py = cells[:, 1]
            clearances = obstacle_distance_map[py, px]

            valid = clearances >= self.min_clearance
            if not np.any(valid):
                continue

            valid_cells = cells[valid]
            valid_clearances = clearances[valid]

            best_idx = np.argmax(valid_clearances)
            best_px, best_py = valid_cells[best_idx]

            clearance = float(valid_clearances[best_idx])

            wx = (best_px + 0.5 - offset_x) * resolution
            wy = (best_py + 0.5 - offset_y) * resolution

            dx = cluster.unknown_centroid[0] - best_px
            dy = cluster.unknown_centroid[1] - best_py

            theta = math.atan2(dy, dx)

            candidates.append(
                ExplorationCandidate(
                    x=float(wx),
                    y=float(wy),
                    cluster=cells,
                    theta=float(theta),
                    cluster_size=cluster.size,
                    clearance=clearance,
                    frontier_centroid=cluster.centroid,
                )
            )

        return candidates
