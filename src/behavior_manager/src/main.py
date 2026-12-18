from .source.candidate_generator import CandidateGenerator, ExplorationCandidate
from miniros import AsyncROSClient, datatypes, naming, aparsedata, get_logger
from .source.state_machine import BehaviorStateMachine, BehaviorState
from miniros_arm_controller import GRAB_STATE_ANON, PLACE_STATE_ANON
from miniros_detector.source.datatypes import ObjectDatatype
from .source.frontier_detector import FrontierDetector
from scipy.ndimage import distance_transform_edt
from miniros_configurator import get_config
from .source.explorer import Explorer
from miniros_path_planner import (
    GOAL_ANON,
    GOAL_REPLY_ANON,
    GoalStateEnumDatatype,
    GoalStateEnum,
)
from miniros_arm_controller.source.datatypes import (
    GrabStateEnumDatatype,
    PlaceStateEnumDatatype,
    PlaceStateEnum,
    GrabStateEnum,
)
from miniros_detector import (
    CLIENT_NAME as DETECTOR_CLIENT,
    OBJECTS_TOPIC,
    TARGETS_TOPIC,
)
import numpy as np
from . import *
import asyncio
import math
import time


# this client should implement this:
# - automatic exploration and goal management
# - planning object grasp and release
class BehaviorManagerClient(AsyncROSClient):
    def __init__(self, ip="localhost", port=3000):
        super().__init__(CLIENT_NAME, ip, port)

        self._current_goal = None
        self._sm = BehaviorStateMachine()

        self._objects = {}
        self._targets = {}

        self._object_pos_map = {}
        self._target_pos_map = {}

        # config
        self.robot_radius = get_config("robot_radius")
        self._obstacle_upper_threshold = get_config("obstacle_upper_threshold")
        self._free_lower_threshold = get_config("free_lower_threshold")

        exp = get_config("behavior_manager.exploration")
        self._weight_distance = exp["weight_distance"]
        self._weight_information = exp["weight_information"]
        self._weight_risk = exp["weight_risk"]

        # slam
        self._map = {
            "grid": None,
            "width": 0,
            "height": 0,
            "offset_x": 0,
            "offset_y": 0,
            "resolution": 1,
            "obstacle_distance_map": None,
            # "grad_x": None,
            # "grad_y": None,
        }
        self._map_changed = False
        self._pose = (0, 0, 0)

        # exploration
        self._explorer = Explorer()
        self._candidate_gen = CandidateGenerator(
            robot_radius=self.robot_radius,
        )
        self._frontier_detector = FrontierDetector(
            free_lower_threshold=self._free_lower_threshold,
            obstacle_upper_threshold=self._obstacle_upper_threshold,
            min_cluster_size=5,
            connectivity=8,
        )

        self.needs_update = True

        self.add_topic_handler(
            self.objects_handler,
            DETECTOR_CLIENT,
            OBJECTS_TOPIC,
        )
        self.add_topic_handler(
            self.targets_handler,
            DETECTOR_CLIENT,
            TARGETS_TOPIC,
        )

        self.add_topic_handler(
            self.pose_handler,
            naming.Node.SLAM,
            naming.Topic.SLAM_POSE,
        )
        self.add_topic_handler(
            self.occupancy_grid_handler,
            naming.Node.SLAM,
            naming.Topic.SLAM_OCCUPANCY_GRID,
        )

        self.add_anon_handler(
            self.on_grab_state,
            GRAB_STATE_ANON,
        )
        self.add_anon_handler(
            self.on_place_state,
            PLACE_STATE_ANON,
        )

        self.add_anon_handler(
            self.on_goal_reply,
            GOAL_REPLY_ANON,
        )
        
        self.add_anon_handler(
            self.on_behavior_state,
            BEHAVIOR_STATE_ANON,
        )

        self.logger = get_logger(CLIENT_NAME)

    def _world_to_pixel(self, wx: float, wy: float, resolution, of_x, of_y):
        px = math.floor(wx / resolution + of_x)
        py = math.floor(wy / resolution + of_y)

        return px, py

    def find_exploration_candidates(self):
        grid = self._map["grid"]
        distance_map = self._map["obstacle_distance_map"]

        if grid is None or distance_map is None:
            return []

        clusters = self._frontier_detector.detect(grid)
        candidates = self._candidate_gen.generate(
            clusters=clusters,
            obstacle_distance_map=distance_map,
            resolution=self._map["resolution"],
            offset_x=self._map["offset_x"],
            offset_y=self._map["offset_y"],
        )

        return candidates

    def select_exploration_goal(
        self,
        candidates,
        pose,
        robot_radius,
        safety_margin=0.05,
        risk_scale=0.3,
    ):
        if not candidates:
            return None

        rx, ry, _ = pose

        min_clearance = robot_radius + safety_margin

        # Discard unsafe candidates.
        candidates = [c for c in candidates if c.clearance >= min_clearance]

        if not candidates:
            return None

        distances = np.array([math.hypot(c.x - rx, c.y - ry) for c in candidates])

        # Number of frontier cells.
        gains = np.array([len(c.cluster) for c in candidates], dtype=float)

        clearances = np.array([c.clearance for c in candidates])

        # Normalize distance.
        max_distance = max(float(distances.max()), 1e-6)
        D = distances / max_distance

        # Normalize information gain.
        max_gain = max(float(gains.max()), 1.0)
        I = np.log1p(gains) / np.log1p(max_gain)

        # Clearance-dependent risk.
        R = np.exp(-(clearances - min_clearance) / risk_scale)

        # Candidate cost.
        costs = (
            self._weight_distance * D
            - self._weight_information * I
            + self._weight_risk * R
        )

        return candidates[int(np.argmin(costs))]

    async def go_to(self, x: float, y: float):
        """
        Commands planner to go to specified position
        """

        await self.anon(
            naming.Node.PATH_PLANNER,
            GOAL_ANON,
            datatypes.Goal2D.encode(
                datatypes.Goal2D(x=x, y=y),
            ),
        )

    # handlers for "detector"
    @aparsedata(ObjectDatatype)
    async def objects_handler(self, obj):
        self._objects[obj.index] = obj

        # TODO: when arrives, combine object's transform relative to robot with
        # the current robot's position to retrieve object's position in the world
        # save to self._object_pos_map

    @aparsedata(ObjectDatatype)
    async def targets_handler(self, obj):
        self._targets[obj.index] = obj

        # TODO: when arrives, combine target's transform relative to robot with
        # the current robot's position to retrieve targets's position in the world
        # save to self._target_pos_map

    # "slam" pose handlers
    @aparsedata(datatypes.TimedPose3DoF)
    async def pose_handler(self, pose):
        self._pose = (pose.x, pose.y, pose.theta)

    @aparsedata(datatypes.OccupancyGrid)
    async def occupancy_grid_handler(self, map):
        grid = map.grid
        finite = np.isfinite(grid)

        obstacles = finite & (grid <= self._obstacle_upper_threshold)

        euc = distance_transform_edt(~obstacles).astype(np.float32)
        euc *= map.resolution

        # # obstacle gradient
        # gau = gaussian_filter(euc, sigma=1.0)
        # gy, gx = np.gradient(gau, map.resolution)

        # single atomic swap
        self._map = {
            "grid": map.grid,
            "width": map.width,
            "height": map.height,
            "offset_x": map.offset_x_px,
            "offset_y": map.offset_y_px,
            "resolution": map.resolution,
            "obstacle_distance_map": euc,
            # "grad_x": gx,
            # "grad_y": gy
        }
        self._map_changed = True

    # anon handlers for "arm_controller"
    @aparsedata(GrabStateEnumDatatype)
    async def on_grab_state(self, state: GrabStateEnum, from_node):
        self.logger.debug(state)

    @aparsedata(PlaceStateEnumDatatype)
    async def on_place_state(self, state: PlaceStateEnum, from_node):
        self.logger.debug(state)

    # anon handler for "path_planner"
    @aparsedata(GoalStateEnumDatatype)
    async def on_goal_reply(self, reply: GoalStateEnum, from_node):
        if reply is GoalStateEnum.FAIL:
            self.needs_update = True

        elif reply is GoalStateEnum.GOAL_REACHED:
            self.needs_update = True

        elif reply is GoalStateEnum.BUILT:
            self.needs_update = False

        elif reply is GoalStateEnum.SUCCESS:
            self.logger.debug("successfully set the goal")

    @aparsedata(BehaviorStateEnumDatatype)
    async def on_behavior_state(self, state: BehaviorState, _):
        self._sm.state = state


async def main():
    client = BehaviorManagerClient()

    is_running = asyncio.Event()
    is_running.set()

    current_goal = None

    async def run():
        nonlocal current_goal

        await client.wait()

        last_update = time.monotonic()

        while is_running.is_set():
            await asyncio.sleep(0.1)
            state = client._sm.state

            if state == BehaviorState.IDLE:
                if current_goal != None:
                    current_goal = None
                    await client.go_to(*client._pose[:2])

                await asyncio.sleep(1)

            elif state == BehaviorState.EXPLORING:
                if not client._map_changed:
                    continue

                if time.monotonic() - last_update < 10.0 or not client.needs_update:
                    continue

                last_update = time.monotonic()
                client._map_changed = False

                candidates = client.find_exploration_candidates()
                goal = client.select_exploration_goal(
                    candidates, client._pose, client.robot_radius
                )

                if goal is None:
                    continue

                current_goal = goal

                await client.go_to(current_goal.x, current_goal.y)
                await asyncio.sleep(0.5)

            elif state == BehaviorState.COMPLETING_TASK:
                pass

    run_task = asyncio.create_task(run())
    client_run_task = asyncio.create_task(client.run())

    await asyncio.gather(run_task, client_run_task)


if __name__ == "__main__":
    asyncio.run(main())
