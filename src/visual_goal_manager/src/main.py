import json
import base64, io
import numpy as np
from PIL import Image

import asyncio
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
import uvicorn

from miniros import AsyncROSClient, datatypes, naming, aparsedata
from miniros_behavior_manager import (
    BehaviorStateEnumDatatype,
    BehaviorState,
    BEHAVIOR_STATE_ANON,
    CLIENT_NAME as BEHAVIOR_MANAGER,
)
from miniros.util.datatypes import (
    OccupancyGrid,
    CmdVel3DoF,
    TimedPose3DoF,
    TimedOdometry3DoF,
)
from miniros_configurator import get_config

import importlib.resources

app = FastAPI()


class GoalManagerClient(AsyncROSClient):

    def __init__(self, ip="localhost", port=3000):
        super().__init__(naming.Node.GOAL_MANAGER, ip, port)

        self.latest_map = None
        self.saved_pose = None
        self.latest_pose = None
        self.latest_path = None
        self.latest_cmdvel = None
        self.latest_odometry_pose = None
        self.latest_slam_pose = None
        self.latest_saves = None

        self.web_clients: set[WebSocket] = set()

        self._obstacle_upper_threshold = get_config("obstacle_upper_threshold")
        self._free_lower_threshold = get_config("free_lower_threshold")

        # topics
        self.add_topic_handler(
            self.cmdvel_handler,
            naming.Node.MOTION_CONTROLLER,
            naming.Topic.MC_CMDVEL,
        )

        self.add_topic_handler(
            self.occupancy_grid_handler,
            naming.Node.SLAM,
            naming.Topic.SLAM_OCCUPANCY_GRID,
        )

        self.add_topic_handler(
            self.pose_handler,
            naming.Node.SLAM,
            naming.Topic.SLAM_POSE,
        )

        self.add_topic_handler(
            self.odometry_handler,
            naming.Node.MOTOR_CONTROLLER,
            naming.Topic.O_POSE,
        )

        self.add_topic_handler(
            self.path_handler,
            naming.Node.PATH_PLANNER,
            naming.Topic.PP_PATH,
        )

        # anon
        self.add_anon_handler(
            self.saves_handler,
            "saves",
        )

    # ------------------------------------------------------------------
    # Mode handling (EXPLORE / IDLE / DO TASK)
    # ------------------------------------------------------------------

    async def handle_mode(self, mode: str):
        """Handle a mode change requested from the web UI.

        :param mode: "explore", "idle" or "task"
        """

        state = None
        if mode == "explore":
            state = BehaviorState.EXPLORING

        elif mode == "idle":
            state = BehaviorState.IDLE

        elif mode == "task":
            state = BehaviorState.COMPLETING_TASK

        if state is None:
            print("unknown mode:", mode)
            return

        await self.anon(
            BEHAVIOR_MANAGER,
            BEHAVIOR_STATE_ANON,
            BehaviorStateEnumDatatype.encode(state),
        )

    # ------------------------------------------------------------------
    # ROS topic handlers
    # ------------------------------------------------------------------

    @aparsedata(CmdVel3DoF)
    async def cmdvel_handler(self, data):
        self.latest_cmdvel = {
            "linear": float(data.tangent),
            "angular": float(data.angular),
        }
        await self.broadcast({"type": "cmdvel", "cmdvel": self.latest_cmdvel})

    @aparsedata(OccupancyGrid)
    async def occupancy_grid_handler(self, data):
        self.latest_map = data
        await self.broadcast_map(data)

    @aparsedata(TimedPose3DoF)
    async def pose_handler(self, data):
        self.saved_pose = self.latest_odometry_pose
        self.latest_slam_pose = {
            "x": data.x,
            "y": data.y,
            "heading": data.theta,
        }

        await self.broadcast({"type": "slam_pose", "pose": self.latest_slam_pose})

    @aparsedata(TimedOdometry3DoF)
    async def odometry_handler(self, data):
        self.latest_odometry_pose = {
            "x": float(data.x),
            "y": float(data.y),
            "heading": float(data.theta),
        }

        if self.latest_slam_pose is not None and self.saved_pose is not None:
            self.latest_pose = {
                "x": self.latest_slam_pose["x"]
                + (self.latest_odometry_pose["x"] - self.saved_pose["x"]),
                "y": self.latest_slam_pose["y"]
                + (self.latest_odometry_pose["y"] - self.saved_pose["y"]),
                "heading": self.latest_slam_pose["heading"]
                + (self.latest_odometry_pose["heading"] - self.saved_pose["heading"]),
            }

        await self.broadcast({"type": "pose", "pose": self.latest_pose})

    @aparsedata(datatypes.NumpyArray)
    async def path_handler(self, path: np.ndarray):
        self.latest_path = [
            {"x": float(point[0]), "y": float(point[1])} for point in path
        ]

        await self.broadcast({"type": "path", "path": self.latest_path})

    @aparsedata(datatypes.String)
    async def saves_handler(self, data: str, from_node: str):
        try:
            saves = json.loads(data)

        except Exception as e:
            print(f"saves reply: {e}", flush=True)
            return

        self.latest_saves = saves
        await self.broadcast({"type": "saves", "saves": saves})

    async def trigger_saves_list(self):
        await self.anon(
            naming.Node.SLAM,
            "saves",
            b"saves",
        )

    async def trigger_save(self):
        await self.anon(
            naming.Node.SLAM,
            "save",
            b"!",
        )
        asyncio.create_task(self._refresh_saves_later(1.0))

    async def trigger_load(self, name: str):
        await self.anon(
            naming.Node.SLAM,
            "load",
            datatypes.String.encode(name),
            force_to_tcp=True,
        )

    async def _refresh_saves_later(self, delay: float):
        await asyncio.sleep(delay)
        await self.trigger_saves_list()

    def encode_map(self, data):
        grid = np.asarray(data.grid)

        width = int(data.width)
        height = int(data.height)

        image = np.full((height, width), 127, dtype=np.uint8)

        image[grid > self._free_lower_threshold] = 255
        image[grid <= self._obstacle_upper_threshold] = 0

        pil_image = Image.fromarray(image, mode="L")

        buffer = io.BytesIO()

        pil_image.save(buffer, format="PNG")

        encoded = base64.b64encode(buffer.getvalue()).decode("ascii")

        return {
            "image": encoded,
            "width": width,
            "height": height,
            # IMPORTANT:
            # These are PIXEL offsets of world (0, 0).
            "offset_x": float(data.offset_x_px),
            "offset_y": float(data.offset_y_px),
            "resolution": float(data.resolution),
        }

    async def broadcast_map(self, data):
        message = {"type": "map", "map": self.encode_map(data)}
        await self.broadcast(message)

    async def broadcast(self, message):
        if not self.web_clients:
            return

        disconnected = []

        for websocket in self.web_clients:
            try:
                await websocket.send_json(message)

            except Exception:
                disconnected.append(websocket)

        for websocket in disconnected:
            self.web_clients.discard(websocket)


client = GoalManagerClient()


@app.get("/")
async def index():
    return FileResponse(
        str(
            importlib.resources.files("miniros_visual_goal_manager").joinpath(
                "web/index.html"
            )
        )
    )


@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    await websocket.accept()

    client.web_clients.add(websocket)

    try:
        if client.latest_map is not None:
            await websocket.send_json(
                {"type": "map", "map": client.encode_map(client.latest_map)}
            )

        if client.latest_pose is not None:
            await websocket.send_json({"type": "pose", "pose": client.latest_pose})

        if client.latest_path is not None:
            await websocket.send_json({"type": "path", "path": client.latest_path})

        if client.latest_cmdvel is not None:
            await websocket.send_json(
                {"type": "cmdvel", "cmdvel": client.latest_cmdvel}
            )

        if client.latest_slam_pose is not None:
            await websocket.send_json(
                {"type": "slam_pose", "pose": client.latest_slam_pose}
            )

        if client.latest_saves is not None:
            await websocket.send_json({"type": "saves", "saves": client.latest_saves})

        while True:
            message = await websocket.receive_json()
            message_type = message.get("type")

            if message_type == "mode":
                mode = message.get("mode", "")
                await client.handle_mode(mode)

            elif message_type == "save":
                await client.trigger_save()

            elif message_type == "load":
                name = message.get("name", "")
                if name:
                    await client.trigger_load(name)

            elif message_type == "saves_list":
                await client.trigger_saves_list()

    except WebSocketDisconnect:
        pass

    except Exception as e:
        print("WebSocket error:", repr(e))

    finally:
        client.web_clients.discard(websocket)


async def ros_task():
    await client.run()


async def web_task():
    host = get_config("web.host")
    port = get_config("web.port")

    config = uvicorn.Config(app, host=host, port=port)
    server = uvicorn.Server(config)

    await server.serve()


async def main():
    async def _job():
        await client.wait()

    await asyncio.gather(ros_task(), web_task(), _job())


if __name__ == "__main__":
    asyncio.run(main())
