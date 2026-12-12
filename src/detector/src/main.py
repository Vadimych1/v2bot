from miniros import AsyncROSClient, datatypes, naming, aparsedata
from miniros_configurator import get_config
import numpy as np
import cv2 as cv
from . import *
import asyncio
import queue
import time


def make_transform(translation, rotation):
    """Create a 4x4 homogeneous transformation matrix."""

    R, _ = cv.Rodrigues(np.asarray(rotation, dtype=np.float64).reshape(3, 1))

    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(translation, dtype=np.float64)

    return T


def invert_transform(T):
    """Invert a rigid-body transformation."""

    R = T[:3, :3]
    t = T[:3, 3]

    result = np.eye(4, dtype=np.float64)
    result[:3, :3] = R.T
    result[:3, 3] = -R.T @ t

    return result


def pose_to_transform(rvec, tvec):
    """Convert OpenCV rvec/tvec into a 4x4 transformation."""

    R, _ = cv.Rodrigues(rvec)

    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(tvec).reshape(3)

    return T


def transform_to_pose(T):
    """Convert a 4x4 transformation into position and rotation."""

    rvec, _ = cv.Rodrigues(T[:3, :3])

    return (T[:3, 3].copy(), rvec.reshape(3).copy())


def estimate_marker_pose(corners, marker_size, camera_matrix, dist_coeffs):
    """
    Estimate the pose of a single ArUco marker.

    Returns:
        T_camera_marker: 4x4 transformation matrix, or None.
        area: detected marker area in pixels.
    """

    half = marker_size / 2.0

    object_points = np.array(
        [[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]],
        dtype=np.float64,
    )

    image_points = np.asarray(corners, dtype=np.float64).reshape(4, 2)

    success, rvec, tvec = cv.solvePnP(
        object_points,
        image_points,
        camera_matrix,
        dist_coeffs,
        flags=cv.SOLVEPNP_IPPE_SQUARE,
    )

    if not success:
        return None, 0.0

    # Reject markers behind the camera.
    if tvec[2, 0] <= 0:
        return None, 0.0

    T = pose_to_transform(rvec, tvec)

    area = abs(cv.contourArea(image_points.astype(np.float32)))

    return T, area


class DetectorClient(AsyncROSClient):
    def __init__(self, ip="localhost", port=3000):
        super().__init__(CLIENT_NAME, ip, port)

        self.detection_queue = queue.Queue()

        self.add_topic_handler(
            self.camera_handler,
            naming.Node.CAMERA,
            naming.Topic.CAM_FRAME_RGB,
        )

        objects = get_config("detector.objects")
        targets = get_config("detector.targets")

        object_faces_transforms = get_config("detector.object_faces_transforms")
        target_faces_transforms = get_config("detector.target_faces_transforms")

        T_robot_camera = get_config("T.robot_camera")
        self._T_robot_camera = make_transform(
            T_robot_camera["t"],
            T_robot_camera["R"],
        )

        self._camera_matrix = np.asarray(
            get_config("camera.camera_matrix"), dtype=np.float64
        )
        self._dist_coeffs = np.asarray(
            get_config("camera.dist_coeffs"), dtype=np.float64
        )

        self._marker_size = get_config("detector.marker_size")
        self._markers = {}

        for obj in objects:
            for face_id, transform in zip(obj["faces"], object_faces_transforms):
                self._markers[face_id] = {
                    "type": "object",
                    "id": obj["id"],
                    "T_body_marker": make_transform(transform["t"], transform["R"]),
                }

        for tgt in targets:
            for face_id, transform in zip(tgt["faces"], target_faces_transforms):
                self._markers[face_id] = {
                    "type": "target",
                    "id": tgt["id"],
                    "T_body_marker": make_transform(transform["t"], transform["R"]),
                }

        dict_type = get_config("detector.dict_type", cv.aruco.DICT_4X4_50)
        dict_type = getattr(cv.aruco, dict_type)

        self._aruco_dict = cv.aruco.getPredefinedDictionary(dict_type)
        self._detector_params = cv.aruco.DetectorParameters()
        self._detector = cv.aruco.ArucoDetector(self._aruco_dict, self._detector_params)

    @aparsedata(datatypes.OpenCVImage)
    def camera_handler(self, frame: cv.Mat):
        gray = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)
        corners, ids, rejected = self._detector.detectMarkers(gray)

        if ids is None:
            return

        ids = ids.flatten()

        best_objects = {}
        best_targets = {}

        for marker_corners, marker_id in zip(corners, ids):
            marker_id = int(marker_id)
            marker_info = self._markers.get(marker_id, None)

            if marker_info is None:
                continue

            T_camera_marker, area = estimate_marker_pose(
                marker_corners,
                self._marker_size,
                self._camera_matrix,
                self._dist_coeffs,
            )

            if T_camera_marker is None:
                continue

            T_body_marker = marker_info["T_body_marker"]
            T_camera_body = T_camera_marker @ invert_transform(T_body_marker)
            T_robot_body = self._T_robot_camera @ T_camera_body

            position, rotation = transform_to_pose(T_robot_body)
            detection = {
                "id": marker_info["id"],
                "position": position,
                "rotation": rotation,
                "matrix": T_robot_body,
                "marker_id": marker_id,
                "area": area,
            }

            if marker_info["type"] == "object":
                previous = best_objects.get(marker_info["id"], None)

                # select marker with best area
                if previous is None or area > previous["area"]:
                    best_objects[marker_info["id"]] = detection

            elif marker_info["type"] == "target":
                previous = best_targets.get(marker_info["id"], None)

                if previous is None or area > previous["area"]:
                    best_targets[marker_info["id"]] = detection

        objects = list(best_objects.values())
        targets = list(best_targets.values())

        if objects or targets:
            self.detection_queue.put((objects, targets))


async def main():
    client = DetectorClient()

    is_running = asyncio.Event()
    is_running.set()

    object_size = get_config("detector.object_size")
    target_size = get_config("detector.target_size")

    async def run():
        await client.wait()

        objects_topic = await client.topic(OBJECTS_TOPIC, ObjectDatatype)
        targets_topic = await client.topic(TARGETS_TOPIC, ObjectDatatype)

        while is_running.is_set():
            objects, targets = await asyncio.to_thread(client.detection_queue.get(True))

            for obj in objects:
                wrap = ObjectDatatype(
                    pose=datatypes.Pose6DoF(
                        x=obj["position"][0],
                        y=obj["position"][1],
                        z=obj["position"][2],
                        roll=obj["rotation"][0],
                        pitch=obj["rotation"][1],
                        yaw=obj["rotation"][2],
                    ),
                    size=Vector3f(
                        x=object_size[0],
                        y=object_size[1],
                        z=object_size[2],
                    ),
                    index=obj["id"],
                    timestamp=time.monotonic(),
                )

                await objects_topic.post(wrap)

            for tgt in targets:
                wrap = ObjectDatatype(
                    pose=datatypes.Pose6DoF(
                        x=tgt["position"][0],
                        y=tgt["position"][1],
                        z=tgt["position"][2],
                        roll=tgt["rotation"][0],
                        pitch=tgt["rotation"][1],
                        yaw=tgt["rotation"][2],
                    ),
                    size=Vector3f(
                        x=target_size[0],
                        y=target_size[1],
                        z=target_size[2],
                    ),
                    index=tgt["id"],
                    timestamp=time.monotonic(),
                )

                await targets_topic.post(wrap)

    run_task = asyncio.create_task(run())
    client_run_task = asyncio.create_task(client.run())

    await asyncio.gather(run_task, client_run_task)


if __name__ == "__main__":
    asyncio.run(main())
