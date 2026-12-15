from .source.state_machine import ArmStateMachine, ArmState, IllegalStateError
from miniros_detector import CLIENT_NAME as DETECTOR_NODE
from miniros_detector import OBJECTS_TOPIC, TARGETS_TOPIC
from miniros import AsyncROSClient, datatypes, aparsedata
from scipy.spatial.transform import Rotation
from miniros_configurator import get_config
from miniros_detector import ObjectDatatype
from .source.vserial import ArduinoSerial
from miniros import get_logger
import numpy as np
from . import *
import asyncio


def object_to_transform(obj):
    rot_mat = Rotation.from_euler("xyz", [obj.roll, obj.pitch, obj.yaw]).as_matrix()
    transform = np.eye(4)

    transform[:3, :3] = rot_mat
    transform[:3, 3] = [obj.x, obj.y, obj.z]

    return transform


def make_transform(translation, rotation):
    """Create a 4x4 homogeneous transformation matrix"""

    R = np.asarray(rotation, dtype=np.float64).reshape(3, 3)

    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(translation, dtype=np.float64)

    return T


def invert_transform(T):
    """Invert a rigid-body transformation"""

    R = T[:3, :3]
    t = T[:3, 3]

    result = np.eye(4, dtype=np.float64)
    result[:3, :3] = R.T
    result[:3, 3] = -R.T @ t

    return result


class ArmControllerClient(AsyncROSClient):
    def __init__(self, ip="localhost", port=3000):
        super().__init__(CLIENT_NAME, ip, port)

        self.add_topic_handler(
            self.handle_detector_object,
            DETECTOR_NODE,
            OBJECTS_TOPIC,
        )

        self.add_topic_handler(
            self.handle_detector_target,
            DETECTOR_NODE,
            TARGETS_TOPIC,
        )

        self.objects = {}
        self.targets = {}

        self._sm = ArmStateMachine()

        self._grab_id = None
        self._place_id = None
        
        self._logger = get_logger("arm_controller")

    def set_state(self, new: ArmState) -> bool:
        try:
            self._sm.state = new
            self._logger.debug(f"successfully set state to {new}")
            return True

        except IllegalStateError as e:
            self._logger.exception("failed to set state to {}:\n{}", new, e)
            return False

    def get_state(self):
        return self._sm.state

    @aparsedata(ObjectDatatype)
    async def handle_detector_object(self, object):
        self._logger.debug("got object from detector")
        
        self.objects[object.index] = {
            "dim": np.asarray([object.size.x, object.size.y, object.size.z]),
            "pose": [object.pose.x, object.pose.y, object.pose.z],
            "rotation": [object.pose.roll, object.pose.pitch, object.pose.yaw],
            "transform": object_to_transform(object.pose),
            "timestamp": object.timestamp,
        }

    @aparsedata(ObjectDatatype)
    async def handle_detector_target(self, object):
        self._logger.debug("got target from detector")
        
        self.targets[object.index] = {
            "dim": np.asarray([object.size.x, object.size.y, object.size.z]),
            "pose": [object.pose.x, object.pose.y, object.pose.z],
            "rotation": [object.pose.roll, object.pose.pitch, object.pose.yaw],
            "transform": object_to_transform(object.pose),
            "timestamp": object.timestamp,
        }

    @aparsedata(datatypes.Int)
    async def on_grab(self, data: int, from_node: str):
        self._logger.debug(f"got grab request from '{from_node}': {data}")
        
        if self._grab_id is None and self.set_state(ArmState.PLAN_GRASP):
            self._grab_id = data

            self._logger.debug("grab accepted")

            await self.anon(
                from_node,
                "grab_state",
                GrabStateEnumDatatype.encode(GrabStateEnum.ACCEPTED),
            )

        self._logger.debug("grab busy")

        await self.anon(
            from_node,
            "grab_state",
            GrabStateEnumDatatype.encode(GrabStateEnum.BUSY),
        )

    @aparsedata(datatypes.Int)
    async def on_place(self, data: int, from_node: str):
        self._logger.info(f"got place request from '{from_node}': {data}")
        
        if (
            self._place_id is None
            and self._grab_id is not None
            and self.set_state(ArmState.PLAN_RELEASE)
        ):
            self._place_id = data

            self._logger.debug("place accepted")

            await self.anon(
                from_node,
                "place_state",
                PlaceStateEnumDatatype.encode(PlaceStateEnum.ACCEPTED),
            )

        elif self._grab_id is None:
            self._logger.debug("place empty")
            
            await self.anon(
                from_node,
                "place_state",
                PlaceStateEnumDatatype.encode(PlaceStateEnum.EMPTY),
            )

        self._logger.debug("place busy")

        await self.anon(
            from_node,
            "place_state",
            PlaceStateEnumDatatype.encode(PlaceStateEnum.BUSY),
        )


# TODO: b = 2a * sin(phi / 2) - формула расстояния между двумя сторонами клешни по углу


async def main():
    port = get_config("arm_controller.serial.port")
    baudrate = get_config("arm_controller.serial.baudrate", 115200)

    client = ArmControllerClient()
    serial = ArduinoSerial(port, baudrate)

    is_running = asyncio.Event()
    is_running.set()

    answer_lock = asyncio.Event()
    answer_is_error = False
    answer_data = None

    await serial.ping()

    loop_logger = get_logger("arm_controller/loop")
    async def wait_answer(timeout: float | None = None, kw: str | None = None):
        loop_logger.debug(f"waiting answer timeout={timeout} kw={kw}")
        
        if timeout is None:
            await answer_lock.wait()
            answer_lock.clear()
        
            if answer_is_error or kw is None:
                return answer_is_error, answer_data
            
            else:
                if len(answer_data) < 1 or answer_data[0] != kw:
                    loop_logger.debug(f"retrying: kw not matched (answer={answer_data[0]} & kw={kw})")
                    return await wait_answer(timeout, kw)
                
                else:
                    return answer_is_error, answer_data

        else:
            try:
                await asyncio.wait_for(answer_lock.wait(), timeout=timeout)
            except TimeoutError:
                return True, ["TIMEOUT"]
            answer_lock.clear()
            
            if answer_is_error or kw is None:
                return answer_is_error, answer_data
            
            else:
                if len(answer_data) < 1 or answer_data[0] != kw:
                    loop_logger.debug(f"retrying: kw not matched (answer={answer_data[0]} & kw={kw})")
                    return await wait_answer(timeout, kw)
                
                else:
                    return answer_is_error, answer_data

    async def monitor_serial():
        nonlocal answer_is_error, answer_data

        async for message in serial.iter_messages():
            parts = message.split(",")

            answer_is_error = parts[0] != "OK"
            answer_data = parts[1:]
            answer_lock.set()
            
            loop_logger.debug(f"got response err={answer_is_error} data={answer_data}")

    async def run():
        await client.wait()

        T_robot_arm = get_config("T.robot_arm")
        T_robot_arm = make_transform(
            T_robot_arm["t"],
            T_robot_arm["R"],
        )
        T_arm_robot = invert_transform(T_robot_arm)

        grasp_state = {
            "grasp_pos": None,
            "pregrasp_pos": None,
            "transform": None,
        }

        while is_running.is_set():
            await asyncio.sleep(0.1)

            state = client.get_state()

            if state == ArmState.IDLE:
                continue

            elif state == ArmState.PLAN_GRASP:
                grab_id = client._grab_id
                object = client.objects.get(grab_id)

                if object is None:
                    client.set_state(ArmState.GRASP_FAILED)
                    continue

                T_robot_body = object.transform
                T_arm_body = T_arm_robot @ T_robot_body

                R_arm_body = T_arm_body[:3, :3]
                approach = np.array([0.0, 0.0, 0.0])
                half_extent = 0.5 * np.sum(
                    object["dim"] * np.abs(R_arm_body.T @ approach)
                )
                clearance = 0.05
                
                position = T_arm_body[:3, 3]

                # put the gripper above the object at exactly 1 object's height
                grasp_state["pregrasp_pos"] = position + approach * (half_extent + clearance)
                grasp_state["grasp_pos"] = position
                grasp_state["transform"] = T_arm_body

                # check availability
                await serial.ik(*grasp_state["pregrasp_pos"])
                is_err, ret = await wait_answer(3.0)

                # TODO: check error
                if is_err:
                    client.set_state(ArmState.UNREACHABLE)
                    continue

                await serial.ik(*grasp_state["grasp_pos"])
                is_err, ret = await wait_answer(3.0)

                # TODO: check error
                if is_err:
                    client.set_state(ArmState.UNREACHABLE)
                    continue

                client.set_state(ArmState.MOVE_TO_PREGRASP)

            elif state == ArmState.MOVE_TO_PREGRASP:
                await serial.grip(True)
                is_err, ret = await wait_answer(3.0, "GRIP")

                if is_err:
                    client.set_state(ArmState.MOTION_FAILED)
                    continue

                await serial.move(*grasp_state["pregrasp_pos"])
                is_err, ret = await wait_answer(10.0, "DONE")

                if is_err:
                    client.set_state(ArmState.MOTION_FAILED)
                    continue

                client.set_state(ArmState.APPROACH)

            elif state == ArmState.APPROACH:
                await serial.move(*grasp_state["grasp_pos"])
                is_err, ret = await wait_answer(10.0, "DONE")

                if is_err:
                    client.set_state(ArmState.MOTION_FAILED)
                    continue

                client.set_state(ArmState.GRASP)

            elif state == ArmState.GRASP:
                await serial.grip(False)
                is_err, ret = await wait_answer(3.0, "GRIP")

                if is_err:
                    client.set_state(ArmState.GRASP_FAILED)
                    continue

                client.set_state(ArmState.LIFT)

            elif state == ArmState.LIFT:
                await serial.move(*grasp_state["pregrasp_pos"])
                is_err, ret = await wait_answer(10.0, "DONE")

                if is_err:
                    client.set_state(ArmState.MOTION_FAILED)
                    continue

                client.set_state(ArmState.COMPLETE_GRASP)

            elif state == ArmState.COMPLETE_GRASP:
                grab_id = client._grab_id
                object = client.objects.get(grab_id)

                if object is None:
                    client.set_state(ArmState.GRASP_FAILED)
                    continue

                # TODO: check if object actually moved or not

                client.set_state(ArmState.OBJECT_GRABBED)

            # ArmState.OBJECT_GRABBED is just another IDLE state
            # but it is able to change to PLAN_RELEASE
            elif state == ArmState.OBJECT_GRABBED:
                continue

            elif state == ArmState.PLAN_RELEASE:
                # TODO: plan release and other things

    client_run_task = asyncio.create_task(client.run())
    loop_run_task = asyncio.create_task(run())
    monitor_task = asyncio.create_task(monitor_serial())

    await asyncio.gather(client_run_task, loop_run_task, monitor_task)

    await serial.close()


if __name__ == "__main__":
    asyncio.run(main())
