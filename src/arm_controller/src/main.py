from miniros_detector import CLIENT_NAME as DETECTOR_NODE
from miniros_detector import OBJECTS_TOPIC, TARGETS_TOPIC
from miniros import AsyncROSClient, datatypes, aparsedata
from .source.state_machine import ArmStateMachine
from miniros_detector import ObjectDatatype
from . import *
import asyncio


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

    @aparsedata(ObjectDatatype)
    async def handle_detector_object(self, object):
        self.objects[object.index] = object

    @aparsedata(ObjectDatatype)
    async def handle_detector_target(self, target):
        self.targets[target.index] = target

    @aparsedata(datatypes.Int)
    async def on_grab(self, data: int): ...

    @aparsedata(datatypes.Int)
    async def on_place(self, data: int): ...
