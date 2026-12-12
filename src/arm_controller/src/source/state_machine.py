from enum import Enum


class ArmState(Enum):
    IDLE = 0

    # lift states
    PLAN_GRASP = 1
    MOVE_TO_PREGRASP = 2
    APPROACH = 3
    GRASP = 4
    LIFT = 5
    COMPLETE_GRASP = 6

    OBJECT_GRABBED = 7

    # release states
    PLAN_RELEASE = 8
    MOVE_TO_RELEASE = 9
    RELEASE = 10
    MOVE_TO_IDLE = 11

    # error states
    UNREACHABLE = 101
    OBJECT_LOST = 102
    GRASP_FAILED = 103
    MOTION_FAILED = 104
    EMERGENCY_STOP = 105


class ArmStateMachine:
    def __init__(self) -> None:
        pass
