from miniros import get_logger
from enum import Enum


class IllegalStateError(RuntimeError):
    pass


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


ERROR_STATES = {
    ArmState.UNREACHABLE,
    ArmState.OBJECT_LOST,
    ArmState.GRASP_FAILED,
    ArmState.MOTION_FAILED,
}

TRANSITIONS = {
    ArmState.IDLE: {
        ArmState.PLAN_GRASP,
    },
    ArmState.PLAN_GRASP: {
        ArmState.MOVE_TO_PREGRASP,
    },
    ArmState.MOVE_TO_PREGRASP: {
        ArmState.APPROACH,
        ArmState.PLAN_GRASP,
    },
    ArmState.APPROACH: {
        ArmState.GRASP,
        ArmState.MOVE_TO_PREGRASP,
        ArmState.PLAN_GRASP,
    },
    ArmState.GRASP: {
        ArmState.LIFT,
    },
    ArmState.LIFT: {
        ArmState.COMPLETE_GRASP,
    },
    ArmState.COMPLETE_GRASP: {
        ArmState.OBJECT_GRABBED,
    },
    ArmState.OBJECT_GRABBED: {
        ArmState.PLAN_RELEASE,
    },
    ArmState.PLAN_RELEASE: {
        ArmState.MOVE_TO_RELEASE,
    },
    ArmState.MOVE_TO_RELEASE: {
        ArmState.RELEASE,
        ArmState.PLAN_RELEASE,
    },
    ArmState.RELEASE: {
        ArmState.MOVE_TO_IDLE,
    },
    ArmState.MOVE_TO_IDLE: {
        ArmState.IDLE,
    },
}


class ArmStateMachine:
    def __init__(self, history_limit: int = 1000):
        self._state = ArmState.IDLE
        self._history = []
        self._limit = history_limit
        self._logger = get_logger("arm_controller/state_machine")

    def _illegal(self, a, b):
        self._logger.error(f"raising illegal state transition: {a} -> {b}")
        raise IllegalStateError(f"can not go from {a} to {b}")

    def reset_emergency(self):
        self._logger.debug(f"resetting emergency")

        if self._state != ArmState.EMERGENCY_STOP:
            self._logger.error(f"emergency is not set")
            raise ValueError(f"Current state is not {ArmState.EMERGENCY_STOP}")

        self._state = ArmState.IDLE

    @property
    def state(self):
        return self._state

    @state.setter
    def state(self, new_state):
        prev_state = self._state

        if new_state == prev_state:
            return

        if prev_state == ArmState.EMERGENCY_STOP:
            self._logger.debug(f"refused to change state: emergency is active")
            raise IllegalStateError("Emergency stop is active")

        self._history.append(new_state)
        if len(self._history) > self._limit:
            self._history.pop(0)

        if new_state == ArmState.EMERGENCY_STOP:
            self._logger.error(f"set emergency state")
            self._state = new_state
            return

        if new_state in ERROR_STATES:
            self._logger.error(f"set error state: {new_state}")
            self._state = new_state
            return

        if new_state not in TRANSITIONS.get(prev_state, set()):
            self._illegal(prev_state, new_state)

        self._logger.debug(f"changed state to {new_state}")
        self._state = new_state
