from enum import Enum


class IllegalStateError(Exception):
    pass


class BehaviorState(Enum):
    IDLE = 0
    EXPLORING = 1
    COMPLETING_TASK = 2


class BehaviorStateMachine:
    def __init__(self) -> None:
        self._state = BehaviorState

    @property
    def state(self):
        return self._state

    @state.setter
    def state(self, val):
        if val != BehaviorState.IDLE and self._state != BehaviorState.IDLE:
            raise IllegalStateError(f"can only go to state {val} from IDLE")

        self._state = val
