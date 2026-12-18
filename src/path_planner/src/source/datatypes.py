from miniros import datatypes
from enum import Enum


class GoalStateEnum(Enum):
    SUCCESS = 0
    BUILT = 1
    GOAL_REACHED = 2
    FAIL = 3


GoalStateEnumDatatype = datatypes.EnumDatatype(GoalStateEnum)
