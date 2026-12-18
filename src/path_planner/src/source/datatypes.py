from miniros import datatypes
from enum import Enum


class GoalStateEnum(Enum):
    SUCCESS = 0
    BUILT = 1
    FAIL = 3


GoalStateEnumDatatype = datatypes.EnumDatatype(GoalStateEnum)
