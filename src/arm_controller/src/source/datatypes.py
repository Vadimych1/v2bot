from miniros import datatypes
from enum import Enum


class GrabStateEnum(Enum):
    ACCEPTED = 0
    BUSY = 1


class PlaceStateEnum(Enum):
    ACCEPTED = 0
    EMPTY = 1
    BUSY = 2


GrabStateEnumDatatype = datatypes.EnumDatatype(GrabStateEnum)
PlaceStateEnumDatatype = datatypes.EnumDatatype(PlaceStateEnum)
