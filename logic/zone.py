from enum import Enum, auto
from typing import Optional

class ZoneType(Enum):
    NORMAL = auto()
    RESTRICTED = auto()
    PRIORITY = auto()
    BLOCKED = auto()


class Zone:
    def __init__(
                 self,
                 is_start: bool,
                 is_end: bool,
                 name: str, x_coord: int, y_coord: int,
                 zone_type: Optional[ZoneType] = ZoneType.NORMAL,
                 color: Optional[str] = None,
                 max_drones: Optional[int] = 1
                 ) -> None:
        self.is_start = is_start
        self.is_end = is_end
        self.name = name
        self.x_coord = x_coord
        self.y_coord = y_coord
        self.type = zone_type
        self.color = color
        self.max_drones = max_drones

