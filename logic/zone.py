from enum import Enum, auto
from typing import Optional

class ZoneType(Enum):
    START = auto()
    NORMAL = auto()
    RESTRICTED = auto()
    PRIORITY = auto()
    BLOCKED = auto()
    END = auto()


class Zone:
    def __init__(
                 self,
                 name: str, x_coord: int, y_coord: int,
                 zone_type: Optional[ZoneType] = ZoneType.NORMAL,
                 color: Optional[str] = None,
                 max_drones: Optional[int] = 1
                 ) -> None:
        self.name = name
        self.x_coord = x_coord
        self.y_coord = y_coord
        self.type = zone_type
        self.color = color
        if self.type == ZoneType.START or self.type == ZoneType.END:
            self.max_drones = 10000
        else:
            self.max_drones = max_drones

