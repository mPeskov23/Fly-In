from .zone import Zone
from typing import Optional

class Connection:
    def __init__(
                 self,
                 zone_1: Zone,
                 zone_2: Zone,
                 max_drones: Optional[int] = 1
                 ) -> None:
        self.zone_1 = zone_1,
        self.zone_2 = zone_2,
        self.max_drones = max_drones
