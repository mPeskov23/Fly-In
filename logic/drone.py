from typing import Optional

class Drone:
    def __init__(
                 self,
                 id: int,
                 pos_x: int,
                 pos_y: int,
                 velocity: Optional[int] = 5
                 ) -> None:
        self.id = id
        self.pos_x = pos_x
        self.pos_y = pos_y
        self.velocity = velocity
