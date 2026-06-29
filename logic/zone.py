"""Zone model for the Fly-In drone routing simulation."""

from enum import Enum
from typing import Optional


class ZoneType(Enum):
    """Possible types for a map zone."""

    NORMAL = "normal"
    BLOCKED = "blocked"
    RESTRICTED = "restricted"
    PRIORITY = "priority"
    START = "start"
    END = "end"

    @property
    def movement_cost(self) -> int:
        """Return the turn cost to enter this zone type."""
        if self == ZoneType.RESTRICTED:
            return 2
        if self == ZoneType.BLOCKED:
            raise ValueError("Blocked zones cannot be entered")
        return 1


class Zone:
    """Represents a node in the drone routing network.

    Attributes:
        name: Unique zone identifier.
        x_coord: Integer X coordinate for rendering.
        y_coord: Integer Y coordinate for rendering.
        zone_type: The type of zone (normal, restricted, priority, blocked).
        color: Optional display colour string.
        max_drones: Maximum concurrent drones allowed (unlimited for start/end).
    """

    def __init__(
        self,
        name: str,
        x_coord: int,
        y_coord: int,
        zone_type: Optional[ZoneType] = ZoneType.NORMAL,
        color: Optional[str] = None,
        max_drones: Optional[int] = 1,
    ) -> None:
        """Initialise a Zone.

        Args:
            name: Unique zone name (no dashes or spaces).
            x_coord: Integer X coordinate.
            y_coord: Integer Y coordinate.
            zone_type: ZoneType enum value; defaults to NORMAL.
            color: Optional colour string for rendering.
            max_drones: Max simultaneous drones; ignored for START/END zones.
        """
        self.name = name
        self.x_coord = x_coord
        self.y_coord = y_coord
        self.zone_type: ZoneType = zone_type if zone_type is not None else ZoneType.NORMAL
        self.color: Optional[str] = color

        # START and END zones have unlimited capacity per the subject rules.
        if self.zone_type in (ZoneType.START, ZoneType.END):
            self.max_drones: int = 10_000
        else:
            self.max_drones = max_drones if max_drones is not None else 1

        # Runtime occupancy counter (reset at simulation start).
        self.current_drones: int = 0

    # ------------------------------------------------------------------
    # Capacity helpers
    # ------------------------------------------------------------------

    @property
    def has_capacity(self) -> bool:
        """Return True when the zone can accept at least one more drone."""
        return self.current_drones < self.max_drones

    @property
    def available_slots(self) -> int:
        """Return the number of free drone slots in this zone."""
        return max(0, self.max_drones - self.current_drones)

    # ------------------------------------------------------------------
    # Convenience
    # ------------------------------------------------------------------

    @property
    def movement_cost(self) -> int:
        """Turn cost to enter this zone."""
        return self.zone_type.movement_cost

    def __repr__(self) -> str:
        """Return a developer-friendly string representation."""
        return (
            f"Zone(name={self.name!r}, type={self.zone_type.value}, "
            f"occupancy={self.current_drones}/{self.max_drones})"
        )
