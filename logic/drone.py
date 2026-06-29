"""Drone model for the Fly-In drone routing simulation."""

from typing import List, Optional, Tuple

from .zone import Zone
from .connection import Connection


class DroneState:
    """Possible runtime states for a drone."""

    WAITING = "waiting"        # Drone is waiting in a zone (not moving this turn).
    MOVING = "moving"          # Drone is in standard (1-turn) transit.
    IN_TRANSIT = "in_transit"  # Drone is on a multi-turn restricted-zone transit.
    DELIVERED = "delivered"    # Drone has reached the end zone.


class Drone:
    """Represents a single drone in the simulation.

    Attributes:
        drone_id: Unique integer identifier.
        current_zone: Zone the drone currently occupies (or is departing from).
        path: Planned sequence of zones from current position to goal.
        state: Current DroneState string.
        transit_remaining: Turns left before completing a restricted-zone move.
        transit_connection: The connection being traversed during multi-turn transit.
        transit_destination: Destination zone of the ongoing restricted move.
    """

    def __init__(self, drone_id: int, start_zone: Zone) -> None:
        """Initialise a Drone at the start zone.

        Args:
            drone_id: Unique integer identifier (1-based).
            start_zone: The zone the drone begins in.
        """
        self.drone_id: int = drone_id
        self.current_zone: Zone = start_zone
        self.path: List[Zone] = []
        self.state: str = DroneState.WAITING

        # Multi-turn transit bookkeeping (restricted zones cost 2 turns).
        self.transit_remaining: int = 0
        self.transit_connection: Optional[Connection] = None
        self.transit_destination: Optional[Zone] = None

    # ------------------------------------------------------------------
    # Path management
    # ------------------------------------------------------------------

    def assign_path(self, path: List[Zone]) -> None:
        """Assign a planned route starting from the zone after current_zone.

        Args:
            path: Full path including the current zone as the first element.
        """
        # Strip the current zone; remaining entries are steps to take.
        if path and path[0] is self.current_zone:
            self.path = path[1:]
        else:
            self.path = list(path)

    @property
    def next_zone(self) -> Optional[Zone]:
        """Return the next planned zone, or None if the path is empty."""
        return self.path[0] if self.path else None

    # ------------------------------------------------------------------
    # State helpers
    # ------------------------------------------------------------------

    @property
    def label(self) -> str:
        """Return the canonical drone label used in simulation output (e.g. 'D1')."""
        return f"D{self.drone_id}"

    @property
    def is_delivered(self) -> bool:
        """Return True when the drone has reached the end zone."""
        return self.state == DroneState.DELIVERED

    @property
    def is_in_transit(self) -> bool:
        """Return True while traversing a multi-turn (restricted) connection."""
        return self.state == DroneState.IN_TRANSIT

    # ------------------------------------------------------------------
    # Simulation output helper
    # ------------------------------------------------------------------

    def movement_token(self, destination: Optional[str] = None) -> str:
        """Return the output token for this drone's movement this turn.

        Args:
            destination: Zone name or connection name to append. If None, uses
                         transit_connection name for in-transit drones.

        Returns:
            String such as 'D1-roof1' or 'D1-roof1-roof2' (connection token).
        """
        target = destination if destination is not None else (
            self.transit_connection.name if self.transit_connection else "?"
        )
        return f"{self.label}-{target}"

    def __repr__(self) -> str:
        """Return a developer-friendly string representation."""
        zone_name = self.current_zone.name
        return f"Drone(id={self.drone_id}, zone={zone_name!r}, state={self.state!r})"

    # ------------------------------------------------------------------
    # Type-safe position for renderer
    # ------------------------------------------------------------------

    def position(self) -> Tuple[int, int]:
        """Return the (x, y) coordinate of the drone's current zone."""
        return (self.current_zone.x_coord, self.current_zone.y_coord)
