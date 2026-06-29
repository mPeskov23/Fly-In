"""Connection model for the Fly-In drone routing simulation."""

from typing import Optional
from .zone import Zone


class Connection:
    """Represents a bidirectional edge between two zones.

    Attributes:
        zone_a: First endpoint zone.
        zone_b: Second endpoint zone.
        max_drones: Maximum drones that may traverse this link simultaneously.
        current_drones: Runtime counter of drones currently on this connection.
    """

    def __init__(
        self,
        zone_a: Zone,
        zone_b: Zone,
        max_drones: Optional[int] = 1,
    ) -> None:
        """Initialise a Connection.

        Args:
            zone_a: First zone endpoint.
            zone_b: Second zone endpoint.
            max_drones: Capacity of the link (max_link_capacity); defaults to 1.
        """
        self.zone_a: Zone = zone_a
        self.zone_b: Zone = zone_b
        self.max_drones: int = max_drones if max_drones is not None else 1
        self.current_drones: int = 0

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    @property
    def name(self) -> str:
        """Canonical connection name used in simulation output (zone_a-zone_b)."""
        return f"{self.zone_a.name}-{self.zone_b.name}"

    @property
    def has_capacity(self) -> bool:
        """Return True when the connection can accept at least one more drone."""
        return self.current_drones < self.max_drones

    def connects(self, zone: Zone) -> bool:
        """Return True if *zone* is one of the two endpoints."""
        return zone is self.zone_a or zone is self.zone_b

    def other(self, zone: Zone) -> Zone:
        """Return the zone on the opposite end from *zone*.

        Args:
            zone: One of the two endpoint zones.

        Returns:
            The opposite endpoint.

        Raises:
            ValueError: If *zone* is not an endpoint of this connection.
        """
        if zone is self.zone_a:
            return self.zone_b
        if zone is self.zone_b:
            return self.zone_a
        raise ValueError(f"Zone {zone.name!r} is not part of connection {self.name!r}")

    def __repr__(self) -> str:
        """Return a developer-friendly string representation."""
        return (
            f"Connection({self.zone_a.name!r} <-> {self.zone_b.name!r}, "
            f"cap={self.current_drones}/{self.max_drones})"
        )
