"""Graph model for the Fly-In drone routing simulation."""

from typing import Dict, List, Optional

from .connection import Connection
from .zone import Zone


class Graph:
    """Undirected weighted graph of zones and connections.

    Attributes:
        zones: All zones indexed by name.
        connections: All connections in the graph.
        start: The unique start zone.
        end: The unique end zone.
    """

    def __init__(
        self,
        zones: List[Zone],
        connections: List[Connection],
        start: Zone,
        end: Zone,
    ) -> None:
        """Initialise the Graph.

        Args:
            zones: Full list of Zone objects (including start and end).
            connections: Full list of Connection objects.
            start: The designated start zone.
            end: The designated end (goal) zone.
        """
        self.zones: List[Zone] = zones
        self.connections: List[Connection] = connections
        self.start: Zone = start
        self.end: Zone = end

        # Fast lookup by name
        self._zone_index: Dict[str, Zone] = {z.name: z for z in zones}

    # ------------------------------------------------------------------
    # Zone access
    # ------------------------------------------------------------------

    def get_zone(self, name: str) -> Optional[Zone]:
        """Return the zone with *name*, or None if not found.

        Args:
            name: Zone name string.

        Returns:
            Matching Zone or None.
        """
        return self._zone_index.get(name)

    # ------------------------------------------------------------------
    # Adjacency helpers (no external graph libraries)
    # ------------------------------------------------------------------

    def neighbours(self, zone: Zone) -> List[Zone]:
        """Return all zones directly connected to *zone*.

        Args:
            zone: The source zone.

        Returns:
            List of adjacent Zone objects (excludes blocked destinations).
        """
        result: List[Zone] = []
        for conn in self.connections:
            if conn.connects(zone):
                neighbour = conn.other(zone)
                result.append(neighbour)
        return result

    def get_connection(self, zone_a: Zone, zone_b: Zone) -> Optional[Connection]:
        """Return the Connection between *zone_a* and *zone_b*, or None.

        Args:
            zone_a: First zone.
            zone_b: Second zone.

        Returns:
            Matching Connection or None.
        """
        for conn in self.connections:
            if (conn.zone_a is zone_a and conn.zone_b is zone_b) or \
               (conn.zone_a is zone_b and conn.zone_b is zone_a):
                return conn
        return None

    def __repr__(self) -> str:
        """Return a developer-friendly string representation."""
        return (
            f"Graph(zones={len(self.zones)}, connections={len(self.connections)}, "
            f"start={self.start.name!r}, end={self.end.name!r})"
        )
