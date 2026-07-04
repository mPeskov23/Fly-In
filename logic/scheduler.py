"""Turn-by-turn scheduler for multi-drone routing.

The Scheduler is responsible for advancing the simulation by one turn at a
time.  It applies the full rule set from the subject (§VII.2 – §VII.3):

- A zone may contain at most max_drones drones at a time (except start/end).
- A connection may carry at most max_link_capacity drones simultaneously.
- Drones moving OUT of a zone free that capacity in the same turn.
- Restricted zones cost 2 turns: on turn 1 the drone enters the connection
  (IN_TRANSIT state); on turn 2 it *must* arrive at the destination —
  it cannot wait on the connection if the destination is full.
- Drones that have no path, or whose next zone is currently at capacity,
  wait in place.
"""

from typing import Dict, List

from .drone import Drone, DroneState
from .graph import Graph
from .zone import Zone, ZoneType


class Scheduler:
    """Manages per-turn drone movements on the graph.

    Attributes:
        graph: The routing graph.
        drones: All drones in the simulation.
    """

    def __init__(self, graph: Graph, drones: List[Drone]) -> None:
        """Initialise the Scheduler.

        Args:
            graph: The routing graph (zones and connections).
            drones: List of all Drone objects; they share graph zone counters.
        """
        self.graph = graph
        self.drones = drones

        # Initialise all drones at the start zone
        for drone in drones:
            drone.current_zone = graph.start
            graph.start.current_drones += 1

    # ------------------------------------------------------------------
    # Single-turn step
    # ------------------------------------------------------------------

    def step(self) -> List[str]:
        """Advance the simulation by one turn.

        Returns:
            List of movement token strings for this turn (e.g. ['D1-roof1',
            'D2-corridorA']).  Drones that do not move are omitted.
        """
        tokens: List[str] = []

        # ------------------------------------------------------------------
        # Phase 1: Handle drones already IN_TRANSIT (restricted zones, turn 2)
        # ------------------------------------------------------------------
        arrived: set[int] = set()
        for drone in self.drones:
            if not drone.is_in_transit:
                continue
            drone.transit_remaining -= 1
            if drone.transit_remaining == 0:
                # Drone MUST arrive — subject states it cannot wait on the connection.
                dest = drone.transit_destination
                conn = drone.transit_connection
                assert dest is not None and conn is not None

                # Free capacity on the connection and old zone
                conn.current_drones -= 1
                # Move drone
                drone.current_zone = dest
                dest.current_drones += 1
                drone.transit_connection = None
                drone.transit_destination = None
                drone.state = DroneState.WAITING

                tokens.append(drone.movement_token(dest.name))

                if dest is self.graph.end:
                    dest.current_drones -= 1
                    drone.state = DroneState.DELIVERED

                # Advance path pointer
                if drone.path and drone.path[0] is dest:
                    drone.path.pop(0)
                arrived.add(drone.drone_id)

        # ------------------------------------------------------------------
        # Phase 2: Compute "leaving" set — drones that WILL move this turn.
        # This determines which zones free up capacity.
        # ------------------------------------------------------------------
        # Track how many drones plan to enter each zone / connection this turn.
        zone_entries: Dict[str, int] = {z.name: 0 for z in self.graph.zones}
        conn_entries: Dict[str, int] = {
            conn.name: 0 for conn in self.graph.connections
        }
        movers: List[Drone] = []

        for drone in self.drones:
            if drone.is_delivered or drone.is_in_transit or drone.drone_id in arrived:
                continue
            if not drone.path:
                # No planned path; drone stays put.
                continue

            next_zone = drone.path[0]

            # "Wait at start" stagger: a planned step back to the current zone
            # means the drone should sit still this turn (consume the wait step).
            if next_zone is drone.current_zone:
                drone.path.pop(0)
                continue

            conn = self.graph.get_connection(drone.current_zone, next_zone)

            if conn is None:
                # Path validity error; wait.
                continue

            # Count tentative departures: a drone leaving frees its current slot.
            # Net occupancy at destination = current - leaving + entering.
            current_entering = zone_entries[next_zone.name]
            # Available capacity = max_drones - (current_drones - leaving_from_next)
            leaving_from_next = sum(
                1 for d in movers if d.current_zone is next_zone
            )
            projected_occupancy = (
                next_zone.current_drones - leaving_from_next + current_entering
            )

            if projected_occupancy >= next_zone.max_drones:
                continue  # Zone would be full; drone waits.

            # Connection capacity check
            conn_projected = conn.current_drones + conn_entries[conn.name]
            if conn_projected >= conn.max_drones:
                continue  # Connection would be full; drone waits.

            # Commit the tentative move.
            movers.append(drone)
            zone_entries[next_zone.name] += 1
            conn_entries[conn.name] += 1

        # ------------------------------------------------------------------
        # Phase 3: Execute the committed moves.
        # ------------------------------------------------------------------
        for drone in movers:
            next_zone = drone.path[0]
            conn = self.graph.get_connection(drone.current_zone, next_zone)
            assert conn is not None

            # Free current zone
            drone.current_zone.current_drones -= 1

            if next_zone.zone_type == ZoneType.RESTRICTED:
                # Begin multi-turn transit — drone does NOT enter the zone yet.
                conn.current_drones += 1
                drone.transit_connection = conn
                drone.transit_destination = next_zone
                # The commit turn (this turn) is already the first of the
                # movement_cost turns spent in flight, so only
                # movement_cost - 1 further decrements are needed before
                # arrival. Without the "- 1", a restricted move silently
                # costs one extra real turn beyond its stated movement cost.
                drone.transit_remaining = next_zone.zone_type.movement_cost - 1
                drone.state = DroneState.IN_TRANSIT
                # Emit the connection token for this turn
                tokens.append(drone.movement_token(conn.name))
            else:
                # Instant (1-turn) move.
                drone.current_zone = next_zone
                next_zone.current_drones += 1
                drone.path.pop(0)
                drone.state = DroneState.WAITING
                tokens.append(drone.movement_token(next_zone.name))

                if next_zone is self.graph.end:
                    next_zone.current_drones -= 1
                    drone.state = DroneState.DELIVERED

        return tokens

    # ------------------------------------------------------------------
    # Simulation state queries
    # ------------------------------------------------------------------

    @property
    def all_delivered(self) -> bool:
        """Return True when every drone has reached the end zone."""
        return all(d.is_delivered for d in self.drones)

    def active_drones(self) -> List[Drone]:
        """Return drones that are not yet delivered."""
        return [d for d in self.drones if not d.is_delivered]

    def zone_snapshot(self) -> Dict[str, int]:
        """Return a mapping of zone_name → current_drones for rendering.

        Returns:
            Dict with the current occupancy of every zone.
        """
        return {z.name: z.current_drones for z in self.graph.zones}

    # ------------------------------------------------------------------
    # Path assignment helpers (called by the Simulator before stepping)
    # ------------------------------------------------------------------

    def assign_paths(self, paths: Dict[int, List[Zone]]) -> None:
        """Bulk-assign planned paths to drones by drone ID.

        Args:
            paths: Dict mapping drone_id → list of Zone objects (full path,
                   including the current zone as the first element).
        """
        drone_map: Dict[int, Drone] = {d.drone_id: d for d in self.drones}
        for drone_id, path in paths.items():
            if drone_id in drone_map:
                drone_map[drone_id].assign_path(path)
