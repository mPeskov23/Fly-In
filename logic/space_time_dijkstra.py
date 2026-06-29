"""Space-Time Dijkstra for cooperative multi-drone pathfinding.

Standard spatial Dijkstra finds the cheapest path through *space*.  For a
single drone in an empty graph that is sufficient.  With multiple drones
sharing capacity-limited zones, a spatial path can only be executed if every
zone it passes through is free at the correct turn — something the spatial
planner cannot know.

Space-Time Dijkstra extends the state space from (zone) to (zone, turn).
An edge in this graph represents "be at zone Z at turn T" and its cost is
the movement cost to reach Z.  Two extra actions exist:

  * Wait in place: stay at (zone, T) → (zone, T+1), cost 0, only valid when
    the zone still has capacity at T+1.
  * Restricted transit: entering a restricted zone from (Z_src, T) puts the
    drone on the connection for turn T and T+1, arriving at (Z_dst, T+2).

The planner cooperates across drones via a **reservation table**:
  reservations[(zone_name, turn)] = number of drones already committed to
  occupy that zone at that turn.

Drone 1 is planned first (empty table), its path is committed, then drone 2
is planned against those reservations, and so on.  This is **Cooperative
Pathfinding** (also called Sequential A* or Prioritised Planning in the
literature).

Limitations
-----------
* The solution is not globally optimal (only locally optimal given priority
  order).  The optimal algorithm (CBS) is exponential; this is polynomial.
* Priority order matters: earlier drones get shorter paths; later drones
  are forced to wait.  Sorting by ascending assigned path cost (shortest
  first) tends to minimise total turns.
* The planner respects zone max_drones and connection max_link_capacity.
"""

import heapq
from typing import Dict, List, Optional, Set, Tuple

from .graph import Graph
from .zone import Zone, ZoneType


# ---------------------------------------------------------------------------
# Type aliases
# ---------------------------------------------------------------------------

# A reservation slot: (zone_name, turn) → current occupancy count.
ReservationTable = Dict[Tuple[str, int], int]

# A connection reservation: (conn_name, turn) → current occupancy count.
ConnectionReservation = Dict[Tuple[str, int], int]


class SpaceTimeDijkstra:
    """Cooperative multi-drone pathfinder using a (zone, turn) state space.

    The planner is called once per drone in priority order.  Each call
    extends the shared reservation tables so subsequent drones automatically
    route around already-committed traffic.

    Attributes:
        graph: The routing graph.
        zone_reservations: Shared (zone_name, turn) -> count table.
        conn_reservations: Shared (conn_name, turn) -> count table.
        max_turns: Hard upper bound on the time horizon to search.
    """

    def __init__(
        self,
        graph: Graph,
        max_turns: int = 500,
    ) -> None:
        """Initialise the planner with an empty reservation table.

        Args:
            graph: The routing graph.
            max_turns: Maximum number of turns to plan ahead (safety limit).
        """
        self.graph = graph
        self.max_turns = max_turns
        self.zone_reservations: ReservationTable = {}
        self.conn_reservations: ConnectionReservation = {}

        # O(1) lookup caches built once at construction.
        self._zone_map: Dict[str, Zone] = {z.name: z for z in graph.zones}

        # Build a bidirectional connection lookup: (a,b) and (b,a) -> Connection.
        self._conn_map: Dict[Tuple[str, str], object] = {}
        for conn in graph.connections:
            self._conn_map[(conn.zone_a.name, conn.zone_b.name)] = conn
            self._conn_map[(conn.zone_b.name, conn.zone_a.name)] = conn

        # Cache max_drones per connection name for O(1) capacity checks.
        self._conn_capacity: Dict[str, int] = {}
        for conn in graph.connections:
            self._conn_capacity[conn.name] = conn.max_drones
            # Also store under the reversed name so lookups always work.
            rev = f"{conn.zone_b.name}-{conn.zone_a.name}"
            self._conn_capacity[rev] = conn.max_drones

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def plan(self, start_turn: int = 0) -> Optional[List[Tuple[Zone, int]]]:
        """Plan the cheapest (zone, turn) path from start to end.

        The path respects all current reservations.  After a successful plan
        the result is automatically committed to the reservation tables so
        subsequent calls for other drones avoid conflicts.

        Args:
            start_turn: The turn at which the drone departs the start zone.

        Returns:
            List of (Zone, turn) pairs representing the drone's schedule from
            the start zone at start_turn to the end zone at some future turn.
            Returns None if no valid path exists within max_turns.
        """
        path = self._search(start_turn)
        if path is not None:
            self._commit(path)
        return path

    # ------------------------------------------------------------------
    # Core search
    # ------------------------------------------------------------------

    def _search(
        self,
        start_turn: int,
    ) -> Optional[List[Tuple[Zone, int]]]:
        """Run Dijkstra in (zone, turn) space.

        State: (cost_so_far, turn, zone_name)
        Transitions from (zone Z, turn T):
          1. Move to neighbour N at turn T+cost(N) — if capacity allows.
          2. Wait at Z: stay until turn T+1 — if zone has remaining capacity.
          3. Restricted-zone transit: commit to connection at turn T,
             arrive at N at turn T+2 — if both turns are free.

        Args:
            start_turn: Turn at which this drone starts moving.

        Returns:
            Sequence of (Zone, turn) pairs, or None.
        """
        start = self.graph.start
        end = self.graph.end

        # Best known arrival cost at (zone_name, turn).
        dist: Dict[Tuple[str, int], float] = {}

        # Predecessor map for path reconstruction.
        prev: Dict[Tuple[str, int], Optional[Tuple[str, int]]] = {}

        # Min-heap: (cost, tie_breaker, zone_name, turn)
        heap: List[tuple] = []
        counter = 0

        init_key: Tuple[str, int] = (start.name, start_turn)
        dist[init_key] = 0.0
        prev[init_key] = None
        heapq.heappush(heap, (0.0, counter, start.name, start_turn))
        counter += 1

        visited: Set[Tuple[str, int]] = set()

        while heap:
            cost, _, zone_name, turn = heapq.heappop(heap)
            state: Tuple[str, int] = (zone_name, turn)

            if state in visited:
                continue
            visited.add(state)

            if zone_name == end.name:
                return self._reconstruct(prev, state)

            if turn >= self.max_turns:
                continue

            current_zone = self._zone_map[zone_name]

            # ---- Transition 1: Move to a neighbour -------------------------
            for neighbour in self.graph.neighbours(current_zone):
                if neighbour.zone_type == ZoneType.BLOCKED:
                    continue

                conn = self.graph.get_connection(current_zone, neighbour)
                if conn is None:
                    continue

                move_cost = neighbour.zone_type.movement_cost
                arrive_turn = turn + move_cost

                if arrive_turn > self.max_turns:
                    continue

                if neighbour.zone_type == ZoneType.RESTRICTED:
                    # 2-turn transit: drone is on the connection at 'turn'
                    # and arrives at neighbour at 'turn+2'.
                    if not self._conn_free(conn.name, turn):
                        continue
                    if not self._zone_free(neighbour.name, arrive_turn):
                        continue
                    # The source zone is freed at 'turn' (drone departs).
                    new_cost = cost + move_cost
                    new_state: Tuple[str, int] = (neighbour.name, arrive_turn)
                    if new_cost < dist.get(new_state, float("inf")):
                        dist[new_state] = new_cost
                        prev[new_state] = state
                        tb = 0 if neighbour.zone_type == ZoneType.PRIORITY else 1
                        heapq.heappush(
                            heap, (new_cost, tb * 10000 + counter, neighbour.name, arrive_turn)
                        )
                        counter += 1
                else:
                    # 1-turn move.
                    if not self._zone_free(neighbour.name, arrive_turn):
                        continue
                    if not self._conn_free(conn.name, turn):
                        continue
                    new_cost = cost + move_cost
                    new_state = (neighbour.name, arrive_turn)
                    if new_cost < dist.get(new_state, float("inf")):
                        dist[new_state] = new_cost
                        prev[new_state] = state
                        tb = 0 if neighbour.zone_type == ZoneType.PRIORITY else 1
                        heapq.heappush(
                            heap, (new_cost, tb * 10000 + counter, neighbour.name, arrive_turn)
                        )
                        counter += 1

            # ---- Transition 2: Wait in place -------------------------------
            # Only wait if the zone will still have capacity at turn+1
            # AND the drone is not at the end zone (no point waiting there).
            if zone_name != end.name and self._zone_free_for_wait(zone_name, turn):
                wait_state: Tuple[str, int] = (zone_name, turn + 1)
                if cost < dist.get(wait_state, float("inf")):
                    dist[wait_state] = cost  # waiting costs 0 extra turns
                    prev[wait_state] = state
                    heapq.heappush(
                        heap, (cost, 10000 + counter, zone_name, turn + 1)
                    )
                    counter += 1

        return None

    # ------------------------------------------------------------------
    # Reservation helpers
    # ------------------------------------------------------------------

    def _zone_free(self, zone_name: str, turn: int) -> bool:
        """Return True if zone has at least 1 free slot at *turn*.

        The end zone always has unlimited capacity.  The start zone is also
        treated as unlimited (all drones begin there).

        Args:
            zone_name: Name of the zone.
            turn: The turn to check.

        Returns:
            True if the zone can accept one more drone at *turn*.
        """
        zone = self._zone_map[zone_name]
        if zone is self.graph.end or zone is self.graph.start:
            return True
        occupied = self.zone_reservations.get((zone_name, turn), 0)
        return occupied < zone.max_drones

    def _zone_free_for_wait(self, zone_name: str, turn: int) -> bool:
        """Return True if zone has capacity for this drone to ALSO be there at turn+1.

        When a drone waits, it occupies (zone, turn) AND (zone, turn+1).
        We already hold the slot at turn; we only need to check turn+1.

        Args:
            zone_name: Name of the zone.
            turn: The current turn.

        Returns:
            True if the drone can stay at zone_name through turn+1.
        """
        return self._zone_free(zone_name, turn + 1)

    def _conn_free(self, conn_name: str, turn: int) -> bool:
        """Return True if the connection has at least 1 free slot at *turn*.

        Args:
            conn_name: Canonical connection name (e.g. 'zone_a-zone_b').
            turn: The turn to check.

        Returns:
            True if the connection can carry one more drone at *turn*.
        """
        # Find the connection object to get max_drones.
        conn = next(
            (c for c in self.graph.connections if c.name == conn_name
             or f"{c.zone_b.name}-{c.zone_a.name}" == conn_name),
            None,
        )
        if conn is None:
            return True
        occupied = self.conn_reservations.get((conn_name, turn), 0)
        return occupied < conn.max_drones

    # ------------------------------------------------------------------
    # Commitment
    # ------------------------------------------------------------------

    def _commit(self, path: List[Tuple[Zone, int]]) -> None:
        """Record this drone's planned occupancy in the reservation tables.

        For each (zone, turn) in the path, increment the zone reservation.
        For each move (consecutive pair), increment the connection reservation
        for the turn the drone is in transit.

        Args:
            path: Sequence of (Zone, turn) pairs from start to end.
        """
        for zone, turn in path:
            # Start and end zones have unlimited capacity; no need to reserve.
            if zone is self.graph.start or zone is self.graph.end:
                continue
            key: Tuple[str, int] = (zone.name, turn)
            self.zone_reservations[key] = self.zone_reservations.get(key, 0) + 1

        # Reserve connections.
        for i in range(len(path) - 1):
            z_from, t_from = path[i]
            z_to, t_to = path[i + 1]

            if z_from is z_to:
                # Wait step — no connection traversed.
                continue

            conn = self.graph.get_connection(z_from, z_to)
            if conn is None:
                continue

            # For a 1-turn move: connection occupied at t_from.
            # For a 2-turn (restricted) move: connection occupied at t_from and t_from+1.
            move_cost = z_to.zone_type.movement_cost
            for offset in range(move_cost):
                ckey: Tuple[str, int] = (conn.name, t_from + offset)
                self.conn_reservations[ckey] = (
                    self.conn_reservations.get(ckey, 0) + 1
                )

    # ------------------------------------------------------------------
    # Path reconstruction
    # ------------------------------------------------------------------

    def _reconstruct(
        self,
        prev: Dict[Tuple[str, int], Optional[Tuple[str, int]]],
        goal_state: Tuple[str, int],
    ) -> List[Tuple[Zone, int]]:
        """Walk the predecessor chain back to the start.

        Args:
            prev: Map from each state to its predecessor.
            goal_state: The (zone_name, turn) at the goal.

        Returns:
            Ordered list of (Zone, turn) pairs from start to goal.
        """
        result: List[Tuple[Zone, int]] = []
        cursor: Optional[Tuple[str, int]] = goal_state
        while cursor is not None:
            zone_name, turn = cursor
            result.append((self._zone_map[zone_name], turn))
            cursor = prev.get(cursor)
        result.reverse()
        return result
