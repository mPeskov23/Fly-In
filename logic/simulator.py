"""Simulation engine for the Fly-In drone routing project.

The Simulator wires together:
  - The Config (graph + nb_drones)
  - Dijkstra / Yen's k-shortest-paths path-finding
  - The per-turn Scheduler

Routing strategy
----------------
Rather than sending all drones down a single shortest path (which causes
queuing at bottlenecks), the Simulator:

1. Finds up to K distinct paths using Yen's k-shortest-paths algorithm.
2. Identifies independent channels by finding the last universal cap-1
   bottleneck whose immediate successors differ across paths.  That zone
   is the true fork point; each distinct successor defines one channel.
3. Assigns drones to channels in an interleaved round-robin
   (D1->ch0, D2->ch1, D3->ch2, D4->ch0, ...) so consecutive drones take
   different branches through shared upstream bottlenecks.
4. The Scheduler enforces all capacity constraints turn-by-turn.

This produces near-optimal turn counts on maps with parallel structure.
"""

from typing import Dict, List, Optional, Tuple

from .config import Config
from .dijkstra import Dijkstra
from .drone import Drone
from .graph import Graph
from .scheduler import Scheduler
from .space_time_dijkstra import SpaceTimeDijkstra
from .zone import Zone


class SimulationResult:
    """Container for the output of a completed simulation run.

    Attributes:
        turns: Ordered list of turn output lines.  Each entry is a
               space-separated string of movement tokens.  Empty strings
               represent turns where no drone moved.
        total_turns: Number of turns taken.
        nb_drones: Total number of drones routed.
    """

    def __init__(
        self,
        turns: List[str],
        total_turns: int,
        nb_drones: int,
    ) -> None:
        """Initialise a SimulationResult.

        Args:
            turns: Per-turn output strings.
            total_turns: Count of turns executed.
            nb_drones: Number of drones in the simulation.
        """
        self.turns = turns
        self.total_turns = total_turns
        self.nb_drones = nb_drones

    def print_output(self) -> None:
        """Print the simulation log to stdout in the mandated format."""
        for line in self.turns:
            if line:
                print(line)

    def print_summary(self) -> None:
        """Print secondary scoring metrics to stdout."""
        print("\n--- Simulation complete ---")
        print(f"Drones routed : {self.nb_drones}")
        print(f"Total turns   : {self.total_turns}")
        if self.total_turns > 0:
            avg = self.nb_drones / self.total_turns
            print(f"Drones/turn   : {avg:.2f}")


class Simulator:
    """Orchestrates multi-path load-balanced routing.

    Routing algorithm
    -----------------
    1. Find up to K distinct paths via Yen's k-shortest-paths.
    2. Find the last universal cap-1 bottleneck that diverges (whose
       immediate successors differ across paths) — this is the true
       fork point.  Each distinct successor zone after it is one channel.
    3. Assign drones to channels in an interleaved round-robin so
       consecutive drones take different branches through shared upstream
       bottlenecks.
    4. The Scheduler enforces capacity turn-by-turn.

    Attributes:
        config: The parsed Config object.
        graph: Convenience reference to config.graph.
        max_turns: Safety limit to prevent infinite loops.
    """

    MAX_TURNS = 150
    # How many candidate paths to find before selecting the best subset.
    _K_PATHS = 12

    def __init__(self, config: Config) -> None:
        """Initialise the Simulator.

        Args:
            config: Parsed and validated Config with graph and nb_drones.
        """
        self.config = config
        self.graph: Graph = config.graph
        self.max_turns: int = self.MAX_TURNS

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def run(self) -> SimulationResult:
        """Run the full simulation and return the result.

        Uses cooperative Space-Time Dijkstra to plan all drone paths upfront
        with full conflict awareness, then executes them via the Scheduler.

        Returns:
            A SimulationResult with per-turn output and summary statistics.
        """
        drones = self._create_drones()
        scheduler = Scheduler(self.graph, drones)

        paths = self._plan_cooperative(drones)
        scheduler.assign_paths(paths)

        turn_outputs: List[str] = []
        turn_count = 0

        while not scheduler.all_delivered:
            if turn_count >= self.max_turns:
                break

            tokens = scheduler.step()
            turn_count += 1

            # Fallback re-plan for any drone that ran out of path unexpectedly.
            for drone in scheduler.active_drones():
                if not drone.path and not drone.is_in_transit:
                    new_path = self._single_path(drone.current_zone)
                    if new_path:
                        drone.assign_path(new_path)

            if tokens:
                turn_outputs.append(" ".join(tokens))

        return SimulationResult(turn_outputs, turn_count, self.config.nb_drones)

    # ------------------------------------------------------------------
    # Cooperative planning
    # ------------------------------------------------------------------

    def _plan_cooperative(self, drones: List[Drone]) -> Dict[int, List[Zone]]:
        """Plan all drones cooperatively using Space-Time Dijkstra.

        Algorithm (Prioritised / Sequential Cooperative A*):
        1. Sort drones by ascending estimated path cost (shortest path first,
           so faster drones claim the best slots and slower drones route around).
        2. For each drone in priority order, run Space-Time Dijkstra against
           the shared reservation table that already holds all previously
           planned drones' slots.  Commit the result to the table.
        3. Convert each (zone, turn) schedule back to a zone-list path for
           the Scheduler.  Wait steps (same zone appearing on consecutive
           turns) are encoded as duplicate zone entries (the Scheduler pops
           them as no-ops).

        Args:
            drones: All Drone objects (all currently at the start zone).

        Returns:
            Dict mapping drone_id -> zone list (start-inclusive).  The list
            may contain the start zone repeated at the front to encode delays.
        """
        # Estimate the spatial path cost once to sort drones by priority.
        spatial = Dijkstra(self.graph)
        base_path = spatial.shortest_path(self.graph.start, self.graph.end)
        base_cost = spatial.path_cost(base_path) if base_path else 0
        _ = base_cost  # all drones have the same start, so cost is identical

        # Use one shared planner whose reservation tables grow as we commit.
        planner = SpaceTimeDijkstra(self.graph, max_turns=self.max_turns)

        result: Dict[int, List[Zone]] = {}

        for i, drone in enumerate(drones):
            # Each drone departs on its natural turn (no pre-delay needed —
            # Space-Time Dijkstra will insert waits at the start automatically
            # if the first zone is already reserved).
            schedule = planner.plan(start_turn=i * 3)

            if schedule is None:
                # Fallback: spatial path (the Scheduler will handle conflicts).
                fallback = self._single_path(self.graph.start)
                if fallback:
                    result[drone.drone_id] = fallback
                continue

            # Convert (Zone, turn) schedule to a plain zone list.
            # Consecutive entries with the same zone become a wait (the
            # Scheduler's "next_zone is current_zone" guard handles them).
            zone_list: List[Zone] = self._schedule_to_zones(schedule)
            result[drone.drone_id] = zone_list

        return result

    @staticmethod
    def _schedule_to_zones(
        schedule: List[Tuple[Zone, int]]
    ) -> List[Zone]:
        """Convert a (Zone, turn) schedule to a plain zone list for the Scheduler.

        Consecutive entries at the same zone are collapsed to a single entry
        because the Scheduler already handles waits via the ``next_zone is
        current_zone`` guard.

        Transitions where the drone jumps more than 1 turn (restricted zones,
        2-turn transit) are represented as a single entry at the destination
        zone — the Scheduler handles the IN_TRANSIT state internally.

        Args:
            schedule: Ordered list of (Zone, turn) pairs.

        Returns:
            Plain list of Zone objects (the path to follow), starting at the
            zone immediately AFTER the start zone.
        """
        # Skip the first entry (start zone, turn 0); the Scheduler already
        # places every drone at the start zone.
        zones: List[Zone] = []
        prev_zone = schedule[0][0] if schedule else None
        for zone, _turn in schedule[1:]:
            if zone is prev_zone:
                # Wait step — insert a duplicate so the Scheduler's
                # "next is current" guard consumes one wait turn.
                zones.append(zone)
            else:
                zones.append(zone)
            prev_zone = zone
        return zones

    # ------------------------------------------------------------------
    # Channel identification
    # ------------------------------------------------------------------

    @staticmethod
    def _find_diverging_bottleneck(
        candidates: List[List[Zone]], universal: set
    ) -> str:
        """Find the LAST universal bottleneck after which paths still diverge.

        Among all universal cap-1 zones whose immediate successors differ
        across candidates, returns the one that appears LATEST in the path
        (deepest toward the goal).  This is the true final funnel — the last
        point where drones commit to a specific independent channel.

        Args:
            candidates: All candidate paths.
            universal: Universal cap-1 zone names.

        Returns:
            Name of the last diverging universal bottleneck, or empty string.
        """
        diverging: List[str] = []
        for uname in universal:
            successors: set = set()
            for path in candidates:
                for i, z in enumerate(path):
                    if z.name == uname and i + 1 < len(path):
                        successors.add(path[i + 1].name)
            if len(successors) > 1:
                diverging.append(uname)

        if not diverging:
            return ""

        # Return the diverging node that appears LATEST on average in the paths.
        def avg_position(uname: str) -> float:
            positions = []
            for path in candidates:
                for i, z in enumerate(path):
                    if z.name == uname:
                        positions.append(i)
            return sum(positions) / len(positions) if positions else 0.0

        return max(diverging, key=avg_position)

    def _select_independent_channels(
        self,
        candidates: List[List[Zone]],
        shared_bottlenecks: set,
        dijkstra: Dijkstra,
    ) -> List[List[Zone]]:
        """Select one representative path per independent routing channel.

        Two paths are the same channel if they take the same successor zone
        immediately after the diverging universal bottleneck (the last
        universal cap-1 zone whose successors differ across candidates).

        Args:
            candidates: All candidate paths (cheapest first).
            shared_bottlenecks: Universal cap-1 zone names (present on all paths).
            dijkstra: Dijkstra instance for path cost calculation.

        Returns:
            One representative (cheapest) path per independent channel.
        """
        if not candidates:
            return []

        # Find the universal bottleneck that acts as the Y-junction.
        diverge_node = self._find_diverging_bottleneck(
            candidates, shared_bottlenecks
        )

        if not diverge_node:
            return candidates[:1]

        # Group paths by their immediate successor after the diverge node.
        channel_map: Dict[str, List[int]] = {}
        for idx, path in enumerate(candidates):
            successor = "default"
            for i, z in enumerate(path):
                if z.name == diverge_node and i + 1 < len(path):
                    successor = path[i + 1].name
                    break
            channel_map.setdefault(successor, []).append(idx)

        selected: List[List[Zone]] = []
        for indices in channel_map.values():
            best_idx = min(
                indices,
                key=lambda i: dijkstra.path_cost(candidates[i])
            )
            selected.append(candidates[best_idx])

        selected.sort(key=lambda p: dijkstra.path_cost(p))
        return selected if selected else candidates[:1]

    # ------------------------------------------------------------------
    # Single-path fallback
    # ------------------------------------------------------------------

    def _single_path(self, source: Zone) -> Optional[List[Zone]]:
        """Compute the shortest path from *source* to the end zone (fallback).

        Args:
            source: Zone to start from.

        Returns:
            List of zones from source to end (inclusive), or None.
        """
        dijkstra = Dijkstra(self.graph)
        return dijkstra.shortest_path(source, self.graph.end)

    # ------------------------------------------------------------------
    # Drone creation
    # ------------------------------------------------------------------

    def _create_drones(self) -> List[Drone]:
        """Create the required number of Drone objects.

        Returns:
            List of Drone instances, IDs are 1-based.
        """
        return [
            Drone(drone_id=i + 1, start_zone=self.graph.start)
            for i in range(self.config.nb_drones)
        ]
