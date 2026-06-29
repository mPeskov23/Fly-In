"""Dijkstra shortest-path and k-shortest-paths for the Fly-In project.

No external graph libraries (networkx, graphlib, etc.) are used — forbidden
by the project constraints.  Algorithms are implemented from scratch using
a min-heap (heapq from the standard library).

Exports
-------
Dijkstra
    Single shortest path (standard Dijkstra).
    k_shortest_paths: Yen's k-shortest simple paths algorithm.
"""

import heapq
from typing import Dict, List, Optional, Set

from .graph import Graph
from .zone import Zone, ZoneType


class Dijkstra:
    """Dijkstra shortest-path search and k-shortest-paths on a Graph.

    Edge weight = destination zone's movement_cost (1 for normal/priority,
    2 for restricted; blocked zones are never entered).

    Priority zones are tie-broken preferentially (explored before normal
    zones when costs are equal).

    Attributes:
        graph: The routing graph.
    """

    def __init__(self, graph: Graph) -> None:
        """Initialise Dijkstra with a Graph.

        Args:
            graph: The routing graph to search.
        """
        self.graph = graph
        # Build a stable name→Zone map once, reused across calls.
        self._zone_map: Dict[str, Zone] = {z.name: z for z in self.graph.zones}

    # ------------------------------------------------------------------
    # Single shortest path
    # ------------------------------------------------------------------

    def shortest_path(
        self,
        source: Zone,
        target: Zone,
        forbidden: Optional[Set[str]] = None,
    ) -> Optional[List[Zone]]:
        """Return the least-cost path from *source* to *target*.

        Args:
            source: Starting zone.
            target: Goal zone.
            forbidden: Optional set of zone names to exclude from the search.
                       Used by k-shortest-paths to find alternative routes.

        Returns:
            Ordered list of Zone objects [source, …, target], or None if
            no reachable path exists.
        """
        _forbidden = forbidden or set()

        dist: Dict[str, float] = {z.name: float("inf") for z in self.graph.zones}
        dist[source.name] = 0.0

        prev: Dict[str, Optional[Zone]] = {z.name: None for z in self.graph.zones}

        # (cost, tie_breaker, zone_name)
        heap: List[tuple] = []
        heapq.heappush(heap, (0.0, 0, source.name))

        visited: Set[str] = set()

        while heap:
            cost, _, current_name = heapq.heappop(heap)

            if current_name in visited:
                continue
            visited.add(current_name)

            if current_name == target.name:
                break

            current_zone = self._zone_map[current_name]

            for neighbour in self.graph.neighbours(current_zone):
                if neighbour.zone_type == ZoneType.BLOCKED:
                    continue
                if neighbour.name in _forbidden:
                    continue

                move_cost = neighbour.zone_type.movement_cost
                new_cost = cost + move_cost

                if new_cost < dist[neighbour.name]:
                    dist[neighbour.name] = new_cost
                    prev[neighbour.name] = current_zone
                    tb = 0 if neighbour.zone_type == ZoneType.PRIORITY else 1
                    heapq.heappush(heap, (new_cost, tb, neighbour.name))

        if dist[target.name] == float("inf"):
            return None

        path: List[Zone] = []
        cursor: Optional[Zone] = target
        while cursor is not None:
            path.append(cursor)
            cursor = prev[cursor.name]
        path.reverse()
        return path

    # ------------------------------------------------------------------
    # k shortest simple paths  (Yen's algorithm)
    # ------------------------------------------------------------------

    def k_shortest_paths(
        self,
        source: Zone,
        target: Zone,
        k: int,
    ) -> List[List[Zone]]:
        """Return up to *k* shortest simple (loop-free) paths using Yen's algorithm.

        Each subsequent path is the shortest path that differs meaningfully from
        all previously found paths.  This gives a diverse set of low-cost routes
        suitable for load-balanced multi-drone assignment.

        Complexity: O(k · n · (m + n log n)) where n=nodes, m=edges.

        Args:
            source: Starting zone.
            target: Goal zone.
            k: Maximum number of paths to return.

        Returns:
            List of up to *k* paths (each a list of Zone objects), ordered by
            ascending total cost.  May contain fewer than *k* entries if the
            graph has fewer distinct simple paths.
        """
        base = self.shortest_path(source, target)
        if base is None:
            return []

        # A_list: confirmed k-shortest paths, ordered by cost.
        a_list: List[List[Zone]] = [base]
        # B_heap: candidate paths (cost, sequential_index, path) — heap for tie-breaking.
        b_heap: List[tuple] = []
        b_seen: Set[str] = set()  # deduplicate candidates by their node sequence string.
        b_counter = 0

        for _ in range(k - 1):
            last_path = a_list[-1]

            # Iterate over each spur node in the most recently added path.
            for i in range(len(last_path) - 1):
                spur_node = last_path[i]
                root_path = last_path[: i + 1]
                # Build set of edges to "remove": for every confirmed path that
                # shares the same root, remove the next edge to force divergence.
                forbidden_edges: Set[str] = set()
                for p in a_list:
                    if (
                        len(p) > i
                        and [z.name for z in p[: i + 1]] == [z.name for z in root_path]
                    ):
                        # Forbid the edge spur_node → p[i+1]
                        forbidden_edges.add(p[i + 1].name)

                # Also remove root-path interior nodes (except spur_node itself)
                # to prevent cycles through already-visited nodes.
                forbidden_nodes: Set[str] = {
                    z.name for z in root_path[:-1]
                }

                combined_forbidden = forbidden_edges | forbidden_nodes

                spur_path = self.shortest_path(
                    spur_node, target, forbidden=combined_forbidden
                )
                if spur_path is None:
                    continue

                # Combine root + spur (drop duplicated spur_node head).
                candidate = root_path[:-1] + spur_path
                key = "|".join(z.name for z in candidate)
                if key in b_seen:
                    continue
                b_seen.add(key)

                cost = self.path_cost(candidate)
                heapq.heappush(b_heap, (cost, b_counter, candidate))
                b_counter += 1

            if not b_heap:
                break

            _, _, best_candidate = heapq.heappop(b_heap)
            a_list.append(best_candidate)

        return a_list

    # ------------------------------------------------------------------
    # Utility
    # ------------------------------------------------------------------

    def path_cost(self, path: List[Zone]) -> int:
        """Return the total movement-turn cost for a given path.

        Args:
            path: Ordered list of Zone objects (including start zone at index 0).

        Returns:
            Sum of movement costs (0 if path has one or fewer zones).
        """
        return sum(z.zone_type.movement_cost for z in path[1:])

    @staticmethod
    def path_bottleneck_capacity(path: List[Zone]) -> int:
        """Return the minimum zone capacity along *path* (excluding start/end).

        This is used to estimate the throughput of a path: a path through a
        zone with max_drones=1 is a single-file channel and can only pipeline
        one drone at a time.

        Args:
            path: List of Zone objects.

        Returns:
            Minimum max_drones value of all non-start/non-end zones on the path.
        """
        bottleneck = 10_000
        for zone in path[1:-1]:
            if zone.max_drones < bottleneck:
                bottleneck = zone.max_drones
        return bottleneck
