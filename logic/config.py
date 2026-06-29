"""Config dataclass tying together nb_drones and the Graph."""

from .graph import Graph


class Config:
    """Holds the fully parsed simulation configuration.

    Attributes:
        nb_drones: Number of drones to route from start to end.
        graph: The routing graph (zones + connections + start/end refs).
    """

    def __init__(self, nb_drones: int, graph: Graph) -> None:
        """Initialise Config.

        Args:
            nb_drones: Positive integer number of drones.
            graph: Fully constructed Graph object.
        """
        self.nb_drones: int = nb_drones
        self.graph: Graph = graph

    def __repr__(self) -> str:
        """Return a developer-friendly string representation."""
        return f"Config(nb_drones={self.nb_drones}, graph={self.graph!r})"
