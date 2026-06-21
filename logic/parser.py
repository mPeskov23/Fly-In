from .config import Config
from .graph import Graph
from .zone import Zone
from .connection import Connection
from typing import List


class IncorrectUsageError(Exception):
    pass


class Parser:
    def __init__(self, filename: str) -> None:
        try:
            with open(filename) as f:
                self.lines = f.readlines()
        except FileNotFoundError:
            print(f"{filename} not found, sorry")
            exit(1)

    def _get_nb_drones(self) -> int:
        while self.lines[0].startswith("#") or len(self.lines[0]) == 0:
            del self.lines[0]
        line = split(self.lines[0](": "))
        if line[0] != "nb_drones":
            raise IncorrectUsageError(
                "The first line should contain"
                "'nb_drones'"
                                     )
        try:
            nb_drones = int(line[1])
        except ValueError:
            raise ValueError
        if nb_drones <= 0:
            raise IncorrectUsageError("The number of drones should be > 0")
        else:
            del self.lines[0]
            return nb_drones

    def _get_zones(self) -> List[Zone]:
        zones: List[Zone] = []
        while (not self.lines[0].startswith("end_hub")) and (len(self.lines > 0)):
            if self.lines[0].startswith("#") or len(self.lines[0]) == 0:
                del self.lines[0]
            pass
        return zones

    def _get_connections(self) -> List[Connection]:
        connections: List[Connection] = []
        return connections

    def get_config(self) -> Config:
        try:
            nb_drones = self._get_nb_drones()
        except Exception:
            raise Exception
        try:
            zones = self._get_zones()
        except Exception:
            raise Exception
        try:
            connections = self._get_connections()
        except Exception:
            raise Exception
        graph = Graph(zones, connections)
        config = Config(nb_drones, graph)
        return config
