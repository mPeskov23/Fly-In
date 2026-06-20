from .zone import Zone
from .connection import Connection
from typing import List

class Graph:
    def __init__(
                 self,
                 zones: List[Zone],
                 connections: List[Connection]
                 ) -> None:
        self.zones = zones
        self.connections = connections
