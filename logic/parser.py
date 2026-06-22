from typing import Dict, List

from .config import Config
from .connection import Connection
from .graph import Graph
from .zone import Zone, ZoneType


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
        line = self.lines[0].split(": ")
        if line[0] != "nb_drones":
            raise IncorrectUsageError("The first line should contain'nb_drones'")
        try:
            nb_drones = int(line[1])
        except ValueError:
            raise ValueError
        if nb_drones <= 0:
            raise IncorrectUsageError("The number of drones should be > 0")
        else:
            del self.lines[0]
            return nb_drones

    def _parse_zone_metadata(self, metadata: str) -> Dict[str, str]:
        metadata_dict = dict()
        for field in metadata.split(" "):
            name, data = field.split("=")
            metadata_dict[name] = data
        return metadata_dict

    def _parse_zone(self, zone_str: str) -> Zone:
        try:
            fields = zone_str.split(" ")
            if len(fields) >= 3 and len(fields) < 5:
                name = fields[0]
                if "-" in name:
                    raise IncorrectUsageError("Hub names should not contain dashes")
                x_coord = fields[1]
                y_coord = fields[2]
                if len(fields) == 4:
                    metadata = fields[3].lstrip("[").rstrip("]")
                    metadata_dict = self._parse_zone_metadata(metadata)
                    if "zone" in metadata_dict.keys():
                        zone = ZoneType.NORMAL
                        if metadata_dict["zone"] == "restricted":
                            zone = ZoneType.RESTRICTED
                        elif metadata_dict["zone"] == "blocked":
                            zone = ZoneType.BLOCKED
                        elif metadata_dict["zone"] == "priority":
                            zone = ZoneType.PRIORITY
                        else:
                            zone = ZoneType.NORMAL
                    if 'color' in metadata_dict.keys():
                        color = metadata_dict['color']
                    if 'max_drones'
        except Exception:
            raise IncorrectUsageError("Hub fields should be separated by space")

    def _get_zones(self) -> List[Zone]:
        zones: List[Zone] = []
        start_found = False
        end_found = False
        while (not self.lines[0].startswith("connection")) and (len(self.lines) > 0):
            if self.lines[0].startswith("#") or len(self.lines[0]) == 0:
                del self.lines[0]
            try:
                line = self.lines[0].split(": ")
            except Exception:
                raise IncorrectUsageError("Incorrect format for hub")
            if line[0] == "start_hub":
                if start_found:
                    raise IncorrectUsageError("Start hub appears more than once")
                else:
                    start_found = True
            elif line[0] == "end_hub":
                if end_found:
                    raise IncorrectUsageError("End hub appears more than once")
                else:
                    end_found = True
            zone = self._parse_zone(line[1])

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
