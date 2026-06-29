"""Input file parser with full validation for the Fly-In project."""

import re
from typing import Dict, List, Optional, Set, Tuple

from .config import Config
from .connection import Connection
from .graph import Graph
from .zone import Zone, ZoneType


# ---------------------------------------------------------------------------
# Custom exception hierarchy
# ---------------------------------------------------------------------------

class ParseError(Exception):
    """Raised when the input file contains a structural or semantic error.

    Attributes:
        line_number: 1-based line number of the offending input line.
        message: Human-readable description of the error.
    """

    def __init__(self, line_number: int, message: str) -> None:
        """Initialise a ParseError.

        Args:
            line_number: 1-based source line number.
            message: Description of what went wrong.
        """
        self.line_number = line_number
        self.message = message
        super().__init__(f"Line {line_number}: {message}")


# ---------------------------------------------------------------------------
# Valid zone types accepted by the file format
# ---------------------------------------------------------------------------

_VALID_ZONE_TYPES: Set[str] = {"normal", "blocked", "restricted", "priority"}

# Regex for a valid metadata block: [key=value key=value ...]
_META_RE = re.compile(r"^\[([^\]]*)\]$")
_KV_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*=[^\s]+$")


# ---------------------------------------------------------------------------
# Parser
# ---------------------------------------------------------------------------

class Parser:
    """Parses and validates a Fly-In map file into a Config object.

    Validation rules enforced (per subject VII.4):
    - First non-comment, non-blank line must be nb_drones: <positive integer>.
    - Exactly one start_hub and one end_hub must be declared.
    - Each zone has a unique name with no dashes or spaces.
    - Zone types must be one of: normal, blocked, restricted, priority.
    - Capacity values must be positive integers.
    - Connections reference only previously-declared zones.
    - Duplicate connections (a-b == b-a) are rejected.
    - Any metadata block must be syntactically valid [key=value …].
    """

    def __init__(self, filename: str) -> None:
        """Load the file and store its lines.

        Args:
            filename: Path to the map file.

        Raises:
            SystemExit: If the file does not exist.
        """
        try:
            with open(filename) as f:
                raw = f.readlines()
        except FileNotFoundError:
            raise ParseError(0, f"File not found: {filename!r}")

        # Preserve (line_number, stripped_content) for error reporting.
        self._lines: List[Tuple[int, str]] = [
            (i + 1, line.rstrip("\n").rstrip())
            for i, line in enumerate(raw)
        ]

    # ------------------------------------------------------------------
    # Public entry point
    # ------------------------------------------------------------------

    def get_config(self) -> Config:
        """Parse the file and return a validated Config.

        Returns:
            A fully-populated Config instance.

        Raises:
            ParseError: On any validation failure.
        """
        lines = self._effective_lines()

        nb_drones, lines = self._parse_nb_drones(lines)
        zones, start, end, lines = self._parse_zones(lines)
        connections = self._parse_connections(lines, zones)

        graph = Graph(list(zones.values()), connections, start, end)
        return Config(nb_drones, graph)

    # ------------------------------------------------------------------
    # Pre-processing
    # ------------------------------------------------------------------

    def _effective_lines(self) -> List[Tuple[int, str]]:
        """Return lines with comments stripped and blank lines removed."""
        result: List[Tuple[int, str]] = []
        for lineno, text in self._lines:
            # Strip inline comments
            stripped = text.split("#")[0].rstrip()
            if stripped:
                result.append((lineno, stripped))
        return result

    # ------------------------------------------------------------------
    # nb_drones
    # ------------------------------------------------------------------

    def _parse_nb_drones(
        self, lines: List[Tuple[int, str]]
    ) -> Tuple[int, List[Tuple[int, str]]]:
        """Parse and validate the nb_drones line.

        Args:
            lines: Remaining effective lines.

        Returns:
            Tuple of (nb_drones, remaining_lines).

        Raises:
            ParseError: If the first line is not a valid nb_drones declaration.
        """
        if not lines:
            raise ParseError(0, "File is empty — expected 'nb_drones: <number>'")

        lineno, text = lines[0]
        parts = text.split(": ", 1)
        if parts[0] != "nb_drones":
            raise ParseError(
                lineno, f"First line must be 'nb_drones: <positive_integer>', got {text!r}"
            )
        if len(parts) < 2 or not parts[1].strip():
            raise ParseError(lineno, "nb_drones value is missing")

        value_str = parts[1].strip()
        if not value_str.isdigit():
            raise ParseError(
                lineno, f"nb_drones must be a positive integer, got {value_str!r}"
            )
        nb = int(value_str)
        if nb <= 0:
            raise ParseError(lineno, "nb_drones must be a positive integer (> 0)")

        return nb, lines[1:]

    # ------------------------------------------------------------------
    # Zones
    # ------------------------------------------------------------------

    def _parse_zones(
        self, lines: List[Tuple[int, str]]
    ) -> Tuple[Dict[str, Zone], Zone, Zone, List[Tuple[int, str]]]:
        """Parse all zone declarations.

        Args:
            lines: Remaining effective lines after nb_drones.

        Returns:
            Tuple of (zones_dict, start_zone, end_zone, remaining_lines).

        Raises:
            ParseError: On any zone validation failure.
        """
        zones: Dict[str, Zone] = {}
        start: Optional[Zone] = None
        end: Optional[Zone] = None
        remaining: List[Tuple[int, str]] = []

        for lineno, text in lines:
            if text.startswith("connection:"):
                remaining.append((lineno, text))
                continue

            if text.startswith("start_hub:"):
                prefix = "start_hub"
            elif text.startswith("end_hub:"):
                prefix = "end_hub"
            elif text.startswith("hub:"):
                prefix = "hub"
            else:
                raise ParseError(
                    lineno,
                    f"Unrecognised line prefix in {text!r}. "
                    "Expected 'nb_drones:', 'start_hub:', 'end_hub:', 'hub:', or 'connection:'."
                )

            zone_body = text[len(prefix) + 1:].strip()
            zone = self._parse_zone_line(lineno, zone_body)

            # Apply correct zone type for start/end
            if prefix == "start_hub":
                if start is not None:
                    raise ParseError(lineno, "Duplicate start_hub declaration")
                zone.zone_type = ZoneType.START
                zone.max_drones = 10_000
                start = zone
            elif prefix == "end_hub":
                if end is not None:
                    raise ParseError(lineno, "Duplicate end_hub declaration")
                zone.zone_type = ZoneType.END
                zone.max_drones = 10_000
                end = zone

            if zone.name in zones:
                raise ParseError(lineno, f"Duplicate zone name {zone.name!r}")

            # Blocked zones may appear in the file but must not be start/end
            if zone.zone_type == ZoneType.BLOCKED and prefix in ("start_hub", "end_hub"):
                raise ParseError(lineno, "start_hub / end_hub cannot be blocked zones")

            zones[zone.name] = zone

        # Consume any trailing non-connection lines that ended up in remaining
        connection_lines: List[Tuple[int, str]] = [
            (ln, tx) for ln, tx in remaining if tx.startswith("connection:")
        ]

        if start is None:
            raise ParseError(0, "No start_hub defined in the map file")
        if end is None:
            raise ParseError(0, "No end_hub defined in the map file")

        return zones, start, end, connection_lines

    def _parse_zone_line(self, lineno: int, body: str) -> Zone:
        """Parse the body of a hub/start_hub/end_hub line into a Zone.

        Format: <name> <x> <y> [metadata]

        Args:
            lineno: Source line number for error reporting.
            body: Text after the 'hub: ' / 'start_hub: ' / 'end_hub: ' prefix.

        Returns:
            Parsed Zone with zone_type defaulting to NORMAL.

        Raises:
            ParseError: On any structural or semantic error.
        """
        # Split off the optional metadata block
        meta_str: Optional[str] = None
        if "[" in body:
            open_idx = body.index("[")
            if not body.endswith("]"):
                raise ParseError(lineno, f"Unclosed metadata bracket in {body!r}")
            meta_str = body[open_idx + 1: -1].strip()
            body = body[:open_idx].strip()

        tokens = body.split()
        if len(tokens) != 3:
            raise ParseError(
                lineno,
                f"Zone declaration must be '<name> <x> <y> [meta]', got {body!r}"
            )

        name, x_str, y_str = tokens

        if "-" in name:
            raise ParseError(
                lineno, f"Zone name {name!r} must not contain dashes"
            )
        if " " in name:
            raise ParseError(
                lineno, f"Zone name {name!r} must not contain spaces"
            )

        if not (self._is_integer(x_str) and self._is_integer(y_str)):
            raise ParseError(
                lineno,
                f"Zone coordinates must be integers, got x={x_str!r} y={y_str!r}"
            )

        x_coord = int(x_str)
        y_coord = int(y_str)

        # Defaults
        zone_type: ZoneType = ZoneType.NORMAL
        color: Optional[str] = None
        max_drones: int = 1

        if meta_str:
            meta = self._parse_metadata(lineno, meta_str)
            if "zone" in meta:
                if meta["zone"] not in _VALID_ZONE_TYPES:
                    raise ParseError(
                        lineno,
                        f"Invalid zone type {meta['zone']!r}. "
                        f"Must be one of: {', '.join(sorted(_VALID_ZONE_TYPES))}"
                    )
                zone_type = ZoneType(meta["zone"])
            if "color" in meta:
                color = meta["color"]
            if "max_drones" in meta:
                cap = meta["max_drones"]
                if not cap.isdigit() or int(cap) <= 0:
                    raise ParseError(
                        lineno,
                        f"max_drones must be a positive integer, got {cap!r}"
                    )
                max_drones = int(cap)

        return Zone(name, x_coord, y_coord, zone_type, color, max_drones)

    # ------------------------------------------------------------------
    # Connections
    # ------------------------------------------------------------------

    def _parse_connections(
        self,
        lines: List[Tuple[int, str]],
        zones: Dict[str, Zone],
    ) -> List[Connection]:
        """Parse all connection declarations.

        Args:
            lines: Lines starting with 'connection:'.
            zones: Dict of already-parsed zones for reference validation.

        Returns:
            List of validated Connection objects.

        Raises:
            ParseError: On any validation failure.
        """
        connections: List[Connection] = []
        # Track seen pairs as frozensets to detect duplicates
        seen: Set[Tuple[str, str]] = set()

        for lineno, text in lines:
            body = text[len("connection:"):].strip()

            # Split off optional metadata
            meta_str: Optional[str] = None
            if "[" in body:
                open_idx = body.index("[")
                if not body.endswith("]"):
                    raise ParseError(lineno, f"Unclosed metadata bracket in {body!r}")
                meta_str = body[open_idx + 1: -1].strip()
                body = body[:open_idx].strip()

            parts = body.split("-")
            if len(parts) != 2 or not parts[0] or not parts[1]:
                raise ParseError(
                    lineno,
                    f"Connection must be '<zone1>-<zone2>', got {body!r}"
                )

            name_a, name_b = parts[0].strip(), parts[1].strip()

            if name_a not in zones:
                raise ParseError(
                    lineno, f"Connection references undefined zone {name_a!r}"
                )
            if name_b not in zones:
                raise ParseError(
                    lineno, f"Connection references undefined zone {name_b!r}"
                )

            key: Tuple[str, str] = (min(name_a, name_b), max(name_a, name_b))
            if key in seen:
                raise ParseError(
                    lineno,
                    f"Duplicate connection between {name_a!r} and {name_b!r}"
                )
            seen.add(key)

            max_link: int = 1
            if meta_str:
                meta = self._parse_metadata(lineno, meta_str)
                if "max_link_capacity" in meta:
                    cap_str = meta["max_link_capacity"]
                    if not cap_str.isdigit() or int(cap_str) <= 0:
                        raise ParseError(
                            lineno,
                            f"max_link_capacity must be a positive integer, got {cap_str!r}"
                        )
                    max_link = int(cap_str)

            connections.append(Connection(zones[name_a], zones[name_b], max_link))

        return connections

    # ------------------------------------------------------------------
    # Metadata helpers
    # ------------------------------------------------------------------

    def _parse_metadata(self, lineno: int, meta_str: str) -> Dict[str, str]:
        """Parse a space-separated 'key=value' metadata string.

        Args:
            lineno: Source line number for error reporting.
            meta_str: Content inside the [...] brackets (without the brackets).

        Returns:
            Dict mapping each key to its string value.

        Raises:
            ParseError: If any token does not match the 'key=value' format.
        """
        result: Dict[str, str] = {}
        for token in meta_str.split():
            if "=" not in token:
                raise ParseError(
                    lineno,
                    f"Metadata token {token!r} is not in 'key=value' format"
                )
            key, _, value = token.partition("=")
            if not key or not value:
                raise ParseError(
                    lineno, f"Metadata token {token!r} has empty key or value"
                )
            if key in result:
                raise ParseError(
                    lineno, f"Duplicate metadata key {key!r}"
                )
            result[key] = value
        return result

    # ------------------------------------------------------------------
    # Utilities
    # ------------------------------------------------------------------

    @staticmethod
    def _is_integer(s: str) -> bool:
        """Return True if *s* represents a valid (possibly negative) integer."""
        if not s:
            return False
        return s.lstrip("-").isdigit()
