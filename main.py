"""Fly-In - Drone routing simulation entry point.

Usage:
    python main.py <map_file> [--no-gui] [--delay <ms>]

Examples:
    python main.py maps/easy/01_linear_path.txt
    python main.py maps/hard/01_maze_nightmare.txt --no-gui
    python main.py maps/medium/02_circular_loop.txt --delay 300
"""

import argparse
import sys
from typing import List

from logic.config import Config
from logic.drone import Drone
from logic.parser import Parser, ParseError
from logic.simulator import Simulator


def parse_args() -> argparse.Namespace:
    """Parse command-line arguments.

    Returns:
        Parsed argparse namespace with attributes: map_file, no_gui, delay.
    """
    ap = argparse.ArgumentParser(
        description="Fly-In: route drones through connected zones."
    )
    ap.add_argument(
        "map_file",
        help="Path to the map input file (e.g. maps/easy/01_linear_path.txt)",
    )
    ap.add_argument(
        "--no-gui",
        action="store_true",
        default=False,
        help="Disable the pygame window and print output to stdout only.",
    )
    ap.add_argument(
        "--delay",
        type=int,
        default=600,
        metavar="MS",
        help="Milliseconds to pause between simulation turns in the GUI (default: 600).",
    )
    return ap.parse_args()


def main() -> None:
    """Entry point for the Fly-In simulation."""
    args = parse_args()

    # -----------------------------------------------------------------------
    # Parse and validate the map file
    # -----------------------------------------------------------------------
    try:
        parser = Parser(args.map_file)
        config = parser.get_config()
    except ParseError as exc:
        print(f"[Parse error] {exc}", file=sys.stderr)
        sys.exit(1)

    # -----------------------------------------------------------------------
    # Run the simulation (pure logic — no rendering dependency)
    # -----------------------------------------------------------------------
    simulator = Simulator(config)
    result = simulator.run()

    # -----------------------------------------------------------------------
    # Print the mandatory turn-by-turn output
    # -----------------------------------------------------------------------
    result.print_output()
    result.print_summary()

    # -----------------------------------------------------------------------
    # Optional pygame visualisation
    # -----------------------------------------------------------------------
    if not args.no_gui:
        try:
            from rendering.renderer import Renderer
            from logic.drone import Drone

            # Re-run the simulation collecting per-turn snapshots for replay.
            # We replay the result.turns list so the renderer shows exactly
            # what the simulation produced.
            renderer = Renderer(config, turn_delay_ms=args.delay)

            # Create fresh drones at the start zone for initial render.
            drones = [
                Drone(drone_id=i + 1, start_zone=config.graph.start)
                for i in range(config.nb_drones)
            ]
            for drone in drones:
                config.graph.start.current_drones += 1

            if not renderer.render_initial(drones):
                return

            for turn_idx, tokens_line in enumerate(result.turns, start=1):
                # Advance drone positions from the token string for the renderer.
                _apply_turn_tokens(tokens_line, drones, config)
                if not renderer.render_turn(
                    drones,
                    turn_idx,
                    tokens_line,
                    total_turns=result.total_turns,
                ):
                    return

            renderer.wait_for_close()

        except ImportError:
            # pygame not installed — silently skip the GUI.
            pass


def _apply_turn_tokens(
    tokens_line: str,
    drones: List["Drone"],
    config: "Config",
) -> None:
    """Update drone positions for the renderer based on a turn token string.

    This is a best-effort positional updater for visual replay only — it
    does not replicate full simulator logic (transit states, etc.).

    Args:
        tokens_line: Space-separated movement tokens, e.g. 'D1-roof1 D2-corridorA'.
        drones: List of Drone objects whose current_zone will be updated.
        config: Simulation config (for zone lookup).
    """
    from logic.drone import DroneState

    drone_map = {d.label: d for d in drones}

    for token in tokens_line.split():
        parts = token.split("-", 1)
        if len(parts) != 2:
            continue
        drone_label, destination = parts
        if drone_label not in drone_map:
            continue
        drone = drone_map[drone_label]
        zone = config.graph.get_zone(destination)
        if zone is not None:
            # Free old zone counter, occupy new one
            drone.current_zone.current_drones = max(
                0, drone.current_zone.current_drones - 1
            )
            drone.current_zone = zone
            zone.current_drones += 1
            if zone is config.graph.end:
                drone.state = DroneState.DELIVERED


if __name__ == "__main__":
    main()
