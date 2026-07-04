"""Pygame-based renderer for the Fly-In drone routing simulation.

Renders the graph network (zones + connections) and animates drone positions
smoothly at 30-60 FPS between turns.
"""

from typing import Dict, List, Optional, Tuple

import pygame

from logic.config import Config
from logic.drone import Drone
from logic.graph import Graph
from logic.zone import ZoneType

# ---------------------------------------------------------------------------
# Colour palette (RGB)
# ---------------------------------------------------------------------------

_BG_COLOUR = (18, 18, 24)
_EDGE_COLOUR = (80, 90, 110)
_LABEL_COLOUR = (220, 220, 230)
_DRONE_COLOUR = (255, 220, 50)
_DRONE_LABEL_COLOUR = (20, 20, 20)

_ZONE_COLOURS: Dict[ZoneType, Tuple[int, int, int]] = {
    ZoneType.START: (60, 179, 60),
    ZoneType.END: (212, 175, 55),
    ZoneType.NORMAL: (70, 130, 180),
    ZoneType.PRIORITY: (147, 112, 219),
    ZoneType.RESTRICTED: (220, 80, 40),
    ZoneType.BLOCKED: (90, 90, 90),
}


# ---------------------------------------------------------------------------
# Renderer
# ---------------------------------------------------------------------------


class Renderer:
    """Pygame-based visual representation of the simulation.

    The renderer converts graph coordinates (integer x, y from the map file)
    to screen pixels, draws zones and connections, then smoothly animates drone
    positions between simulation turns.

    Attributes:
        config: Parsed configuration (graph + nb_drones).
        width: Window width in pixels.
        height: Window height in pixels.
        turn_delay_ms: Milliseconds allocated per turn animation.
    """

    def __init__(
        self,
        config: Config,
        width: int = 1280,
        height: int = 720,
        turn_delay_ms: int = 600,
    ) -> None:
        """Initialise the Renderer and open the pygame window.

        Args:
            config: Parsed simulation config.
            width: Window width in pixels.
            height: Window height in pixels.
            turn_delay_ms: Duration of each turn transition (ms).
        """
        self.config = config
        self.graph: Graph = config.graph
        self.width = width
        self.height = height
        self.turn_delay_ms = turn_delay_ms

        pygame.init()
        self.screen = pygame.display.set_mode((width, height))
        pygame.display.set_caption("Fly-In – Drone Router")

        self._font_zone = pygame.font.SysFont("monospace", 13)
        self._font_drone = pygame.font.SysFont("monospace", 11, bold=True)
        self._font_hud = pygame.font.SysFont("monospace", 14)

        # Pre-compute screen coordinates from zone graph coords
        self._screen_pos: Dict[str, Tuple[int, int]] = self._compute_layout()

        # Track historical drone screen positions for smooth interpolation
        self._drone_positions: Dict[int, Tuple[float, float]] = {}

    # ------------------------------------------------------------------
    # Layout
    # ------------------------------------------------------------------

    def _compute_layout(self) -> Dict[str, Tuple[int, int]]:
        """Map zone graph coordinates to screen pixel positions.

        Scales and centres the graph within the window with a margin.

        Returns:
            Dict mapping zone_name → (screen_x, screen_y).
        """
        margin = 80
        zones = self.graph.zones

        xs = [z.x_coord for z in zones]
        ys = [z.y_coord for z in zones]

        min_x, max_x = min(xs), max(xs)
        min_y, max_y = min(ys), max(ys)

        range_x = max(max_x - min_x, 1)
        range_y = max(max_y - min_y, 1)

        draw_w = self.width - 2 * margin
        draw_h = self.height - 2 * margin

        result: Dict[str, Tuple[int, int]] = {}
        for z in zones:
            sx = margin + int((z.x_coord - min_x) / range_x * draw_w)
            # Invert Y so higher y coords appear higher on screen
            sy = self.height - margin - int((z.y_coord - min_y) / range_y * draw_h)
            result[z.name] = (sx, sy)

        return result

    def _compute_target_positions(
        self, drones: List[Drone]
    ) -> Dict[int, Tuple[float, float]]:
        """Compute the layout destinations for drones in the current turn.

        Handles grouping offsets to avoid overlaps, and captures drones
        that just became delivered so they smoothly transition to the END zone.
        """
        from collections import defaultdict

        grouped: Dict[str, List[Drone]] = defaultdict(list)
        delivered_just_now: List[Drone] = []

        for drone in drones:
            if not drone.is_delivered:
                grouped[drone.current_zone.name].append(drone)
            elif drone.drone_id in self._drone_positions:
                # The drone was active on the last turn, but is now marked as delivered.
                # Animate it moving into the END zone during this turn.
                delivered_just_now.append(drone)

        target_positions: Dict[int, Tuple[float, float]] = {}

        # 1. Active drones grouped by zone
        for zone_name, zone_drones in grouped.items():
            base = self._screen_pos[zone_name]
            for i, drone in enumerate(zone_drones):
                offset_x = (i - len(zone_drones) // 2) * 14
                offset_y = -30
                dx = base[0] + offset_x
                dy = base[1] + offset_y
                target_positions[drone.drone_id] = (float(dx), float(dy))

        # 2. Drones arriving at the END zone this turn
        if self.graph.end and delivered_just_now:
            base = self._screen_pos[self.graph.end.name]
            for i, drone in enumerate(delivered_just_now):
                offset_x = (i - len(delivered_just_now) // 2) * 14
                offset_y = -30
                dx = base[0] + offset_x
                dy = base[1] + offset_y
                target_positions[drone.drone_id] = (float(dx), float(dy))

        return target_positions

    # ------------------------------------------------------------------
    # Drawing primitives
    # ------------------------------------------------------------------

    def _draw_background(self) -> None:
        self.screen.fill(_BG_COLOUR)

    def _draw_connections(self) -> None:
        for conn in self.graph.connections:
            a = self._screen_pos[conn.zone_a.name]
            b = self._screen_pos[conn.zone_b.name]
            width = 1 + conn.max_drones  # thicker lines for higher-capacity links
            pygame.draw.line(self.screen, _EDGE_COLOUR, a, b, min(width, 5))

    def _draw_zones(self) -> None:
        for zone in self.graph.zones:
            pos = self._screen_pos[zone.name]
            if zone.color == "rainbow":
                # Cycle the hue from 0 to 359 based on the current time
                time_ms = pygame.time.get_ticks()
                hue = (time_ms // 10) % 360
                color = pygame.Color(0)
                color.hsla = (hue, 100, 50, 100)
            elif zone.color is not None:
                try:
                    color = pygame.Color(zone.color)
                except ValueError:
                    color = _ZONE_COLOURS[zone.zone_type]
            else:
                color = _ZONE_COLOURS[zone.zone_type]
            radius = 22 if zone.zone_type in (ZoneType.START, ZoneType.END) else 18
            pygame.draw.circle(self.screen, color, pos, radius)
            pygame.draw.circle(self.screen, _LABEL_COLOUR, pos, radius, 2)
            # Zone name label
            lbl = self._font_zone.render(zone.name, True, _LABEL_COLOUR)
            self.screen.blit(lbl, (pos[0] - lbl.get_width() // 2, pos[1] + radius + 3))

    def _draw_drones_interpolated(
        self, target_positions: Dict[int, Tuple[float, float]], t: float
    ) -> None:
        """Render drones at positions interpolated between start and target positions."""
        for drone_id, target_pos in target_positions.items():
            start_pos = self._drone_positions.get(drone_id, target_pos)

            # Linear interpolation (LERP)
            x = start_pos[0] + (target_pos[0] - start_pos[0]) * t
            y = start_pos[1] + (target_pos[1] - start_pos[1]) * t

            dx, dy = int(x), int(y)
            pygame.draw.circle(self.screen, _DRONE_COLOUR, (dx, dy), 9)
            lbl = self._font_drone.render(str(drone_id), True, _DRONE_LABEL_COLOUR)
            self.screen.blit(
                lbl, (dx - lbl.get_width() // 2, dy - lbl.get_height() // 2)
            )

    def _draw_hud(self, turn: int, total_turns: Optional[int], tokens: str) -> None:
        """Render the heads-up display with turn count and latest movement tokens."""
        turn_text = f"Turn {turn}"
        if total_turns is not None:
            turn_text += f" / {total_turns}"
        t1 = self._font_hud.render(turn_text, True, _LABEL_COLOUR)
        t2 = self._font_hud.render(tokens[:90], True, (180, 200, 180))
        self.screen.blit(t1, (10, 10))
        self.screen.blit(t2, (10, 30))

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def render_turn(
        self,
        drones: List[Drone],
        turn_number: int,
        tokens: str,
        total_turns: Optional[int] = None,
    ) -> bool:
        """Draw the transition state smoothly over multiple frames.

        Args:
            drones: All Drone objects.
            turn_number: The 1-based turn number to display.
            tokens: Movement token string for the HUD.
            total_turns: Optional total turn count for progress display.

        Returns:
            False if the user closed the window (quit event), True otherwise.
        """
        target_positions = self._compute_target_positions(drones)

        # Fallback if initial rendering positions weren't populated
        if not self._drone_positions:
            self._drone_positions = target_positions.copy()

        clock = pygame.time.Clock()
        duration_ms = self.turn_delay_ms
        elapsed_ms = 0

        # High frame-rate animation loop
        while elapsed_ms < duration_ms:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    pygame.quit()
                    return False
                if event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
                    pygame.quit()
                    return False

            t = min(1.0, elapsed_ms / duration_ms) if duration_ms > 0 else 1.0

            self._draw_background()
            self._draw_connections()
            self._draw_zones()
            self._draw_drones_interpolated(target_positions, t)
            self._draw_hud(turn_number, total_turns, tokens)
            pygame.display.flip()

            dt = clock.tick(60)  # Caps rendering at 60 FPS
            elapsed_ms += dt

            if duration_ms == 0:
                break

        # Render one final absolute frame at t=1.0 to guarantee correct placement
        self._draw_background()
        self._draw_connections()
        self._draw_zones()
        self._draw_drones_interpolated(target_positions, 1.0)
        self._draw_hud(turn_number, total_turns, tokens)
        pygame.display.flip()

        # Save current target positions to serve as the start positions for the next turn.
        # Only retain non-delivered drones so delivered drones naturally vanish after arriving.
        self._drone_positions = {
            d.drone_id: target_positions[d.drone_id]
            for d in drones
            if not d.is_delivered and d.drone_id in target_positions
        }

        return True

    def render_initial(self, drones: List[Drone]) -> bool:
        """Render the initial state (turn 0) before any moves.

        Args:
            drones: All Drone objects at their starting positions.

        Returns:
            False if the user closed the window, True otherwise.
        """
        self._drone_positions = self._compute_target_positions(drones)
        return self.render_turn(drones, 0, "Starting positions…")

    def wait_for_close(self) -> None:
        """Hold the window open until the user closes it."""
        while True:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    pygame.quit()
                    return
                if event.type == pygame.KEYDOWN:
                    pygame.quit()
                    return

    def close(self) -> None:
        """Quit pygame cleanly."""
        pygame.quit()
