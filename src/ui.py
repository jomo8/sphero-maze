import math
from enum import Enum, auto
from typing import Optional, Tuple, TYPE_CHECKING

import pygame

from mapping import MapSnapshot
from robot import Pose

if TYPE_CHECKING:
    from explore import ExplorerSnapshot
    from navigation import NavSnapshot


Cell = Tuple[int, int]

_PANEL_W = 240
_MARGIN = 20
_TARGET_MAP_PX = 624
_ROBOT_RADIUS = 5
_HEADING_LEN = 16
_VIEW_N = 26
_ORIGIN_MARGIN = 3


class UIMode(Enum):
    EXPLORE = auto()
    SELECT_GOAL = auto()
    WAIT_FOR_REPLACE = auto()
    NAVIGATE = auto()


class MapUI:
    def __init__(self, phase_name: str):
        self._phase_name = phase_name
        self._screen: Optional[pygame.Surface] = None
        self._font: Optional[pygame.font.Font] = None
        self._small_font: Optional[pygame.font.Font] = None
        self._clock: Optional[pygame.time.Clock] = None
        self._running = False

        self._cell_px = _TARGET_MAP_PX // _VIEW_N
        self._map_px = _VIEW_N * self._cell_px
        self._map_left = _PANEL_W + _MARGIN
        self._map_top = _MARGIN

        self._x_start = 0
        self._y_start = 0
        self._mode: UIMode = UIMode.EXPLORE

    def init(self) -> None:
        pygame.init()

        win_w = _PANEL_W + _MARGIN + self._map_px + _MARGIN
        win_h = _MARGIN + self._map_px + _MARGIN
        self._screen = pygame.display.set_mode((win_w, win_h))
        pygame.display.set_caption(f"Session - {self._phase_name}")

        self._font = pygame.font.SysFont(None, 28)
        self._small_font = pygame.font.SysFont(None, 22)
        self._clock = pygame.time.Clock()
        self._running = True

    def set_phase_name(self, name: str) -> None:
        self._phase_name = name
        pygame.display.set_caption(f"Session - {name}")

    def set_mode(self, mode: UIMode) -> None:
        """Switch the UI to a new phase mode. Called by Session at phase
        boundaries. The mode controls which event handlers and overlays
        run inside tick()."""
        self._mode = mode

    def close(self) -> None:
        pygame.quit()
        self._running = False

    @property
    def running(self) -> bool:
        return self._running

    def tick(
        self,
        snapshot: MapSnapshot,
        pose: Optional[Pose],
        explorer_snapshot: Optional["ExplorerSnapshot"] = None,
        nav_snapshot: Optional["NavSnapshot"] = None,
        goal_cell: Optional[Cell] = None,
        fps: int = 30,
        on_stop=None,
        on_event=None,
    ) -> bool:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                self._running = False
            elif event.type == pygame.KEYDOWN and event.key in (pygame.K_ESCAPE, pygame.K_q):
                if on_stop is not None:
                    on_stop()
                else:
                    self._running = False
            elif on_event:
                on_event(event)

        if not self._running:
            return False

        self._update_viewport(snapshot, goal_cell)
        self._render(snapshot, pose, explorer_snapshot, nav_snapshot, goal_cell)
        self._clock.tick(fps)
        return True

    def _update_viewport(self, snapshot: MapSnapshot, goal_cell: Optional[Cell]) -> None:
        # Anchor on origin so the start corner stays visible regardless of goal.
        # goal_cell is intentionally unused; kept in the signature to avoid
        # touching the call site in tick().
        origin_row, origin_col = snapshot.origin_cell
        self._x_start = origin_row - _ORIGIN_MARGIN
        self._y_start = origin_col - _ORIGIN_MARGIN

    def _render(
        self,
        snapshot: MapSnapshot,
        pose: Optional[Pose],
        explorer_snapshot: Optional["ExplorerSnapshot"],
        nav_snapshot: Optional["NavSnapshot"],
        goal_cell: Optional[Cell],
    ) -> None:
        self._screen.fill((18, 21, 28))

        self._draw_map(snapshot)
        if nav_snapshot is not None:
            self._draw_nav_path(nav_snapshot)
        if explorer_snapshot is not None and explorer_snapshot.target_cell is not None:
            self._draw_target_cell(explorer_snapshot.target_cell, color=(245, 215, 95))
        if goal_cell is not None:
            self._draw_target_cell(goal_cell, color=(255, 160, 80))
        if pose is not None:
            self._draw_robot(snapshot, pose)
        self._draw_panel(snapshot, pose, explorer_snapshot, nav_snapshot, goal_cell)
        pygame.display.flip()

    def _draw_map(self, snapshot: MapSnapshot) -> None:
        probs = snapshot.probabilities
        rows, cols = snapshot.grid_shape
        cell = self._cell_px
        grid_color = (60, 70, 90)

        for vy in range(_VIEW_N):
            y_cell = self._y_start + (_VIEW_N - 1 - vy)
            for vx in range(_VIEW_N):
                x_cell = self._x_start + vx
                if 0 <= x_cell < rows and 0 <= y_cell < cols:
                    p = float(probs[x_cell, y_cell])
                else:
                    p = 0.5

                brightness = int(max(0, min(255, round(255.0 * (1.0 - p)))))
                rect = pygame.Rect(
                    self._map_left + vx * cell,
                    self._map_top + vy * cell,
                    cell,
                    cell,
                )
                pygame.draw.rect(self._screen, (brightness, brightness, brightness), rect)

        for i in range(_VIEW_N + 1):
            x = self._map_left + i * cell
            y = self._map_top + i * cell
            pygame.draw.line(self._screen, grid_color, (x, self._map_top), (x, self._map_top + self._map_px))
            pygame.draw.line(self._screen, grid_color, (self._map_left, y), (self._map_left + self._map_px, y))

        pygame.draw.rect(
            self._screen,
            (70, 80, 104),
            (self._map_left, self._map_top, self._map_px, self._map_px),
            1,
        )

    def _cell_to_screen(self, cell: Cell) -> Optional[Tuple[int, int]]:
        row, col = cell
        vx = row - self._x_start
        vy = (self._y_start + _VIEW_N - 1) - col
        if not (0 <= vx < _VIEW_N and 0 <= vy < _VIEW_N):
            return None
        sx = self._map_left + int(round((vx + 0.5) * self._cell_px))
        sy = self._map_top + int(round((vy + 0.5) * self._cell_px))
        return (sx, sy)

    def _world_to_screen(
        self,
        snapshot: MapSnapshot,
        x_cm: float,
        y_cm: float,
    ) -> Optional[Tuple[int, int]]:
        origin_row, origin_col = snapshot.origin_cell
        x_cell = origin_row + (x_cm / snapshot.cell_size_cm)
        y_cell = origin_col + (y_cm / snapshot.cell_size_cm)

        vx = x_cell - self._x_start
        vy = (self._y_start + _VIEW_N - 1) - y_cell

        if not (-0.5 <= vx <= _VIEW_N - 0.5 and -0.5 <= vy <= _VIEW_N - 0.5):
            return None
        sx = self._map_left + int(round((vx + 0.5) * self._cell_px))
        sy = self._map_top + int(round((vy + 0.5) * self._cell_px))
        return (sx, sy)

    def _draw_target_cell(self, target_cell: Cell, color: Tuple[int, int, int]) -> None:
        center = self._cell_to_screen(target_cell)
        if center is None:
            return
        pygame.draw.circle(self._screen, color, center, max(4, self._cell_px // 2), 2)

    def _draw_nav_path(self, nav_snapshot: "NavSnapshot") -> None:
        if len(nav_snapshot.current_path) < 2:
            return
        points = [self._cell_to_screen(cell) for cell in nav_snapshot.current_path]
        points = [pt for pt in points if pt is not None]
        if len(points) >= 2:
            pygame.draw.lines(self._screen, (110, 205, 250), False, points, 3)

    def _draw_robot(self, snapshot: MapSnapshot, pose: Pose) -> None:
        center = self._world_to_screen(snapshot, pose.x, pose.y)
        if center is None:
            return

        heading_rad = math.radians(pose.heading)
        dx = int(round(math.sin(heading_rad) * _HEADING_LEN))
        dy = int(round(-math.cos(heading_rad) * _HEADING_LEN))

        pygame.draw.line(
            self._screen,
            (255, 220, 80),
            center,
            (center[0] + dx, center[1] + dy),
            2,
        )
        pygame.draw.circle(self._screen, (110, 230, 160), center, _ROBOT_RADIUS)

    def _draw_panel(
        self,
        snapshot: MapSnapshot,
        pose: Optional[Pose],
        explorer_snapshot: Optional["ExplorerSnapshot"],
        nav_snapshot: Optional["NavSnapshot"],
        goal_cell: Optional[Cell],
    ) -> None:
        panel_rect = pygame.Rect(0, 0, _PANEL_W, self._screen.get_height())
        pygame.draw.rect(self._screen, (30, 35, 46), panel_rect)

        y = 26
        self._screen.blit(
            self._font.render(f"{self._phase_name} Map", True, (230, 235, 245)),
            (12, y),
        )
        y += 38

        if pose is not None:
            pose_lines = [
                f"x:   {pose.x:+.1f} cm",
                f"y:   {pose.y:+.1f} cm",
                f"hdg: {pose.heading:.1f} deg",
            ]
            pose_color = (180, 220, 255)
        else:
            pose_lines = ["x:   --", "y:   --", "hdg: --"]
            pose_color = (120, 130, 150)

        for line in pose_lines:
            self._screen.blit(self._small_font.render(line, True, pose_color), (12, y))
            y += 22

        y += 8
        self._screen.blit(
            self._small_font.render(f"coverage: {snapshot.coverage * 100:.1f}%", True, (200, 225, 180)),
            (12, y),
        )
        y += 24

        if explorer_snapshot is not None:
            self._screen.blit(
                self._small_font.render(
                    f"collisions: {explorer_snapshot.collision_count}",
                    True,
                    (245, 230, 120),
                ),
                (12, y),
            )
            y += 24
            self._screen.blit(
                self._small_font.render(
                    f"target: {explorer_snapshot.target_cell}",
                    True,
                    (220, 210, 150),
                ),
                (12, y),
            )
            y += 24

        if nav_snapshot is not None:
            self._screen.blit(
                self._small_font.render(
                    f"path cells: {len(nav_snapshot.current_path)}",
                    True,
                    (150, 220, 250),
                ),
                (12, y),
            )
            y += 24

        if goal_cell is not None:
            self._screen.blit(
                self._small_font.render(f"goal: {goal_cell}", True, (255, 175, 120)),
                (12, y),
            )
            y += 24

        y += 8
        self._screen.blit(
            self._small_font.render("Legend", True, (200, 205, 215)),
            (12, y),
        )
        y += 22

        legend = [
            ((230, 230, 230), "free"),
            ((128, 128, 128), "unknown"),
            ((30, 30, 30), "occupied"),
        ]
        for color, label in legend:
            pygame.draw.rect(self._screen, color, (12, y, 14, 14))
            pygame.draw.rect(self._screen, (70, 80, 104), (12, y, 14, 14), 1)
            self._screen.blit(self._small_font.render(label, True, (180, 185, 195)), (32, y))
            y += 20
