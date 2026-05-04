import math
import threading
from dataclasses import dataclass
from typing import Callable, Optional, Tuple

import pygame

from explore import Explorer, ExplorerSnapshot
from mapping import CELL_SIZE_CM, CellClass, MapSnapshot, Mapper
from navigation import Navigator, NavSnapshot
from robot import Pose, Robot


# #region agent log
import json as _dbg_json
import sys as _dbg_sys
import time as _dbg_time

_DEBUG_LOG_PATH = "/Users/josephmontalto/Downloads/cs141final/.cursor/debug-b64d31.log"


def _dlog(location, message, data=None, hypothesis_id=None, run_id="initial"):
    try:
        with open(_DEBUG_LOG_PATH, "a") as _f:
            _f.write(_dbg_json.dumps({
                "sessionId": "b64d31",
                "id": "log_{0}_{1}".format(int(_dbg_time.time() * 1000), location),
                "timestamp": int(_dbg_time.time() * 1000),
                "location": location,
                "message": message,
                "data": data or {},
                "hypothesisId": hypothesis_id,
                "runId": run_id,
            }) + "\n")
    except Exception:
        pass


_dlog(
    "session.py:module_load",
    "session module load env probe",
    {
        "python_version": _dbg_sys.version,
        "pygame_version_ver": getattr(getattr(pygame, "version", None), "ver", "?"),
        "pygame_file": getattr(pygame, "__file__", "?"),
        "is_pygame_ce": getattr(pygame, "IS_CE", None),
    },
    hypothesis_id="H1,H5",
)

try:
    import pygame.font as _dbg_font_probe  # noqa: F401
    _dlog(
        "session.py:font_import_probe",
        "import pygame.font OK",
        {
            "has_Font_attr": hasattr(_dbg_font_probe, "Font"),
            "has_SysFont": hasattr(_dbg_font_probe, "SysFont"),
            "module_file": getattr(_dbg_font_probe, "__file__", "?"),
        },
        hypothesis_id="H1",
    )
except Exception as _e:
    _dlog(
        "session.py:font_import_probe",
        "import pygame.font FAILED",
        {"type": type(_e).__name__, "msg": str(_e)},
        hypothesis_id="H1",
    )
# #endregion


Cell = Tuple[int, int]


WINDOW_WIDTH = 980
WINDOW_HEIGHT = 720
PANEL_WIDTH = 260
MAP_LEFT = PANEL_WIDTH + 20
MAP_TOP = 20
MAP_WIDTH = WINDOW_WIDTH - MAP_LEFT - 20
MAP_HEIGHT = WINDOW_HEIGHT - 40
UI_FPS = 60


@dataclass(frozen=True)
class _GridLayout:
    left: int
    top: int
    cell_px: int
    rows: int
    cols: int


class Session:
    def __init__(
        self,
        map_height_cells: int = 41,
        map_width_cells: int = 41,
        cell_size_cm: float = CELL_SIZE_CM,
    ):
        self.map_height_cells = map_height_cells
        self.map_width_cells = map_width_cells
        self.cell_size_cm = float(cell_size_cm)

    def run(self) -> None:
        origin_cell = (self.map_height_cells // 2, self.map_width_cells // 2)
        goal_cell = self._prompt_goal_cell(origin_cell)

        with Robot() as robot:
            mapper = Mapper(
                height=self.map_height_cells,
                width=self.map_width_cells,
                cell_size_cm=self.cell_size_cm,
                origin_cell=origin_cell,
            )
            explorer = Explorer(robot, mapper)
            navigator = Navigator(robot, mapper)
            explorer.register()

            self._run_with_live_ui(
                phase_name="EXPLORE",
                robot=robot,
                worker=explorer.run,
                snapshot_fn=lambda: (mapper.snapshot(), explorer.snapshot(), None),
            )

            nav_success = self._run_with_live_ui(
                phase_name="NAVIGATE",
                robot=robot,
                worker=lambda: navigator.navigate_to(goal_cell),
                snapshot_fn=lambda: (mapper.snapshot(), None, navigator.snapshot()),
            )

        print(
            f"[Session] Navigation {'succeeded' if nav_success else 'failed'} to goal {goal_cell}",
            flush=True,
        )

    def _prompt_goal_cell(self, default_cell: Cell) -> Cell:
        while True:
            raw = input(
                f"Goal cell row,col (blank for {default_cell[0]},{default_cell[1]}): "
            ).strip()
            if not raw:
                return default_cell

            parts = raw.split(",")
            if len(parts) != 2:
                print("Please enter goal as row,col (example: 20,26).", flush=True)
                continue

            try:
                row = int(parts[0].strip())
                col = int(parts[1].strip())
            except ValueError:
                print("Row/col must both be integers.", flush=True)
                continue

            if not (0 <= row < self.map_height_cells and 0 <= col < self.map_width_cells):
                print(
                    f"Goal must be in-bounds: row [0,{self.map_height_cells - 1}], "
                    f"col [0,{self.map_width_cells - 1}]",
                    flush=True,
                )
                continue

            return (row, col)

    def _run_with_live_ui(
        self,
        phase_name: str,
        robot: Robot,
        worker: Callable[[], object],
        snapshot_fn: Callable[
            [],
            Tuple[MapSnapshot, Optional[ExplorerSnapshot], Optional[NavSnapshot]],
        ],
    ):
        result_box = {"value": None, "error": None}

        def worker_wrapper():
            try:
                result_box["value"] = worker()
            except Exception as exc:  # pragma: no cover - surfaced at runtime
                result_box["error"] = exc

        worker_thread = threading.Thread(target=worker_wrapper, daemon=True)
        worker_thread.start()

        # #region agent log
        _dlog(
            "session.py:before_pygame_init",
            "before pygame.init",
            {"pygame_get_init_before": pygame.get_init()},
            hypothesis_id="H2",
        )
        # #endregion

        _init_result = pygame.init()

        # #region agent log
        try:
            _dlog(
                "session.py:after_pygame_init",
                "after pygame.init",
                {
                    "init_result": list(_init_result),
                    "pygame_get_init_after": pygame.get_init(),
                },
                hypothesis_id="H2,H4",
            )
        except Exception as _e:
            _dlog(
                "session.py:after_pygame_init",
                "pygame.get_init FAILED",
                {"type": type(_e).__name__, "msg": str(_e)},
                hypothesis_id="H2",
            )

        try:
            pygame.font.init()
            _dlog(
                "session.py:explicit_font_init",
                "pygame.font.init OK",
                {"font_get_init": pygame.font.get_init()},
                hypothesis_id="H3",
            )
        except Exception as _e:
            _dlog(
                "session.py:explicit_font_init",
                "pygame.font.init FAILED",
                {"type": type(_e).__name__, "msg": str(_e)},
                hypothesis_id="H3",
            )
        # #endregion

        screen = pygame.display.set_mode((WINDOW_WIDTH, WINDOW_HEIGHT))
        pygame.display.set_caption(f"Session - {phase_name}")
        font = pygame.font.SysFont(None, 30)
        small_font = pygame.font.SysFont(None, 24)
        clock = pygame.time.Clock()

        user_closed = False
        try:
            while True:
                for event in pygame.event.get():
                    if event.type == pygame.QUIT:
                        user_closed = True
                    elif event.type == pygame.KEYDOWN and event.key in (
                        pygame.K_ESCAPE,
                        pygame.K_q,
                    ):
                        user_closed = True

                map_snapshot, explorer_snapshot, nav_snapshot = snapshot_fn()
                pose = self._safe_pose(robot)

                self._draw_frame(
                    screen=screen,
                    font=font,
                    small_font=small_font,
                    phase_name=phase_name,
                    map_snapshot=map_snapshot,
                    pose=pose,
                    explorer_snapshot=explorer_snapshot,
                    nav_snapshot=nav_snapshot,
                )

                pygame.display.flip()
                clock.tick(UI_FPS)

                if user_closed:
                    break
                if not worker_thread.is_alive():
                    break
        finally:
            if user_closed:
                robot.stop()
            worker_thread.join(timeout=1.0)
            pygame.quit()

        if result_box["error"] is not None:
            raise result_box["error"]
        return result_box["value"]

    def _safe_pose(self, robot: Robot) -> Optional[Pose]:
        try:
            return robot.get_pose()
        except RuntimeError:
            return None

    def _draw_frame(
        self,
        screen,
        font,
        small_font,
        phase_name: str,
        map_snapshot: MapSnapshot,
        pose: Optional[Pose],
        explorer_snapshot: Optional[ExplorerSnapshot],
        nav_snapshot: Optional[NavSnapshot],
    ) -> None:
        screen.fill((18, 22, 30))
        pygame.draw.rect(screen, (30, 36, 48), (MAP_LEFT, MAP_TOP, MAP_WIDTH, MAP_HEIGHT))
        pygame.draw.rect(screen, (66, 78, 102), (MAP_LEFT, MAP_TOP, MAP_WIDTH, MAP_HEIGHT), 1)

        layout = self._compute_layout(map_snapshot)
        self._draw_map_cells(screen, map_snapshot, layout)

        if nav_snapshot is not None:
            self._draw_nav_path(screen, nav_snapshot, layout)
        if explorer_snapshot is not None and explorer_snapshot.target_cell is not None:
            self._draw_target_cell(screen, explorer_snapshot.target_cell, layout)
        if pose is not None:
            self._draw_pose(screen, pose, map_snapshot, layout)

        title = font.render(f"Phase: {phase_name}", True, (235, 240, 248))
        screen.blit(title, (20, 24))

        lines = self._build_info_lines(
            map_snapshot=map_snapshot,
            pose=pose,
            explorer_snapshot=explorer_snapshot,
            nav_snapshot=nav_snapshot,
        )
        y = 66
        for text in lines:
            surface = small_font.render(text, True, (180, 220, 255))
            screen.blit(surface, (20, y))
            y += 28

    def _build_info_lines(
        self,
        map_snapshot: MapSnapshot,
        pose: Optional[Pose],
        explorer_snapshot: Optional[ExplorerSnapshot],
        nav_snapshot: Optional[NavSnapshot],
    ):
        lines = [f"Coverage: {map_snapshot.coverage * 100:.1f}%"]
        if pose is None:
            lines.append("Pose: unavailable")
        else:
            lines.append(f"Pose: x={pose.x:.1f} y={pose.y:.1f}")
            lines.append(f"Heading: {pose.heading:.1f} deg")

        if explorer_snapshot is not None:
            lines.append(f"Explorer state: {explorer_snapshot.state.name}")
            lines.append(f"Collisions: {explorer_snapshot.collision_count}")
            lines.append(f"Distance: {explorer_snapshot.distance_cm:.1f} cm")
            lines.append(f"Explore coverage: {explorer_snapshot.coverage * 100:.1f}%")
            if explorer_snapshot.target_cell is not None:
                lines.append(f"Target cell: {explorer_snapshot.target_cell}")

        if nav_snapshot is not None:
            lines.append(f"Navigator state: {nav_snapshot.state.name}")
            lines.append(f"Path cells: {len(nav_snapshot.current_path)}")
            lines.append(f"Progress: {nav_snapshot.progress * 100:.1f}%")
            lines.append(f"Replans: {nav_snapshot.replan_count}")
            if nav_snapshot.goal is not None:
                lines.append(f"Goal cell: {nav_snapshot.goal}")

        lines.append("Close window or press Esc/Q to stop phase")
        return lines

    def _compute_layout(self, map_snapshot: MapSnapshot) -> _GridLayout:
        rows, cols = map_snapshot.grid_shape
        cell_px = max(2, min(MAP_WIDTH // cols, MAP_HEIGHT // rows))
        grid_w = cols * cell_px
        grid_h = rows * cell_px
        left = MAP_LEFT + (MAP_WIDTH - grid_w) // 2
        top = MAP_TOP + (MAP_HEIGHT - grid_h) // 2
        return _GridLayout(left=left, top=top, cell_px=cell_px, rows=rows, cols=cols)

    def _draw_map_cells(self, screen, map_snapshot: MapSnapshot, layout: _GridLayout) -> None:
        classification = map_snapshot.classification
        for row in range(layout.rows):
            for col in range(layout.cols):
                cell_class = int(classification[row, col])
                if cell_class == CellClass.FREE:
                    color = (70, 84, 106)
                elif cell_class == CellClass.OCCUPIED:
                    color = (215, 80, 80)
                else:
                    color = (36, 42, 56)

                rect = pygame.Rect(
                    layout.left + col * layout.cell_px,
                    layout.top + row * layout.cell_px,
                    layout.cell_px,
                    layout.cell_px,
                )
                pygame.draw.rect(screen, color, rect)

    def _cell_to_screen(self, cell: Cell, layout: _GridLayout) -> Tuple[int, int]:
        row, col = cell
        x = layout.left + int((col + 0.5) * layout.cell_px)
        y = layout.top + int((row + 0.5) * layout.cell_px)
        return (x, y)

    def _world_to_screen(
        self,
        x_cm: float,
        y_cm: float,
        map_snapshot: MapSnapshot,
        layout: _GridLayout,
    ) -> Tuple[int, int]:
        origin_row, origin_col = map_snapshot.origin_cell
        row = origin_row + (x_cm / map_snapshot.cell_size_cm)
        col = origin_col + (y_cm / map_snapshot.cell_size_cm)
        x = layout.left + int((col + 0.5) * layout.cell_px)
        y = layout.top + int((row + 0.5) * layout.cell_px)
        return (x, y)

    def _draw_target_cell(self, screen, target_cell: Cell, layout: _GridLayout) -> None:
        center = self._cell_to_screen(target_cell, layout)
        pygame.draw.circle(screen, (245, 215, 95), center, max(4, layout.cell_px // 2), 2)

    def _draw_nav_path(self, screen, nav_snapshot: NavSnapshot, layout: _GridLayout) -> None:
        if len(nav_snapshot.current_path) < 2:
            return
        points = [self._cell_to_screen(cell, layout) for cell in nav_snapshot.current_path]
        pygame.draw.lines(screen, (110, 205, 250), False, points, 3)

    def _draw_pose(
        self,
        screen,
        pose: Pose,
        map_snapshot: MapSnapshot,
        layout: _GridLayout,
    ) -> None:
        center = self._world_to_screen(pose.x, pose.y, map_snapshot, layout)
        radius = max(4, layout.cell_px // 3)
        pygame.draw.circle(screen, (116, 233, 164), center, radius)

        heading_rad = math.radians(pose.heading)
        heading_len = max(8, layout.cell_px)
        end_x = int(center[0] + math.sin(heading_rad) * heading_len)
        end_y = int(center[1] - math.cos(heading_rad) * heading_len)
        pygame.draw.line(screen, (30, 230, 130), center, (end_x, end_y), 2)
