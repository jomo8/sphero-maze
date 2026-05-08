"""
navigation.py -- Plan and execute the optimal path through a mapped maze.

Runs after exploration completes (proposal two-phase design, section 2).
Uses A* with a Manhattan-distance heuristic on the inflated occupancy
grid from mapping.py. On unexpected collisions, marks the offending cell
and replans up to MAX_PLAN_ATTEMPTS times.

Shares movement primitives with explore.py by composing the same Robot
instance. Both modules call robot.set_collision_callback() to install
their own handler while they're in charge.
"""

import heapq
import math
import threading
import time
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Dict, List, Optional, Tuple

from explore import ROTATION_SETTLE_S, heading_toward, mark_collision_wall
from mapping import CELL_SIZE_CM, CellClass


# --- Navigation tuning ---

MAX_PLAN_ATTEMPTS = 10          # initial plan + 9 replans after collisions
MAX_PLAN_EXPANSIONS = 5000      # A* safety cap for runaway search
MIN_LEG_PROGRESS_CM = 2.5       # half a cell at 5 cm/cell


Cell = Tuple[int, int]

# 4-connected neighbor deltas (matches mapping.py's convention)
NEIGHBOR_DELTAS = [(-1, 0), (1, 0), (0, -1), (0, 1)]


class NavState(Enum):
    IDLE = auto()
    PLANNING = auto()
    DRIVING = auto()
    ARRIVED = auto()
    FAILED = auto()


class DriveResult(Enum):
    ARRIVED = auto()
    COLLIDED = auto()


@dataclass
class PlanResult:
    """Output of the A* planner."""
    path: List[Cell] = field(default_factory=list)
    cost: float = 0.0
    expansions: int = 0
    success: bool = False


@dataclass
class NavSnapshot:
    """Thread-safe snapshot of navigator state for the UI."""
    state: NavState
    current_path: List[Cell]
    goal: Optional[Cell]
    progress: float             # 0.0 (just started) to 1.0 (at goal)
    replan_count: int


# ----- Planner (pure function, robot-independent, easy to unit-test) -----

def manhattan(a: Cell, b: Cell) -> int:
    """L1 distance between two cells. Admissible for 4-connected grids."""
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def plan_path(mapper, start: Cell, goal: Cell, inflate: bool = True) -> PlanResult:
    """
    A* on mapper.get_inflated_grid() with a Manhattan heuristic.

    4-connected, uniform edge cost of 1 per step. The start cell is
    always treated as traversable even if it's been inflated -- the
    robot is already there, and we need to let it leave.
    """
    if inflate:
        blocked = mapper.get_inflated_grid()
    else:
        # Raw occupancy: only confidently-occupied cells block. Used by the
        # explorer, which lives inside wall inflation zones after collisions
        # and would otherwise stall when every neighbor is "blocked".
        snapshot = mapper.snapshot()
        blocked = snapshot.classification == int(CellClass.OCCUPIED)
    height, width = blocked.shape

    # Bounds + goal reachability checks
    if not _in_bounds(start, height, width):
        return PlanResult()
    if not _in_bounds(goal, height, width):
        return PlanResult()
    # An OCCUPIED goal is a real wall and is genuinely unreachable.
    # A merely-inflated goal (FREE cell near a wall) is fine to plan to:
    # we trust the classification and let the existing collision-handling
    # pipeline catch any actual contact during execution.
    if mapper.is_occupied(goal):
        return PlanResult()

    # Allow leaving the start cell, and arriving at the goal cell, even
    # if either falls in the inflation zone of a wall.
    blocked[start] = False
    blocked[goal] = False

    # Priority queue entries: (f_score, g_score, cell)
    open_heap: List[Tuple[int, int, Cell]] = []
    heapq.heappush(open_heap, (manhattan(start, goal), 0, start))

    came_from: Dict[Cell, Cell] = {}
    g_score: Dict[Cell, int] = {start: 0}
    expansions = 0

    while open_heap and expansions < MAX_PLAN_EXPANSIONS:
        _, g, current = heapq.heappop(open_heap)
        expansions += 1

        # Goal reached: trace the path back through came_from
        if current == goal:
            path = _reconstruct_path(came_from, current)
            return PlanResult(
                path=path, cost=g, expansions=expansions, success=True
            )

        # Stale entry -- a better route to this cell already went through
        if g > g_score.get(current, float("inf")):
            continue

        # Expand 4-connected neighbors
        for dr, dc in NEIGHBOR_DELTAS:
            neighbor = (current[0] + dr, current[1] + dc)

            if not _in_bounds(neighbor, height, width):
                continue
            if blocked[neighbor]:
                continue

            tentative_g = g + 1
            if tentative_g < g_score.get(neighbor, float("inf")):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                f = tentative_g + manhattan(neighbor, goal)
                heapq.heappush(open_heap, (f, tentative_g, neighbor))

    # Frontier exhausted (or expansion cap hit) without finding the goal
    return PlanResult(expansions=expansions)


def _in_bounds(cell: Cell, height: int, width: int) -> bool:
    return 0 <= cell[0] < height and 0 <= cell[1] < width


def _reconstruct_path(came_from: Dict[Cell, Cell], end: Cell) -> List[Cell]:
    """Walk the came_from chain backward from end, then reverse."""
    path = [end]
    current = end
    while current in came_from:
        current = came_from[current]
        path.append(current)

    path.reverse()
    return path


# ----- Navigator -----

class Navigator:
    def __init__(self, robot, mapper):
        # robot: started Robot instance (same one used during exploration)
        # mapper: Mapper instance, post-exploration
        self.robot = robot
        self.mapper = mapper

        self._lock = threading.Lock()
        self._state = NavState.IDLE
        self._path: List[Cell] = []
        self._goal: Optional[Cell] = None
        self._progress = 0.0
        self._replan_count = 0

        self._collision_flag = False

    # ----- Collision callback (runs on robot.py's event thread) -----

    def _on_collision(self, _api_ref):
        """
        An unexpected collision means the map was wrong: a cell we thought
        was free is actually a wall. Mark it and trigger a replan.
        """
        # Robot._dispatch_collision already debounced and locked the pose
        # for collision_position_lock_s, so robot.get_pose() returns the
        # impact-time pose.
        pose = self.robot.get_pose()
        mark_collision_wall(self.mapper, pose)
        self.robot.pin_pose(pose.x, pose.y)

        with self._lock:
            self._collision_flag = True

    def _consume_collision_flag(self) -> bool:
        with self._lock:
            hit = self._collision_flag
            self._collision_flag = False
        return hit

    # ----- Driving primitives -----

    def _face(self, heading_deg: float):
        """Set heading and pause so the Sphero finishes turning in place."""
        self.robot.set_heading(heading_deg)
        time.sleep(ROTATION_SETTLE_S)

    def _drive_to_waypoint(self, cell: Cell) -> DriveResult:
        """Rotate toward cell and drive one cell's worth of distance."""
        target_x, target_y = self.mapper.cell_to_world(cell)

        # Aim at the waypoint
        pose = self.robot.get_pose()
        desired_heading = heading_toward(pose.x, pose.y, target_x, target_y)
        self._face(desired_heading)

        # Clear any stale flag, then drive one cell
        self._consume_collision_flag()
        pose_before = self.robot.get_pose()
        self.robot.move_forward(CELL_SIZE_CM)

        if self._consume_collision_flag():
            return DriveResult.COLLIDED

        # Silent-grinding guard: move_forward can return claiming success even
        # when the Sphero physically didn't move (gentle wall contact too soft
        # to fire the accelerometer collision). Compare pose before/after; if
        # progress is below half a cell, treat as a collision.
        pose_after = self.robot.get_pose()
        dx = pose_after.x - pose_before.x
        dy = pose_after.y - pose_before.y
        leg_progress = math.hypot(dx, dy)
        if leg_progress < MIN_LEG_PROGRESS_CM:
            # The collision callback didn't fire, so we have to mark the wall
            # and pin the pose ourselves -- otherwise the next replan will hit
            # the same silent grind on the same cell forever.
            mark_collision_wall(self.mapper, pose_after)
            self.robot.pin_pose(pose_after.x, pose_after.y)
            return DriveResult.COLLIDED
        return DriveResult.ARRIVED

    def _current_cell(self) -> Cell:
        pose = self.robot.get_pose()
        return self.mapper.world_to_cell(pose.x, pose.y)

    # ----- Public API -----

    def navigate_to(self, goal_cell: Cell) -> bool:
        """
        Plan a path to goal_cell and drive it. Returns True on arrival,
        False on planning failure or exhausted replan attempts.
        """
        with self._lock:
            self._goal = goal_cell
            self._replan_count = 0
            self._progress = 0.0

        # Take over the collision callback for the navigation phase
        self.robot.set_collision_callback(self._on_collision)

        for attempt in range(MAX_PLAN_ATTEMPTS):
            # Plan from wherever we are right now
            with self._lock:
                self._state = NavState.PLANNING

            start_cell = self._current_cell()
            plan = plan_path(self.mapper, start_cell, goal_cell)

            if not plan.success:
                # Map says no path exists -- no point in replanning
                with self._lock:
                    self._state = NavState.FAILED
                return False

            with self._lock:
                self._path = plan.path
                self._state = NavState.DRIVING

            # Execute the plan
            self.robot.unpin_pose()
            result = self._follow_path(plan.path)

            if result == DriveResult.ARRIVED:
                with self._lock:
                    self._state = NavState.ARRIVED
                    self._progress = 1.0
                return True

            # Collision: mapper was updated in the callback; loop to replan
            with self._lock:
                self._replan_count += 1

        # Used up all attempts without arriving
        with self._lock:
            self._state = NavState.FAILED
        return False

    def _follow_path(self, path: List[Cell]) -> DriveResult:
        """Visit each waypoint in order. Return COLLIDED on the first hit."""
        # path[0] is our current cell; drive through path[1:] in order
        waypoints = path[1:]
        total = len(waypoints)

        if total == 0:
            return DriveResult.ARRIVED  # already at the goal

        for idx, waypoint in enumerate(waypoints, start=1):
            if self._drive_to_waypoint(waypoint) == DriveResult.COLLIDED:
                return DriveResult.COLLIDED

            # Update progress for the UI (1/total after first waypoint, etc.)
            with self._lock:
                self._progress = idx / total

        return DriveResult.ARRIVED

    # ----- UI introspection -----

    def snapshot(self) -> NavSnapshot:
        """Thread-safe snapshot for ui.py to render path overlays."""
        with self._lock:
            return NavSnapshot(
                state=self._state,
                # Shallow copy is enough since Cells are immutable tuples
                current_path=list(self._path),
                goal=self._goal,
                progress=self._progress,
                replan_count=self._replan_count,
            )