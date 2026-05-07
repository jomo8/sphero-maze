"""
explore.py -- Frontier-based maze exploration for a Sphero robot.

The Explorer repeatedly selects reachable frontier cells, plans to them
with A*, and drives those paths one cell at a time. Cells the robot rolls
over are marked free in the Mapper; collision points are marked occupied.

The Explorer drives the Sphero through the Robot wrapper from robot.py,
so collision detection, pose tracking, and stop semantics stay in one
place. Pass a started Robot (i.e. one already inside its context manager
or one that has had Robot.start() called) into the constructor.

Expected mapper interface (see mapping.py):
    mark_free(cell)                    -- cell was traversed
    mark_occupied(cell)                -- cell contains a wall
    world_to_cell(x_cm, y_cm) -> cell  -- (row, col) tuple
    coverage() -> float                -- fraction classified, 0.0 to 1.0

heading_toward() is exported as a module-level helper for navigation.py
even though the Explorer itself no longer plans toward a heading.
"""

import math
import threading
import time
from dataclasses import dataclass
from enum import Enum, auto
from typing import Optional, Tuple

from mapping import CELL_SIZE_CM
from robot import Pose, Robot


# --- Tuning constants (calibrate these for your robot and maze) ---

ROTATION_SETTLE_S = 0.3            # pause after set_heading so it takes effect
POSE_SAMPLE_INTERVAL_S = 0.05      # 20 Hz pose polling
ROBOT_RADIUS_CM = 3.5              # ~half the Sphero's diameter

# Stall detection -- catches the case where the Sphero is grinding gently
# against a wall hard enough to stop moving but not hard enough to trip the
# accelerometer-based collision detector. If the robot fails to move
# STALL_DISTANCE_CM within STALL_TIMEOUT_S, treat it as a soft collision.
STALL_TIMEOUT_S = 2.0
STALL_DISTANCE_CM = 2.0

IDLE_RETRY_INTERVAL_S = 1.0
MAX_FRONTIER_COLLISIONS = 2


Cell = Tuple[int, int]


def heading_toward(from_x: float, from_y: float, to_x: float, to_y: float) -> float:
    """Heading in degrees from one world point to another."""
    dx = to_x - from_x
    dy = to_y - from_y

    # atan2(dx, dy) because heading=0 points +y and CW is positive
    heading_rad = math.atan2(dx, dy)
    return math.degrees(heading_rad) % 360


def mark_collision_wall(mapper, pose: Pose) -> Cell:
    """Mark the cell directly in front of the robot as occupied.

    The Sphero's center sits inside its own cell at the moment of impact,
    so projecting forward by less than a full cell width can round back
    onto the robot's cell -- which then gets re-marked FREE on the next
    tick. Instead we snap to the cardinal neighbor that best matches the
    robot's heading. With explore's bonk-and-turn (always axis-aligned)
    and navigation's 4-connected paths, "in front" is unambiguous.

    Used by both Explorer (during exploration) and Navigator (during
    follow-the-plan replans) so the impact-point estimate stays consistent.
    """
    heading_rad = math.radians(pose.heading)

    # Sphero convention: heading 0 points +y, clockwise is positive.
    # Mapper convention: pose_x -> row offset, pose_y -> col offset.
    forward_x = math.sin(heading_rad)
    forward_y = math.cos(heading_rad)

    # Pick the cardinal neighbor whose direction best matches the heading.
    if abs(forward_x) > abs(forward_y):
        drow = 1 if forward_x > 0 else -1
        dcol = 0
    else:
        drow = 0
        dcol = 1 if forward_y > 0 else -1

    robot_cell = mapper.world_to_cell(pose.x, pose.y)
    impact_cell = (robot_cell[0] + drow, robot_cell[1] + dcol)
    mapper.mark_occupied(impact_cell)
    return impact_cell


from navigation import plan_path


class ExploreState(Enum):
    IDLE = auto()
    SEEKING = auto()
    RECOVERING = auto()
    DONE = auto()


class DriveResult(Enum):
    ARRIVED = auto()
    COLLIDED = auto()
    TIMED_OUT = auto()


@dataclass
class ExplorerSnapshot:
    """Thread-safe snapshot of explorer state for the UI."""
    pose: Pose
    state: ExploreState
    collision_count: int
    distance_cm: float
    target_cell: Optional[Cell]
    coverage: float
    # Most recent collision (real or stall-detected); the UI flashes this cell.
    last_collision_cell: Optional[Cell]
    last_collision_age_s: float  # seconds since last collision; math.inf if none


class Explorer:
    def __init__(self, robot: Robot, mapper):
        # robot is a started Robot wrapper (see robot.py).
        # Robot owns the speed, collision config, and event dispatch -- the
        # Explorer never mutates those.
        # mapper follows the interface in this module's docstring.
        self.robot = robot
        self.mapper = mapper

        # Shared state -- all reads/writes go through self._lock
        self._lock = threading.Lock()
        self._state = ExploreState.IDLE
        self._target_cell: Optional[Cell] = None

        self._collision_count = 0
        self._collision_flag = False
        # Most recent collision impact cell + monotonic timestamp, used by
        # the UI to flash a red marker on the most recently hit wall cell.
        self._last_collision_cell: Optional[Cell] = None
        self._last_collision_time: float = 0.0

        self._start_time = 0.0

        # Odometry is integrated from get_pose() samples rather than pulled
        # from the distance sensor, so the snapshot stays accurate even if
        # the sensor is unavailable.
        self._distance_traveled_cm = 0.0
        self._last_tracked_pose: Optional[Pose] = None
        self._stop_event = threading.Event()

    # ----- Setup -----

    def register(self):
        """Install our collision callback on the Robot. Call once.

        Robot.start() already configured collision detection, set heading
        to 0, and registered its own dispatcher. We just plug our handler
        into that dispatcher; nothing else needs touching.
        """
        self.robot.set_collision_callback(self._on_collision)

    def request_stop(self) -> None:
        self._stop_event.set()

    # ----- Pose and distance (from Sphero's built-in encoders) -----

    def get_pose(self) -> Pose:
        # Robot.get_pose() raises if the locator hasn't produced data yet.
        # Treat that as "still at origin" so callers can run through startup.
        try:
            return self.robot.get_pose()
        except RuntimeError:
            return Pose(x=0.0, y=0.0, heading=0.0)

    def distance_traveled(self) -> float:
        """Total distance driven since exploration started, in centimeters.

        Integrated from get_pose() samples taken inside the drive loop.
        """
        with self._lock:
            return self._distance_traveled_cm

    def _integrate_distance(self, pose: Pose) -> None:
        """Fold a new pose sample into the running odometry total."""
        with self._lock:
            if self._last_tracked_pose is not None:
                dx = pose.x - self._last_tracked_pose.x
                dy = pose.y - self._last_tracked_pose.y
                self._distance_traveled_cm += math.hypot(dx, dy)
            self._last_tracked_pose = pose

    # ----- Collision handling -----

    def _on_collision(self, _api_ref):
        """Runs on the Sphero's event thread. Keep it short and lock-guarded.

        Robot._dispatch_collision already debounces by collision_cooldown_s
        before we get here, so we don't reapply our own cooldown -- we just
        record the hit.
        """
        with self._lock:
            self._collision_count += 1
            self._collision_flag = True

    def _check_collision_flag(self) -> bool:
        """Atomically read-and-clear the flag, and record the impact cell."""
        with self._lock:
            hit = self._collision_flag
            self._collision_flag = False

        if not hit:
            return False

        impact_cell = mark_collision_wall(self.mapper, self.get_pose())
        with self._lock:
            self._last_collision_cell = impact_cell
            self._last_collision_time = time.monotonic()
        return True

    # ----- Low-level movement primitives -----

    def _rotate_to(self, heading_deg: float):
        # Robot.set_heading already normalizes mod 360 internally
        self.robot.set_heading(heading_deg)

        # Give the internal gimbal time to settle before the next command
        time.sleep(ROTATION_SETTLE_S)

    def _pick_frontier(self) -> Optional[Cell]:
        frontiers = self.mapper.get_frontiers()
        if not frontiers:
            return None

        pose = self.get_pose()
        current_cell = self.mapper.world_to_cell(pose.x, pose.y)

        best_target: Optional[Cell] = None
        best_path_len: Optional[int] = None
        for frontier in frontiers:
            plan = plan_path(self.mapper, current_cell, frontier)
            if not plan.success or not plan.path:
                continue
            path_len = len(plan.path)
            if best_path_len is None or path_len < best_path_len:
                best_path_len = path_len
                best_target = frontier
        return best_target

    def _drive_along_path(self, path) -> DriveResult:
        waypoints = path[1:]
        if not waypoints:
            return DriveResult.ARRIVED

        for waypoint in waypoints:
            if self._stop_event.is_set():
                self.robot.stop()
                return DriveResult.TIMED_OUT

            target_x, target_y = self.mapper.cell_to_world(waypoint)
            pose = self.get_pose()
            desired_heading = heading_toward(pose.x, pose.y, target_x, target_y)
            self.robot.set_heading(desired_heading)
            time.sleep(ROTATION_SETTLE_S)

            # Clear stale collision flag from a prior segment before driving.
            self._check_collision_flag()

            segment_state = {"error": None}

            def _move_one_cell():
                try:
                    self.robot.move_forward(CELL_SIZE_CM)
                except RuntimeError as exc:
                    segment_state["error"] = exc

            drive_thread = threading.Thread(target=_move_one_cell, daemon=True)
            drive_thread.start()

            start_pose = self.get_pose()
            self.mapper.mark_free(self.mapper.world_to_cell(start_pose.x, start_pose.y))
            with self._lock:
                self._last_tracked_pose = start_pose

            stall_anchor_pose = start_pose
            stall_anchor_time = time.time()

            while drive_thread.is_alive():
                if self._stop_event.is_set():
                    self.robot.stop()
                    drive_thread.join(timeout=1.0)
                    return DriveResult.TIMED_OUT

                if self._check_collision_flag():
                    self.robot.stop()
                    drive_thread.join(timeout=1.0)
                    return DriveResult.COLLIDED

                pose = self.get_pose()
                self._integrate_distance(pose)
                self.mapper.mark_free(self.mapper.world_to_cell(pose.x, pose.y))

                moved = math.hypot(
                    pose.x - stall_anchor_pose.x,
                    pose.y - stall_anchor_pose.y,
                )
                if moved > STALL_DISTANCE_CM:
                    stall_anchor_pose = pose
                    stall_anchor_time = time.time()
                elif time.time() - stall_anchor_time > STALL_TIMEOUT_S:
                    impact_cell = mark_collision_wall(self.mapper, pose)
                    with self._lock:
                        self._collision_count += 1
                        self._last_collision_cell = impact_cell
                        self._last_collision_time = time.monotonic()
                    self.robot.stop()
                    drive_thread.join(timeout=1.0)
                    return DriveResult.COLLIDED

                time.sleep(POSE_SAMPLE_INTERVAL_S)

            drive_thread.join(timeout=1.0)

            if segment_state["error"] is not None:
                return DriveResult.TIMED_OUT

            pose = self.get_pose()
            self._integrate_distance(pose)
            self.mapper.mark_free(self.mapper.world_to_cell(pose.x, pose.y))

            if self._check_collision_flag():
                return DriveResult.COLLIDED

        return DriveResult.ARRIVED

    # ----- Main exploration loop -----

    def run(self):
        """Frontier-based exploration. Blocking; run from a thread."""
        self._stop_event.clear()
        self._start_time = time.time()
        with self._lock:
            self._state = ExploreState.SEEKING
            self._target_cell = None

        while not self._stop_event.is_set():
            target = self._pick_frontier()
            if target is None:
                with self._lock:
                    self._target_cell = None
                time.sleep(IDLE_RETRY_INTERVAL_S)
                continue

            with self._lock:
                self._target_cell = target

            collisions_on_target = 0
            arrived = False
            while (
                not arrived
                and collisions_on_target < MAX_FRONTIER_COLLISIONS
                and not self._stop_event.is_set()
            ):
                pose = self.get_pose()
                current_cell = self.mapper.world_to_cell(pose.x, pose.y)
                plan = plan_path(self.mapper, current_cell, target)
                if not plan.success:
                    break

                result = self._drive_along_path(plan.path)
                if result == DriveResult.ARRIVED:
                    arrived = True
                elif result == DriveResult.COLLIDED:
                    collisions_on_target += 1
                else:
                    break

        self.robot.stop()
        with self._lock:
            self._state = ExploreState.DONE
            self._target_cell = None

    # ----- UI introspection -----

    def snapshot(self) -> ExplorerSnapshot:
        """Thread-safe snapshot for ui.py to render."""
        with self._lock:
            state = self._state
            target = self._target_cell
            collisions = self._collision_count
            last_cell = self._last_collision_cell
            last_time = self._last_collision_time

        if last_cell is None:
            age = math.inf
        else:
            age = time.monotonic() - last_time

        return ExplorerSnapshot(
            pose=self.get_pose(),
            state=state,
            collision_count=collisions,
            distance_cm=self.distance_traveled(),
            target_cell=target,
            coverage=self.mapper.coverage(),
            last_collision_cell=last_cell,
            last_collision_age_s=age,
        )
