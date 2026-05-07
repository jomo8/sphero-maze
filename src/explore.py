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
from typing import List, Optional, Tuple

from mapping import CELL_SIZE_CM, CellClass
from robot import Pose, Robot


# --- Tuning constants (calibrate these for your robot and maze) ---

ROTATION_SETTLE_S = 0.3            # pause after set_heading so it takes effect
POSE_SAMPLE_INTERVAL_S = 0.05      # 20 Hz pose polling
ROBOT_RADIUS_CM = 3.5              # ~half the Sphero's diameter

# Stall detection -- catches the case where the Sphero is grinding gently
# against a wall hard enough to stop moving but not hard enough to trip the
# accelerometer-based collision detector. If the robot fails to move
# STALL_DISTANCE_CM within STALL_TIMEOUT_S, treat it as a soft collision.
STALL_TIMEOUT_S = 1.0
STALL_DISTANCE_CM = 1.0

IDLE_RETRY_INTERVAL_S = 1.0
MAX_FRONTIER_COLLISIONS = 2
MIN_LEG_PROGRESS_CM = 2.5
# Order matters: the picker (_pick_target_path) selects the FIRST unknown
# neighbor it finds per frontier (it breaks out of the inner loop after one
# match). Putting (0, 1) first means the Sphero prefers heading 0 (+col,
# "forward") when stepping into unknown territory, which feels natural when
# the user has placed the Sphero facing into the maze at startup.
NEIGHBOR_DELTAS = [(0, 1), (1, 0), (0, -1), (-1, 0)]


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
        self._grid_shape = mapper.snapshot().grid_shape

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
        self._last_heartbeat_time: float = 0.0
        self._last_heartbeat_pose: Optional[Pose] = None
        self._pose_unchanged_consecutive: int = 0
        self._pose_unchanged_anomaly_fired: bool = False
        self._consecutive_none_picks: int = 0
        self._none_pick_anomaly_fired: bool = False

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

    def _dbg(self, category: str, **fields) -> None:
        if self._start_time == 0.0:
            elapsed = 0.0
        else:
            elapsed = time.time() - self._start_time

        def _fmt_scalar(value) -> str:
            if value is None:
                return "None"
            if isinstance(value, bool):
                return "True" if value else "False"
            if isinstance(value, float):
                return f"{value:.1f}"
            text = str(value)
            return text.replace(" ", "_")

        def _fmt_value(value) -> str:
            if isinstance(value, tuple):
                inner = ",".join(_fmt_scalar(v) for v in value)
                return f"({inner})"
            return _fmt_scalar(value)

        body = " ".join(f"{key}={_fmt_value(value)}" for key, value in fields.items())
        print(f"[DBG t={elapsed:.1f} {category}] {body}", flush=True)

    def _maybe_heartbeat(self) -> None:
        now = time.time()
        if self._last_heartbeat_time and now - self._last_heartbeat_time < 2.0:
            return
        self._last_heartbeat_time = now

        pose = self.get_pose()
        try:
            imu_heading = self.robot.api.get_heading()
        except Exception:
            imu_heading = None
        with self._lock:
            state_name = self._state.name
            target = self._target_cell
            collisions = self._collision_count

        self._dbg(
            "HEARTBEAT",
            state=state_name,
            target=target,
            pose=(pose.x, pose.y, pose.heading),
            cmd_hdg=pose.heading,
            imu_hdg=imu_heading,
            dist_traveled=self.distance_traveled(),
            collisions=collisions,
            frontier_count=len(self.mapper.get_frontiers()),
        )

        previous_pose = self._last_heartbeat_pose
        if previous_pose is None:
            self._pose_unchanged_consecutive = 0
            self._pose_unchanged_anomaly_fired = False
        else:
            moved = math.hypot(
                pose.x - previous_pose.x,
                pose.y - previous_pose.y,
            ) > 0.5
            if moved:
                self._pose_unchanged_consecutive = 0
                self._pose_unchanged_anomaly_fired = False
            else:
                self._pose_unchanged_consecutive += 1
                if (
                    self._pose_unchanged_consecutive >= 3
                    and not self._pose_unchanged_anomaly_fired
                ):
                    self._dbg(
                        "ANOMALY",
                        pose_unchanged_for=f"{self._pose_unchanged_consecutive * 2.0:.1f}s",
                    )
                    self._pose_unchanged_anomaly_fired = True
        self._last_heartbeat_pose = pose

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

    def _pick_target_path(self) -> Optional[List[Cell]]:
        """Pick a path that ends one step beyond a frontier, in unknown territory.

        The path is [current_cell, ..., frontier_cell, unknown_neighbor]. Driving
        it puts the robot in previously-unknown territory, which is what advances
        the map.

        Returns None if no frontier is reachable or no frontier has an in-bounds
        unknown 4-neighbor.
        """
        frontiers = self.mapper.get_frontiers()
        frontiers_count = len(frontiers)
        if not frontiers:
            self._dbg("PICK", frontiers=0, reachable=0, chose=None, reason="no_frontiers")
            return None

        pose = self.get_pose()
        current_cell = self.mapper.world_to_cell(pose.x, pose.y)
        height, width = self._grid_shape

        log_per_frontier_plan = frontiers_count <= 10
        if not log_per_frontier_plan:
            self._dbg("PLAN_BATCH", count=frontiers_count)

        best_path: Optional[List[Cell]] = None
        best_frontier: Optional[Cell] = None
        best_unknown_neighbor: Optional[Cell] = None
        reachable = 0
        reachable_without_unknown = 0
        for frontier in frontiers:
            plan = plan_path(self.mapper, current_cell, frontier, inflate=False)
            if log_per_frontier_plan:
                self._dbg(
                    "PLAN",
                    **{
                        "from": current_cell,
                        "to": frontier,
                        "success": plan.success,
                        "len": len(plan.path) if plan.success else 0,
                        "expansions": plan.expansions,
                    },
                )
            if not plan.success or not plan.path:
                continue
            reachable += 1
            found_unknown_neighbor = False
            for dr, dc in NEIGHBOR_DELTAS:
                nr, nc = frontier[0] + dr, frontier[1] + dc
                if not (0 <= nr < height and 0 <= nc < width):
                    continue
                if self.mapper.classify((nr, nc)) != CellClass.UNKNOWN:
                    continue
                found_unknown_neighbor = True
                full_path = plan.path + [(nr, nc)]
                if best_path is None or len(full_path) < len(best_path):
                    best_path = full_path
                    best_frontier = frontier
                    best_unknown_neighbor = (nr, nc)
                break
            if not found_unknown_neighbor:
                reachable_without_unknown += 1

        if best_path is not None:
            self._dbg(
                "PICK",
                frontiers=frontiers_count,
                reachable=reachable,
                chose=best_frontier,
                path_len=len(best_path),
                unknown_neighbor=best_unknown_neighbor,
            )
            return best_path

        if reachable == 0:
            self._dbg(
                "PICK",
                frontiers=frontiers_count,
                reachable=0,
                chose=None,
                reason="none_reachable",
            )
            return None

        if reachable_without_unknown > 0:
            self._dbg(
                "PICK",
                frontiers=frontiers_count,
                reachable=reachable,
                chose=None,
                reason="no_unknown_neighbors",
            )
            return None

        self._dbg(
            "PICK",
            frontiers=frontiers_count,
            reachable=reachable,
            chose=None,
            reason="none_reachable",
        )
        return best_path

    def _drive_along_path(self, path) -> DriveResult:
        waypoints = path[1:]
        destination = path[-1] if path else None
        drive_start_pose = self.get_pose()
        start_time = time.time()
        self._dbg("DRIVE_START", segments=len(waypoints), destination=destination)

        if not waypoints:
            self._dbg(
                "DRIVE_END",
                result="ARRIVED",
                segments_completed=0,
                elapsed=f"{time.time() - start_time:.1f}s",
                pose_delta=(0.0, 0.0),
            )
            return DriveResult.ARRIVED

        segments_completed = 0
        for waypoint in waypoints:
            if self._stop_event.is_set():
                self.robot.stop()
                end_pose = self.get_pose()
                self._dbg(
                    "DRIVE_END",
                    result="TIMED_OUT",
                    segments_completed=segments_completed,
                    elapsed=f"{time.time() - start_time:.1f}s",
                    pose_delta=(
                        end_pose.x - drive_start_pose.x,
                        end_pose.y - drive_start_pose.y,
                    ),
                )
                return DriveResult.TIMED_OUT

            target_x, target_y = self.mapper.cell_to_world(waypoint)
            pose = self.get_pose()
            desired_heading = heading_toward(pose.x, pose.y, target_x, target_y)
            self.robot.set_heading(desired_heading)
            time.sleep(ROTATION_SETTLE_S)

            # Clear stale collision flag from a prior segment before driving.
            self._check_collision_flag()

            segment_state = {"error": None, "result": DriveResult.ARRIVED}

            def _move_one_cell():
                pose_before = self.get_pose()
                result = DriveResult.ARRIVED
                try:
                    self.robot.move_forward(CELL_SIZE_CM)
                except RuntimeError as exc:
                    segment_state["error"] = exc
                    return

                if result == DriveResult.ARRIVED:
                    pose_after = self.get_pose()
                    dx = pose_after.x - pose_before.x
                    dy = pose_after.y - pose_before.y
                    leg_progress = math.hypot(dx, dy)
                    if leg_progress < MIN_LEG_PROGRESS_CM:
                        self._dbg(
                            "ARRIVED_NO_MOTION",
                            leg_progress_cm=round(leg_progress, 2),
                            pose_before=(pose_before.x, pose_before.y),
                            pose_after=(pose_after.x, pose_after.y),
                        )
                        result = DriveResult.COLLIDED

                segment_state["result"] = result

            segment_start_time = time.time()
            overrun_logged = False
            drive_thread = threading.Thread(target=_move_one_cell, daemon=True)
            drive_thread.start()

            leg_start_pose = self.get_pose()
            self.mapper.mark_free(self.mapper.world_to_cell(leg_start_pose.x, leg_start_pose.y))
            with self._lock:
                self._last_tracked_pose = leg_start_pose

            stall_anchor_pose = leg_start_pose
            stall_anchor_time = time.time()

            while drive_thread.is_alive():
                self._maybe_heartbeat()
                if self._stop_event.is_set():
                    self.robot.stop()
                    drive_thread.join(timeout=1.0)
                    end_pose = self.get_pose()
                    self._dbg(
                        "DRIVE_END",
                        result="TIMED_OUT",
                        segments_completed=segments_completed,
                        elapsed=f"{time.time() - start_time:.1f}s",
                        pose_delta=(
                            end_pose.x - drive_start_pose.x,
                            end_pose.y - drive_start_pose.y,
                        ),
                    )
                    return DriveResult.TIMED_OUT

                if self._check_collision_flag():
                    self.robot.stop()
                    drive_thread.join(timeout=1.0)
                    end_pose = self.get_pose()
                    self._dbg(
                        "DRIVE_END",
                        result="COLLIDED",
                        segments_completed=segments_completed,
                        elapsed=f"{time.time() - start_time:.1f}s",
                        pose_delta=(
                            end_pose.x - drive_start_pose.x,
                            end_pose.y - drive_start_pose.y,
                        ),
                    )
                    return DriveResult.COLLIDED

                pose = self.get_pose()
                self._integrate_distance(pose)
                self.mapper.mark_free(self.mapper.world_to_cell(pose.x, pose.y))

                segment_elapsed = time.time() - segment_start_time
                if segment_elapsed > 5.0 and not overrun_logged:
                    self._dbg(
                        "ANOMALY",
                        drive_thread_overrun=True,
                        elapsed=f"{segment_elapsed:.1f}s",
                        expected_max="3.0s",
                    )
                    overrun_logged = True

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
                    end_pose = self.get_pose()
                    self._dbg(
                        "DRIVE_END",
                        result="COLLIDED",
                        segments_completed=segments_completed,
                        elapsed=f"{time.time() - start_time:.1f}s",
                        pose_delta=(
                            end_pose.x - drive_start_pose.x,
                            end_pose.y - drive_start_pose.y,
                        ),
                    )
                    return DriveResult.COLLIDED

                time.sleep(POSE_SAMPLE_INTERVAL_S)

            drive_thread.join(timeout=1.0)

            if segment_state["error"] is not None:
                end_pose = self.get_pose()
                self._dbg(
                    "DRIVE_END",
                    result="TIMED_OUT",
                    segments_completed=segments_completed,
                    elapsed=f"{time.time() - start_time:.1f}s",
                    pose_delta=(
                        end_pose.x - drive_start_pose.x,
                        end_pose.y - drive_start_pose.y,
                    ),
                )
                return DriveResult.TIMED_OUT

            pose = self.get_pose()
            self._integrate_distance(pose)
            self.mapper.mark_free(self.mapper.world_to_cell(pose.x, pose.y))

            if segment_state["result"] == DriveResult.COLLIDED:
                impact_cell = mark_collision_wall(self.mapper, pose)
                with self._lock:
                    self._collision_count += 1
                    self._last_collision_cell = impact_cell
                    self._last_collision_time = time.monotonic()
                end_pose = pose
                self._dbg(
                    "DRIVE_END",
                    result="COLLIDED",
                    segments_completed=segments_completed,
                    elapsed=f"{time.time() - start_time:.1f}s",
                    pose_delta=(
                        end_pose.x - drive_start_pose.x,
                        end_pose.y - drive_start_pose.y,
                    ),
                )
                return DriveResult.COLLIDED

            if self._check_collision_flag():
                end_pose = self.get_pose()
                self._dbg(
                    "DRIVE_END",
                    result="COLLIDED",
                    segments_completed=segments_completed,
                    elapsed=f"{time.time() - start_time:.1f}s",
                    pose_delta=(
                        end_pose.x - drive_start_pose.x,
                        end_pose.y - drive_start_pose.y,
                    ),
                )
                return DriveResult.COLLIDED
            segments_completed += 1

        end_pose = self.get_pose()
        self._dbg(
            "DRIVE_END",
            result="ARRIVED",
            segments_completed=segments_completed,
            elapsed=f"{time.time() - start_time:.1f}s",
            pose_delta=(
                end_pose.x - drive_start_pose.x,
                end_pose.y - drive_start_pose.y,
            ),
        )
        return DriveResult.ARRIVED

    # ----- Main exploration loop -----

    def run(self):
        """Frontier-based exploration. Blocking; run from a thread."""
        try:
            self._stop_event.clear()
            self._start_time = time.time()
            self._last_heartbeat_time = 0.0
            self._last_heartbeat_pose = None
            self._pose_unchanged_consecutive = 0
            self._pose_unchanged_anomaly_fired = False
            self._consecutive_none_picks = 0
            self._none_pick_anomaly_fired = False
            with self._lock:
                self._state = ExploreState.SEEKING
                self._target_cell = None

            while not self._stop_event.is_set():
                self._maybe_heartbeat()
                target_path = self._pick_target_path()
                if target_path is None:
                    self._consecutive_none_picks += 1
                    if (
                        self._consecutive_none_picks >= 10
                        and not self._none_pick_anomaly_fired
                    ):
                        self._dbg(
                            "ANOMALY",
                            pick_returned_none_consecutively=self._consecutive_none_picks,
                        )
                        self._none_pick_anomaly_fired = True
                    with self._lock:
                        self._target_cell = None
                    time.sleep(IDLE_RETRY_INTERVAL_S)
                    continue
                else:
                    self._consecutive_none_picks = 0
                    self._none_pick_anomaly_fired = False

                destination = target_path[-1]
                with self._lock:
                    self._target_cell = destination

                collisions_on_target = 0
                arrived = False
                while (
                    not arrived
                    and collisions_on_target < MAX_FRONTIER_COLLISIONS
                    and not self._stop_event.is_set()
                ):
                    self._maybe_heartbeat()
                    # Replan from current pose, but keep the same destination.
                    # We plan to the frontier (target_path[-2]) and re-append the
                    # destination, so the new path reflects any walls discovered
                    # since the original pick.
                    pose = self.get_pose()
                    current_cell = self.mapper.world_to_cell(pose.x, pose.y)
                    frontier_cell = target_path[-2]
                    plan = plan_path(self.mapper, current_cell, frontier_cell, inflate=False)
                    self._dbg(
                        "PLAN",
                        **{
                            "from": current_cell,
                            "to": frontier_cell,
                            "success": plan.success,
                            "len": len(plan.path) if plan.success else 0,
                            "expansions": plan.expansions,
                        },
                    )
                    if not plan.success:
                        break

                    driveable_path = plan.path + [destination]
                    result = self._drive_along_path(driveable_path)
                    if result == DriveResult.ARRIVED:
                        arrived = True
                    elif result == DriveResult.COLLIDED:
                        collisions_on_target += 1
                    else:
                        break  # TIMED_OUT (stop event)

                if collisions_on_target >= MAX_FRONTIER_COLLISIONS:
                    self._dbg(
                        "ANOMALY",
                        target_dropped=True,
                        frontier=destination,
                        collisions_on_target=collisions_on_target,
                    )

            self.robot.stop()
            with self._lock:
                self._state = ExploreState.DONE
                self._target_cell = None
        except Exception as exc:
            self._dbg(
                "ANOMALY",
                worker_exception=True,
                type=type(exc).__name__,
                msg=str(exc),
            )
            raise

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
