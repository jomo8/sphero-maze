"""
explore.py -- Autonomous maze exploration for a Sphero robot.

Drives the Sphero through an unknown maze using collision-based sensing,
feeding free/occupied observations into a Mapper. Exploration ends when
coverage is high enough, the timeout is hit, or no frontiers remain.

The Explorer drives the Sphero through the Robot wrapper from robot.py,
so collision detection, pose tracking, and stop semantics stay in one
place. Pass a started Robot (i.e. one already inside its context manager
or one that has had Robot.start() called) into the constructor.

Expected mapper interface (see mapping.py):
    mark_free(cell)                    -- cell was traversed
    mark_occupied(cell)                -- cell contains a wall
    world_to_cell(x_cm, y_cm) -> cell  -- (row, col) tuple
    cell_to_world(cell) -> (x, y)      -- cell center in cm
    get_frontiers() -> list[cell]      -- unknown cells adjacent to free
    coverage() -> float                -- fraction classified, 0.0 to 1.0
"""

import math
import threading
import time
from dataclasses import dataclass
from enum import Enum, auto
from typing import Optional, Tuple

from robot import Pose, Robot


# --- Tuning constants (calibrate these for your robot and maze) ---

BACKUP_DISTANCE_CM = 5.0           # reverse distance after a collision
ROTATION_SETTLE_S = 0.3            # pause after set_heading so it takes effect
COLLISION_COOLDOWN_S = 0.4         # debounce window for repeat callbacks
POSE_SAMPLE_INTERVAL_S = 0.05      # 20 Hz pose polling
ARRIVAL_TOLERANCE_CM = 5.0         # "close enough" to a target cell
ROBOT_RADIUS_CM = 3.5              # ~half the Sphero's diameter
MAX_DRIVE_DURATION_S = 6.0         # abort a single drive-to-target after this
POST_COLLISION_ROTATION_DEG = 90   # CW rotation after collision (proposal Task 4)

# Stop conditions -- exploration ends when ANY of these triggers
MIN_COVERAGE = 0.85
MAX_RUNTIME_S = 300
MAX_IDLE_REPLANS = 5


Cell = Tuple[int, int]


def heading_toward(from_x: float, from_y: float, to_x: float, to_y: float) -> float:
    """Heading in degrees from one world point to another."""
    dx = to_x - from_x
    dy = to_y - from_y

    # atan2(dx, dy) because heading=0 points +y and CW is positive
    heading_rad = math.atan2(dx, dy)
    return math.degrees(heading_rad) % 360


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


class Explorer:
    def __init__(self, robot: Robot, mapper):
        # robot is a started Robot wrapper (see robot.py)
        # mapper follows the interface in this module's docstring
        self.robot = robot
        self.mapper = mapper

        # Shared state -- all reads/writes go through self._lock
        self._lock = threading.Lock()
        self._state = ExploreState.IDLE
        self._target_cell: Optional[Cell] = None

        self._collision_count = 0
        self._collision_flag = False
        self._last_collision_time = 0.0

        self._start_time = 0.0
        self._idle_replans = 0

        # Odometry is integrated from get_pose() samples rather than pulled
        # from the distance sensor, so the snapshot stays accurate even if
        # the sensor is unavailable.
        self._distance_traveled_cm = 0.0
        self._last_tracked_pose: Optional[Pose] = None

    # ----- Setup -----

    def register(self):
        """Reset heading and install the collision callback. Call once."""
        # Robot.start() already configured collision detection and registered
        # its own dispatcher; we just plug our handler into that dispatcher.
        self.robot.set_heading(0)
        self.robot.set_collision_callback(self._on_collision)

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
        """Runs on the Sphero's event thread. Keep it short and lock-guarded."""
        now = time.time()

        with self._lock:
            # Debounce: one physical hit can fire multiple callbacks
            if now - self._last_collision_time < COLLISION_COOLDOWN_S:
                return
            self._last_collision_time = now
            self._collision_count += 1
            self._collision_flag = True

    def _check_collision_flag(self) -> bool:
        """Atomically read-and-clear the flag, and record the impact cell."""
        with self._lock:
            hit = self._collision_flag
            self._collision_flag = False

        if not hit:
            return False

        # Estimate the impact cell: one robot-radius ahead of the current pose
        pose = self.get_pose()
        heading_rad = math.radians(pose.heading)

        # Sphero convention: heading 0 points +y, clockwise is positive
        impact_x = pose.x + ROBOT_RADIUS_CM * math.sin(heading_rad)
        impact_y = pose.y + ROBOT_RADIUS_CM * math.cos(heading_rad)

        impact_cell = self.mapper.world_to_cell(impact_x, impact_y)
        self.mapper.mark_occupied(impact_cell)
        return True

    # ----- Low-level movement primitives -----

    def _stop(self):
        self.robot.stop()

    def _rotate_to(self, heading_deg: float):
        self.robot.set_heading(heading_deg % 360)

        # Give the internal gimbal time to settle before the next command
        time.sleep(ROTATION_SETTLE_S)

    def _rotate_by(self, delta_deg: float):
        new_heading = self.get_pose().heading + delta_deg
        self._rotate_to(new_heading)

    def _continuous_drive(self) -> None:
        """
        Body of the drive-worker thread. Runs Robot.move_forward(0), which
        rolls forward at Robot.speed until either:
          * Robot._dispatch_collision fires and calls Robot.stop()
            (collision stops the motors and trips _stop_requested), or
          * the explorer thread calls self.robot.stop() itself (arrival
            or timeout).
        """
        try:
            self.robot.move_forward(0)
        except RuntimeError:
            # Locator/distance sensor can blink out during teardown; swallow
            # and let the explorer loop handle it via its own timeout.
            pass

    def _backup(self) -> None:
        """Reverse a short distance without changing our final heading."""
        # Robot.move_forward handles negative distances by rolling backward
        # while keeping the heading pinned, so there's no need to flip 180.
        try:
            self.robot.move_forward(-BACKUP_DISTANCE_CM)
        except RuntimeError:
            # Best effort: if the distance sensor is missing we just skip
            # the backup and let the recovery rotation still happen.
            pass

    def _recover_from_collision(self):
        """Proposal Task 4: backup, rotate 90° CW, then let run() replan."""
        with self._lock:
            self._state = ExploreState.RECOVERING

        self._backup()
        self._rotate_by(POST_COLLISION_ROTATION_DEG)

    # ----- Target selection and navigation -----

    def _choose_next_target(self) -> Optional[Cell]:
        """Nearest frontier cell by Manhattan distance, or None if we're done."""
        frontiers = self.mapper.get_frontiers()
        if not frontiers:
            return None

        pose = self.get_pose()
        current = self.mapper.world_to_cell(pose.x, pose.y)

        def manhattan(cell: Cell) -> int:
            return abs(cell[0] - current[0]) + abs(cell[1] - current[1])

        return min(frontiers, key=manhattan)

    def _heading_toward(self, target_xy: Tuple[float, float]) -> float:
        """Heading in degrees from the current pose to a world-frame point."""
        pose = self.get_pose()
        return heading_toward(pose.x, pose.y, target_xy[0], target_xy[1])

    def _drive_toward(self, target_cell: Cell) -> DriveResult:
        """Drive straight toward target_cell until arrival, collision, or timeout."""
        target_xy = self.mapper.cell_to_world(target_cell)

        # Face the target before kicking off forward motion
        desired_heading = self._heading_toward(target_xy)
        self._rotate_to(desired_heading)

        # Clear any stale collision flag so recovery from the previous
        # segment doesn't immediately abort this one
        self._check_collision_flag()

        # Record the starting cell as traversed and reset per-drive odom seed
        start_pose = self.get_pose()
        last_cell = self.mapper.world_to_cell(start_pose.x, start_pose.y)
        self.mapper.mark_free(last_cell)
        with self._lock:
            self._last_tracked_pose = start_pose

        # Run the continuous drive on its own thread. Robot.move_forward(0)
        # blocks until a collision stops it or we call robot.stop() ourselves.
        drive_thread = threading.Thread(target=self._continuous_drive, daemon=True)
        drive_thread.start()

        result = DriveResult.TIMED_OUT
        drive_start = time.monotonic()

        try:
            while True:
                # Collision path: Robot._dispatch_collision already stopped
                # the motors, so we just record the wall and bail.
                if self._check_collision_flag():
                    result = DriveResult.COLLIDED
                    break

                pose = self.get_pose()
                self._integrate_distance(pose)

                dx = target_xy[0] - pose.x
                dy = target_xy[1] - pose.y
                if math.hypot(dx, dy) < ARRIVAL_TOLERANCE_CM:
                    result = DriveResult.ARRIVED
                    break

                if time.monotonic() - drive_start > MAX_DRIVE_DURATION_S:
                    result = DriveResult.TIMED_OUT
                    break

                # Fold any newly entered cell into the free-space map
                cell = self.mapper.world_to_cell(pose.x, pose.y)
                if cell != last_cell:
                    self.mapper.mark_free(cell)
                    last_cell = cell

                time.sleep(POSE_SAMPLE_INTERVAL_S)
        finally:
            # Make sure the drive thread exits on every path. stop() is
            # idempotent, and Robot.move_forward returns once _stop_requested
            # is set (collision path already set it for us).
            self.robot.stop()
            drive_thread.join(timeout=1.0)

        return result

    # ----- Main exploration loop -----

    def run(self):
        """Explore until a stop condition is met. Blocking; run from a thread."""
        self._start_time = time.time()

        while not self._should_stop():
            target = self._choose_next_target()

            if target is None:
                # No frontier available right now -- wait briefly and retry
                self._idle_replans += 1
                time.sleep(0.2)
                continue
            self._idle_replans = 0

            with self._lock:
                self._state = ExploreState.SEEKING
                self._target_cell = target

            result = self._drive_toward(target)

            if result == DriveResult.COLLIDED:
                self._recover_from_collision()
            # ARRIVED or TIMED_OUT: just loop back and pick a fresh frontier

        self._stop()
        with self._lock:
            self._state = ExploreState.DONE
            self._target_cell = None

    def _should_stop(self) -> bool:
        if time.time() - self._start_time > MAX_RUNTIME_S:
            return True
        if self._idle_replans >= MAX_IDLE_REPLANS:
            return True
        if self.mapper.coverage() >= MIN_COVERAGE:
            return True
        return False

    # ----- UI introspection -----

    def snapshot(self) -> ExplorerSnapshot:
        """Thread-safe snapshot for ui.py to render."""
        with self._lock:
            state = self._state
            target = self._target_cell
            collisions = self._collision_count

        return ExplorerSnapshot(
            pose=self.get_pose(),
            state=state,
            collision_count=collisions,
            distance_cm=self.distance_traveled(),
            target_cell=target,
            coverage=self.mapper.coverage(),
        )
