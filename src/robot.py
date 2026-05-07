import time
import threading
from dataclasses import dataclass
from typing import Callable, Optional

import pygame
from spherov2 import scanner
from spherov2.sphero_edu import SpheroEduAPI, EventType
from spherov2.commands.sensor import CollisionDetectionMethods


@dataclass(frozen=True)
class CollisionConfig:
    method: CollisionDetectionMethods = CollisionDetectionMethods.ACCELEROMETER_BASED_WITH_EXTRA_FILTERING
    x_threshold: int = 50
    y_threshold: int = 65
    x_speed: int = 40
    y_speed: int = 60
    dead_time: int = 1


DEFAULT_COLLISION_CONFIG = CollisionConfig()


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    heading: float


class Robot:
    def __init__(
        self,
        speed: int = 45,
        collision_config: Optional[CollisionConfig] = None,
        handle_collision: Optional[Callable[[SpheroEduAPI], None]] = None,
        collision_cooldown_s: float = 0.4,
        collision_position_lock_s: float = 1.0,
    ):
        self.toy = scanner.find_toy()
        self.api = SpheroEduAPI(self.toy)
        self.speed = speed
        self.collision_config = collision_config or DEFAULT_COLLISION_CONFIG

        self._collision_callback = handle_collision or self._default_handle_collision
        self._started = False
        self._heading_deg = 0.0
        self._x = 0.0
        self._y = 0.0
        self._origin_x = 0.0
        self._origin_y = 0.0

        self._stop_requested = threading.Event()
        self._collision_cooldown_s = max(0.0, float(collision_cooldown_s))
        self._collision_position_lock_s = max(0.0, float(collision_position_lock_s))
        self._last_collision_time = 0.0
        self._collision_lock = threading.Lock()
        self._pose_lock_until = 0.0
        self._locked_x = 0.0
        self._locked_y = 0.0
        self._pose_pinned = False
        self._pinned_x = 0.0
        self._pinned_y = 0.0

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

    def start(self):
        if self._started:
            return

        self.api.__enter__()
        self._started = True

        self._configure_collision_detection()
        self.api.set_heading(0)
        self.api.register_event(EventType.on_collision, self._dispatch_collision)
        self._heading_deg = 0.0

        self._origin_x = 0.0
        self._origin_y = 0.0

        time.sleep(0.05)
        self._refresh_pose_from_locator()

    def close(self):
        if not self._started:
            return
        self.stop()
        self.api.__exit__(None, None, None)
        self._started = False

    def set_collision_callback(self, callback: Optional[Callable[[SpheroEduAPI], None]]):
        self._collision_callback = callback or self._default_handle_collision

    def _configure_collision_detection(self):
        cfg = self.collision_config
        self.toy.configure_collision_detection(
            cfg.method,
            cfg.x_threshold,
            cfg.y_threshold,
            cfg.x_speed,
            cfg.y_speed,
            cfg.dead_time,
        )

    def _default_handle_collision(self, _):
        print("Collision!", flush=True)

    def _dispatch_collision(self, api_ref):
        now = time.monotonic()
        with self._collision_lock:
            if now - self._last_collision_time < self._collision_cooldown_s:
                return
            self._last_collision_time = now

            location = self.api.get_location()
            if location is not None:
                self._x = float(location["x"]) - self._origin_x
                self._y = float(location["y"]) - self._origin_y

            self._locked_x = self._x
            self._locked_y = self._y
            self._pose_lock_until = now + self._collision_position_lock_s

        # Stop active movement so the robot does not continue through a detected wall.
        self.stop()

        self._collision_callback(api_ref)

    def _ensure_started(self):
        if not self._started:
            raise RuntimeError("Robot.start() must be called before movement commands")

    @staticmethod
    def _normalize_heading(angle_deg: float) -> float:
        return angle_deg % 360.0

    def _refresh_pose_from_locator(self):
        if self._pose_pinned:
            self._x = self._pinned_x
            self._y = self._pinned_y
            return

        if time.monotonic() < self._pose_lock_until:
            self._x = self._locked_x
            self._y = self._locked_y
            return

        location = self.api.get_location()
        if location is None:
            raise RuntimeError("Locator data is unavailable")
        self._x = float(location["x"]) - self._origin_x
        self._y = float(location["y"]) - self._origin_y

    def pin_pose(self, x_cm: float, y_cm: float) -> None:
        """Hold get_pose() at (x_cm, y_cm) until unpin_pose() is called."""
        self._pinned_x = x_cm
        self._pinned_y = y_cm
        self._pose_pinned = True

    def unpin_pose(self) -> None:
        """Resume locator tracking while preserving the currently pinned pose."""
        if not self._pose_pinned:
            return
        location = self.api.get_location()
        if location is not None:
            self._origin_x = float(location["x"]) - self._pinned_x
            self._origin_y = float(location["y"]) - self._pinned_y
        self._x = self._pinned_x
        self._y = self._pinned_y
        self._pose_pinned = False

    def get_pose(self) -> Pose:
        self._ensure_started()
        self._refresh_pose_from_locator()
        return Pose(x=self._x, y=self._y, heading=self._heading_deg)

    def reset_pose(self):
        self._ensure_started()
        self._refresh_pose_from_locator()
        location = self.api.get_location()
        if location is not None:
            self._origin_x = float(location["x"])
            self._origin_y = float(location["y"])
        else:
            self._origin_x += self._x
            self._origin_y += self._y
        self._x = 0.0
        self._y = 0.0

    def set_heading(self, heading_deg: float):
        self._ensure_started()
        self._heading_deg = self._normalize_heading(heading_deg)
        self.api.set_heading(int(round(self._heading_deg)))

    def turn_left(self, angle_deg: float):
        self.set_heading(self._heading_deg - angle_deg)

    def turn_right(self, angle_deg: float):
        self.set_heading(self._heading_deg + angle_deg)

    def stop(self):
        if not self._started:
            return
        self._stop_requested.set()
        self.api.stop_roll(int(round(self._heading_deg)))

    def move_forward(self, distance_cm: float):
        self._ensure_started()

        self._stop_requested.clear()

        direction = 1 if distance_cm >= 0 else -1
        is_continuous_drive = distance_cm == 0

        starting_total_distance = self.api.get_distance()
        if starting_total_distance is None:
            raise RuntimeError("move_forward(distance_cm) requires distance sensor data")

        target_distance = abs(distance_cm)

        try:
            self.api.set_heading(int(round(self._heading_deg)))
            self.api.set_speed(direction * self.speed)

            start_value = float(starting_total_distance)

            while True:
                if self._stop_requested.is_set():
                    break

                if is_continuous_drive:
                    current_total_distance = self.api.get_distance()
                    if current_total_distance is None:
                        raise RuntimeError("Distance sensor data became unavailable during move_forward")
                else:
                    current_total_distance = self.api.get_distance()
                    if current_total_distance is None:
                        raise RuntimeError("Distance sensor data became unavailable during move_forward")

                    traveled = abs(float(current_total_distance) - start_value)
                    if traveled >= target_distance:
                        break
                time.sleep(0.02)
        finally:
            self.stop()

        self._refresh_pose_from_locator()


if __name__ == "__main__":
    collision_state = {"count": 0}
    collision_lock = threading.Lock()

    def handle_collision(_):
        with collision_lock:
            collision_state["count"] += 1
            count = collision_state["count"]

        print(f"Collision #{count}!", flush=True)

    with Robot(handle_collision=handle_collision) as robot:
        pygame.init()
        screen = pygame.display.set_mode((640, 320))
        pygame.display.set_caption("Sphero Controller")
        font = pygame.font.SysFont(None, 36)
        clock = pygame.time.Clock()

        running = True
        turning_step_deg = 5.0
        forward_thread_state = {"thread": None}

        def start_continuous_forward():
            forward_thread = forward_thread_state["thread"]
            if forward_thread is not None and forward_thread.is_alive():
                return
            new_thread = threading.Thread(target=robot.move_forward, args=(0,), daemon=True)
            forward_thread_state["thread"] = new_thread
            new_thread.start()

        try:
            while running:
                for event in pygame.event.get():
                    if event.type == pygame.QUIT:
                        running = False
                    elif event.type == pygame.KEYDOWN:
                        if event.key in (pygame.K_ESCAPE, pygame.K_q):
                            running = False
                        elif event.key == pygame.K_UP:
                            start_continuous_forward()
                        elif event.key == pygame.K_DOWN:
                            robot.stop()
                        elif event.key == pygame.K_LEFT:
                            robot.turn_left(turning_step_deg)
                        elif event.key == pygame.K_RIGHT:
                            robot.turn_right(turning_step_deg)
                    elif event.type == pygame.KEYUP:
                        if event.key in (pygame.K_UP, pygame.K_DOWN):
                            robot.stop()

                with collision_lock:
                    collision_count = collision_state["count"]

                try:
                    pose = robot.get_pose()
                    position_text = f"Position: x={pose.x:.1f} cm, y={pose.y:.1f} cm"
                    heading_text = f"Heading: {pose.heading:.1f} deg"
                except RuntimeError:
                    position_text = "Position: unavailable"
                    heading_text = "Heading: unavailable"

                screen.fill((20, 24, 32))
                collisions = font.render(f"Collisions: {collision_count}", True, (245, 230, 120))
                position = font.render(position_text, True, (180, 220, 255))
                heading = font.render(heading_text, True, (180, 220, 255))

                screen.blit(collisions, (20, 100))
                screen.blit(position, (20, 145))
                screen.blit(heading, (20, 190))

                pygame.display.flip()
                clock.tick(60)
        finally:
            robot.stop()
            forward_thread = forward_thread_state["thread"]
            if forward_thread is not None and forward_thread.is_alive():
                forward_thread.join(timeout=0.5)
            pygame.quit()
