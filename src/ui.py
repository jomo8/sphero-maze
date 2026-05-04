import math
import threading
from typing import Optional

import pygame

from robot import Pose, Robot


WINDOW_WIDTH = 900
WINDOW_HEIGHT = 640
MAP_LEFT = 220
MAP_TOP = 20
MAP_WIDTH = WINDOW_WIDTH - MAP_LEFT - 20
MAP_HEIGHT = WINDOW_HEIGHT - 40
CM_TO_PX = 4.0
TURN_STEP_DEG = 90.0
WALL_LENGTH_PX = 16
WALL_LENGTH_CM = WALL_LENGTH_PX / CM_TO_PX
WALL_FORWARD_OFFSET_CM = 4.0


def _world_to_screen(x_cm: float, y_cm: float):
    center_x = MAP_LEFT + MAP_WIDTH // 2
    center_y = MAP_TOP + MAP_HEIGHT // 2
    screen_x = int(round(center_x + x_cm * CM_TO_PX))
    screen_y = int(round(center_y - y_cm * CM_TO_PX))
    return screen_x, screen_y


def run_ui():
    state_lock = threading.Lock()
    collision_walls: list[tuple[float, float, float]] = []
    latest_pose: Optional[Pose] = None

    def handle_collision(_):
        nonlocal latest_pose
        with state_lock:
            if latest_pose is not None:
                collision_walls.append((latest_pose.x, latest_pose.y, latest_pose.heading))

    with Robot(handle_collision=handle_collision) as robot:
        pygame.init()
        screen = pygame.display.set_mode((WINDOW_WIDTH, WINDOW_HEIGHT))
        pygame.display.set_caption("Robot Collision Map")
        font = pygame.font.SysFont(None, 30)
        small_font = pygame.font.SysFont(None, 24)
        clock = pygame.time.Clock()

        running = True
        forward_thread_state = {"thread": None}
        move_error = {"message": ""}

        def run_continuous_forward():
            try:
                robot.move_forward(0)
            except Exception as exc:
                move_error["message"] = str(exc)

        def start_continuous_forward():
            forward_thread = forward_thread_state["thread"]
            if forward_thread is not None and forward_thread.is_alive():
                return
            move_error["message"] = ""
            new_thread = threading.Thread(target=run_continuous_forward, daemon=True)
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
                            robot.turn_left(TURN_STEP_DEG)
                        elif event.key == pygame.K_RIGHT:
                            robot.turn_right(TURN_STEP_DEG)
                    elif event.type == pygame.KEYUP:
                        if event.key in (pygame.K_UP, pygame.K_DOWN):
                            robot.stop()

                pose_text = "x: -- cm   y: -- cm"
                heading_text = "heading: -- deg"
                try:
                    pose = robot.get_pose()
                    pose_text = f"x: {pose.x:.1f} cm   y: {pose.y:.1f} cm"
                    heading_text = f"heading: {pose.heading:.1f} deg"
                    with state_lock:
                        latest_pose = pose
                        walls_snapshot = list(collision_walls)
                except RuntimeError:
                    with state_lock:
                        walls_snapshot = list(collision_walls)

                screen.fill((18, 21, 28))

                pygame.draw.rect(screen, (30, 35, 46), (MAP_LEFT, MAP_TOP, MAP_WIDTH, MAP_HEIGHT))
                pygame.draw.rect(screen, (70, 80, 104), (MAP_LEFT, MAP_TOP, MAP_WIDTH, MAP_HEIGHT), 1)

                origin_x, origin_y = _world_to_screen(0.0, 0.0)
                pygame.draw.line(screen, (55, 63, 82), (MAP_LEFT, origin_y), (MAP_LEFT + MAP_WIDTH, origin_y), 1)
                pygame.draw.line(screen, (55, 63, 82), (origin_x, MAP_TOP), (origin_x, MAP_TOP + MAP_HEIGHT), 1)

                for cx, cy, heading_deg in walls_snapshot:
                    heading_rad = math.radians(heading_deg)
                    forward_x = math.sin(heading_rad)
                    forward_y = math.cos(heading_rad)
                    wall_center_x = cx + forward_x * WALL_FORWARD_OFFSET_CM
                    wall_center_y = cy + forward_y * WALL_FORWARD_OFFSET_CM

                    # Wall is perpendicular to robot heading at impact.
                    tangent_x = math.cos(heading_rad)
                    tangent_y = -math.sin(heading_rad)
                    half_len_cm = WALL_LENGTH_CM / 2.0

                    start_world_x = wall_center_x - tangent_x * half_len_cm
                    start_world_y = wall_center_y - tangent_y * half_len_cm
                    end_world_x = wall_center_x + tangent_x * half_len_cm
                    end_world_y = wall_center_y + tangent_y * half_len_cm

                    start = _world_to_screen(start_world_x, start_world_y)
                    end = _world_to_screen(end_world_x, end_world_y)

                    sx, sy = start
                    ex, ey = end
                    if (
                        MAP_LEFT <= sx <= MAP_LEFT + MAP_WIDTH
                        and MAP_TOP <= sy <= MAP_TOP + MAP_HEIGHT
                        and MAP_LEFT <= ex <= MAP_LEFT + MAP_WIDTH
                        and MAP_TOP <= ey <= MAP_TOP + MAP_HEIGHT
                    ):
                        pygame.draw.line(screen, (230, 72, 72), start, end, 3)

                if "pose" in locals():
                    rx, ry = _world_to_screen(pose.x, pose.y)
                    if MAP_LEFT <= rx <= MAP_LEFT + MAP_WIDTH and MAP_TOP <= ry <= MAP_TOP + MAP_HEIGHT:
                        pygame.draw.circle(screen, (110, 230, 160), (rx, ry), 6)

                info_title = font.render("Live Pose", True, (230, 235, 245))
                info_pose = small_font.render(pose_text, True, (180, 220, 255))
                info_heading = small_font.render(heading_text, True, (180, 220, 255))
                info_collisions = small_font.render(f"collisions: {len(walls_snapshot)}", True, (245, 230, 120))

                screen.blit(info_title, (20, 30))
                screen.blit(info_pose, (20, 72))
                screen.blit(info_heading, (20, 102))
                screen.blit(info_collisions, (20, 132))

                if move_error["message"]:
                    error_surface = small_font.render(f"move error: {move_error['message']}", True, (255, 130, 130))
                    screen.blit(error_surface, (20, 212))

                pygame.display.flip()
                clock.tick(60)
        finally:
            robot.stop()
            forward_thread = forward_thread_state["thread"]
            if forward_thread is not None and forward_thread.is_alive():
                forward_thread.join(timeout=0.5)
            pygame.quit()


if __name__ == "__main__":
    run_ui()
