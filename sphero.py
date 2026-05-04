from spherov2 import scanner
from spherov2.sphero_edu import SpheroEduAPI, EventType
from spherov2.commands.sensor import CollisionDetectionMethods
import pygame
import threading
import time

toy = scanner.find_toy()

with SpheroEduAPI(toy) as api:
    battery_voltage = toy.get_battery_voltage()
    battery_percentage = max(0, min(100, round((battery_voltage / 4.2) * 100)))
    print(f"Battery: {battery_percentage}%", flush=True)

    toy.configure_collision_detection(
        CollisionDetectionMethods.ACCELEROMETER_BASED_WITH_EXTRA_FILTERING,
        70,
        90,
        40,
        60,
        1,
    )
    print("Collision sensitivity tuned for slower driving", flush=True)

    collision_state = {
        'count': 0,
        'last_collision_time': 0.0,
    }
    collision_lock = threading.Lock()

    COLLISION_COOLDOWN = 0.4
    COLLISION_FLASH_SECONDS = 0.4

    def handle_collision(api_ref):
        now = time.time()
        with collision_lock:
            if now - collision_state['last_collision_time'] < COLLISION_COOLDOWN:
                return

            collision_state['last_collision_time'] = now
            collision_state['count'] += 1
            count = collision_state['count']

        print(f"Collision #{count}!", flush=True)

    api.set_heading(0)
    api.register_event(EventType.on_collision, handle_collision)

    pygame.init()
    screen = pygame.display.set_mode((720, 420))
    pygame.display.set_caption("Sphero Controller")
    font_large = pygame.font.SysFont(None, 54)
    font_small = pygame.font.SysFont(None, 30)
    clock = pygame.time.Clock()

    running = True
    speed = 55

    try:
        while running:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    if event.key in (pygame.K_ESCAPE, pygame.K_q):
                        running = False
                    elif event.key == pygame.K_UP:
                        api.set_speed(speed)
                    elif event.key == pygame.K_DOWN:
                        api.set_heading(api.get_heading() + 180)
                        api.set_speed(speed)
                    elif event.key == pygame.K_LEFT:
                        api.set_heading(api.get_heading() - 45)
                    elif event.key == pygame.K_RIGHT:
                        api.set_heading(api.get_heading() + 45)
                elif event.type == pygame.KEYUP:
                    if event.key in (pygame.K_UP, pygame.K_DOWN):
                        api.set_speed(0)

            with collision_lock:
                collision_count = collision_state['count']
                seconds_since_collision = time.time() - collision_state['last_collision_time']

            flash = seconds_since_collision < COLLISION_FLASH_SECONDS
            background = (120, 18, 18) if flash else (16, 20, 28)
            screen.fill(background)

            # title = font_large.render("Sphero Control", True, (240, 240, 240))
            # battery = font_small.render(f"Battery: {battery_percentage}%", True, (190, 220, 255))
            collisions = font_large.render(f"Collisions: {collision_count}", True, (255, 230, 120))
            # controls = font_small.render("Arrow keys to drive, Esc/Q to quit", True, (210, 210, 210))

            # screen.blit(title, (30, 25))
            # screen.blit(battery, (30, 95))
            screen.blit(collisions, (30, 170))
            # screen.blit(controls, (30, 360))

            pygame.display.flip()
            clock.tick(60)
    finally:
        api.set_speed(0)
        pygame.quit()
