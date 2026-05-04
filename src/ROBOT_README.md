# Robot API Guide (`src/robot.py`)

This document explains how to use the `Robot` class from other classes/modules.

## Purpose

`Robot` wraps `spherov2` control and sensor APIs into a simpler interface for:

- movement (`move_forward`, `turn_left`, `turn_right`, `stop`)
- pose tracking (`x`, `y`, `heading`)
- collision handling with cooldown and temporary pose locking

## Main Components

### `CollisionConfig`

Dataclass for collision detection tuning.

Fields:

- `method`: Sphero collision detection method
- `x_threshold`, `y_threshold`: impact sensitivity thresholds
- `x_speed`, `y_speed`: speed thresholds for collision detection
- `dead_time`: minimum interval used by firmware collision detector

Default config is stored in `DEFAULT_COLLISION_CONFIG`.

### `Pose`

Dataclass returned by `get_pose()`.

Fields:

- `x` (cm): right (+) / left (-) from origin
- `y` (cm): forward (+) / backward (-) from origin
- `heading` (deg): current heading in `[0, 360)`

### `Robot`

Main controller class.

Constructor:

```python
Robot(
    speed: int = 45,
    collision_config: Optional[CollisionConfig] = None,
    handle_collision: Optional[Callable[[SpheroEduAPI], None]] = None,
    collision_cooldown_s: float = 0.4,
    collision_position_lock_s: float = 1.0,
)
```

Arguments:

- `speed`: drive speed used by `move_forward`
- `collision_config`: optional custom collision settings
- `handle_collision`: optional callback fired on accepted collision events
- `collision_cooldown_s`: debounce window for repeated collision events
- `collision_position_lock_s`: time to freeze reported position at collision point

## Lifecycle

You must start the robot before movement/pose calls.

Recommended usage:

```python
from robot import Robot

with Robot() as robot:
    pose = robot.get_pose()
    print(pose)
```

Equivalent manual lifecycle:

```python
robot = Robot()
robot.start()
try:
    # use robot
    pass
finally:
    robot.close()
```

## Public Methods (for other classes)

- `start()`: connect + initialize sensors/events
- `close()`: stop and disconnect
- `set_collision_callback(callback)`: replace collision callback
- `get_pose() -> Pose`: read current pose
- `reset_pose()`: set current location as new origin `(0, 0)`
- `set_heading(heading_deg)`: absolute heading
- `turn_left(angle_deg)`: relative turn left
- `turn_right(angle_deg)`: relative turn right
- `move_forward(distance_cm)`:
    - `distance_cm > 0`: move forward by distance
    - `distance_cm < 0`: move backward by distance
        - `distance_cm == 0`: **continuous forward drive mode**
            - This is the mode to use when you want to keep moving forward until an external event happens.
            - Typical pattern: call `move_forward(0)` and let it run until either:
                - collision logic calls `stop()`, or
                - your control code calls `stop()`.
- `stop()`: stop active movement and signal running movement loops to exit

## Collision Behavior

When a collision is accepted (after cooldown):

1. Current position is captured as collision point.
2. Position is locked for `collision_position_lock_s` seconds.
3. Active movement is stopped via `stop()`.
4. Collision callback is invoked.

This is designed to avoid immediately "driving through" walls in map UIs.

## Error Behavior

`move_forward()` and pose updates rely on locator/distance sensor data.

Common runtime errors:

- `Robot.start() must be called before movement commands`
- `Locator data is unavailable`
- `move_forward(distance_cm) requires distance sensor data`
- `Distance sensor data became unavailable during move_forward`

## Integration Pattern for Another Class

Example manager class:

```python
from robot import Robot

class MyNavigator:
    def __init__(self):
        self.robot = Robot(handle_collision=self.on_collision)

    def on_collision(self, _api_ref):
        print("Navigator noticed collision")

    def run(self):
        with self.robot:
            self.robot.turn_right(90)
            self.robot.move_forward(50)
            pose = self.robot.get_pose()
            print(pose.x, pose.y, pose.heading)
```

## Notes

- `robot.py` currently includes a pygame demo in its `if __name__ == "__main__"` block.
- For production use from other classes, import and use `Robot` directly; do not rely on the demo block.
