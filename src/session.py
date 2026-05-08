import contextlib
import importlib
import pkgutil
import struct
import threading
from functools import partialmethod
from typing import Callable, Dict, Iterator, Optional, Tuple

import spherov2.toy as _spherov2_toy_pkg
from spherov2 import scanner
from spherov2.commands.sensor import Sensor
from spherov2.toy import Toy

from explore import Explorer, ExplorerSnapshot
from mapping import CELL_SIZE_CM, MapSnapshot, Mapper
from navigation import Navigator, NavSnapshot, plan_path
from robot import Pose, Robot
from ui import MapUI, UIMode


DEFAULT_TOY_NAME = "SB-F11F"

# Speed and collision detection are deliberately left at robot.py's defaults
# (speed=45, DEFAULT_COLLISION_CONFIG with 50/65 thresholds and 40/60 speed
# gates). Those are the exact values the existing robot.py __main__ demo and
# ui.py manual-drive flow were validated against, where on_collision was
# observed firing reliably. The Explorer plugs into Robot's existing
# set_collision_callback, so as long as Robot's defaults dispatch correctly
# the bonk-and-turn loop reacts.


@contextlib.contextmanager
def _scanner_toy_name(toy_name: str) -> Iterator[None]:
    """Force `spherov2.scanner.find_toy()` calls to target a specific toy name.

    `Robot.__init__` (in robot.py, off-limits to edit) calls
    `scanner.find_toy()` with no arguments, which scans for any Sphero. We
    temporarily patch `scanner.find_toy` so the call inside `Robot.__init__`
    binds to the requested toy. The original function is restored on exit
    so nothing else in the process is affected.
    """
    original = scanner.find_toy

    def _patched(*args, **kwargs):
        kwargs.setdefault("toy_name", toy_name)
        return original(*args, **kwargs)

    scanner.find_toy = _patched
    try:
        yield
    finally:
        scanner.find_toy = original


_COLLISION_PACKET_STRUCT_V1 = ">3hB3hBL"  # 18 bytes (legacy firmware)
_COLLISION_PACKET_STRUCT_V2 = ">3hB3hBH"  # 16 bytes (current firmware: time downsized L->H)
_COLLISION_PACKET_SIZE_V1 = struct.calcsize(_COLLISION_PACKET_STRUCT_V1)
_COLLISION_PACKET_SIZE_V2 = struct.calcsize(_COLLISION_PACKET_STRUCT_V2)
_collision_guard_installed = False


def _install_collision_helper_guard() -> None:
    """Make spherov2's collision-notify helper tolerant of firmware drift.

    spherov2 0.12.1's `Sensor.__collision_detected_notify_helper` strict-
    unpacks an 18-byte payload (`>3hB3hBL`). Current Sphero firmware emits
    16-byte payloads for collision notifications; the strict unpack raises
    `struct.error` and kills the per-notification BLE thread before
    `Robot._dispatch_collision` can run, which is why no collisions reach
    the Robot's user-supplied callback.

    We replace the registered helper with a tolerant wrapper that:
      * 18-byte payload  -> delegate to the original helper unchanged
      * 16-byte payload  -> unpack with the new schema (uint16 time) and
        synthesize a `CollisionDetected`
      * any other length -> synthesize a zero-filled `CollisionDetected`
        so the listener still fires
    In every case we call `listener(collision_detected)`, which invokes
    `SpheroEduAPI._collision_detected_notify` -> `__call_event_listener
    (EventType.on_collision)` -> `Robot._dispatch_collision` -> the
    user-supplied collision callback.

    Each toy class (BOLT, Sphero, Mini, RVR, BB9E, ...) snapshots
    `Sensor.collision_detected_notify` at class-definition time via
    `partialmethod(Toy._add_listener, Sensor.collision_detected_notify)`.
    Reassigning `Sensor.collision_detected_notify` after import is a no-op
    for live BLE traffic, so we also walk every toy class and rebind
    `add_collision_detected_notify_listener` to a partialmethod with our
    guarded tuple. `robot.py` is left untouched.
    """
    global _collision_guard_installed
    if _collision_guard_installed:
        return

    from spherov2.listeners.sensor import CollisionDetected

    triple, original_helper = Sensor.collision_detected_notify

    def _zero_collision() -> "CollisionDetected":
        return CollisionDetected(
            acceleration_x=0.0,
            acceleration_y=0.0,
            acceleration_z=0.0,
            x_axis=False,
            y_axis=False,
            power_x=0,
            power_y=0,
            power_z=0,
            speed=0,
            time=0.0,
        )

    def _guarded_helper(listener, packet):
        data = getattr(packet, "data", b"") or b""
        size = len(data)

        if size == _COLLISION_PACKET_SIZE_V1:
            try:
                original_helper(listener, packet)
                return
            except struct.error:
                coll = _zero_collision()
        elif size == _COLLISION_PACKET_SIZE_V2:
            try:
                u = struct.unpack(_COLLISION_PACKET_STRUCT_V2, data)
                coll = CollisionDetected(
                    acceleration_x=u[0] / 4096,
                    acceleration_y=u[1] / 4096,
                    acceleration_z=u[2] / 4096,
                    x_axis=bool(u[3] & 1),
                    y_axis=bool(u[3] & 2),
                    power_x=u[4],
                    power_y=u[5],
                    power_z=u[6],
                    speed=u[7],
                    time=u[8] / 1000,
                )
            except struct.error:
                coll = _zero_collision()
        else:
            coll = _zero_collision()

        try:
            listener(coll)
        except Exception:
            # Keep the BLE notification thread alive even if a downstream
            # listener raises. Re-raising would kill collision delivery.
            pass

    guarded_tuple = (triple, _guarded_helper)
    Sensor.collision_detected_notify = guarded_tuple

    for module_info in pkgutil.iter_modules(_spherov2_toy_pkg.__path__):
        module = importlib.import_module(
            f"{_spherov2_toy_pkg.__name__}.{module_info.name}"
        )
        for attr_name in dir(module):
            cls = getattr(module, attr_name)
            if (
                isinstance(cls, type)
                and issubclass(cls, Toy)
                and "add_collision_detected_notify_listener" in cls.__dict__
            ):
                cls.add_collision_detected_notify_listener = partialmethod(
                    Toy._add_listener, guarded_tuple
                )

    _collision_guard_installed = True


Cell = Tuple[int, int]


class Session:
    def __init__(
        self,
        map_height_cells: int = 25,
        map_width_cells: int = 25,
        cell_size_cm: float = CELL_SIZE_CM,
        toy_name: str = DEFAULT_TOY_NAME,
    ):
        self.map_height_cells = map_height_cells
        self.map_width_cells = map_width_cells
        self.cell_size_cm = float(cell_size_cm)
        self.toy_name = toy_name

    def run(self) -> None:
        origin_cell = (0, 0)

        _install_collision_helper_guard()

        print(f"[Session] Connecting to Sphero {self.toy_name}...", flush=True)
        with _scanner_toy_name(self.toy_name), Robot() as robot:
            ui = MapUI("EXPLORE")
            ui.init()
            mapper = Mapper(
                height=self.map_height_cells,
                width=self.map_width_cells,
                cell_size_cm=self.cell_size_cm,
                origin_cell=origin_cell,
            )
            self.ui = ui
            self.mapper = mapper
            self.robot = robot
            explorer = Explorer(robot, mapper)
            navigator = Navigator(robot, mapper)
            explorer.register()

            nav_success = None
            try:
                self._run_with_live_ui(
                    phase_name="EXPLORE",
                    ui=ui,
                    robot=robot,
                    worker=explorer.run,
                    snapshot_fn=lambda: (mapper.snapshot(), explorer.snapshot(), None),
                    goal_cell=None,
                    on_stop=explorer.request_stop,
                )
                if not ui.running:
                    return

                goal_cell = self._select_goal_via_ui()
                if goal_cell is None:
                    # User exited during goal selection.
                    return

                if not self._reposition_via_ui():
                    # User exited during reposition.
                    return

                ui.set_mode(UIMode.NAVIGATE)
                nav_success = self._run_with_live_ui(
                    phase_name="NAVIGATE",
                    ui=ui,
                    robot=robot,
                    worker=lambda: navigator.navigate_to(goal_cell),
                    snapshot_fn=lambda: (mapper.snapshot(), None, navigator.snapshot()),
                    goal_cell=goal_cell,
                    on_stop=None,
                )
            finally:
                ui.close()

        if nav_success is not None:
            print(
                f"[Session] Navigation {'succeeded' if nav_success else 'failed'} to goal {goal_cell}",
                flush=True,
            )

    def _select_goal_via_ui(self) -> Optional[Cell]:
        """Run the SELECT_GOAL phase. Blocks until the user confirms a
        goal or closes the UI. Returns the chosen cell, or None if the
        user exited without selecting a goal.

        Path-feasibility is checked from the origin cell (0, 0), since
        the user will physically reposition the robot to the start
        before navigation begins."""
        goal_holder: Dict[str, Cell] = {}
        confirmed_event = threading.Event()

        origin_cell: Cell = (0, 0)

        def is_path_feasible(candidate: Cell) -> bool:
            plan = plan_path(self.mapper, origin_cell, candidate, inflate=True)
            return plan.success

        def on_goal_confirmed(cell: Cell) -> None:
            goal_holder["cell"] = cell
            confirmed_event.set()

        self.ui.set_phase_name("SELECT_GOAL")
        self.ui.set_mode(
            UIMode.SELECT_GOAL,
            on_goal_confirmed=on_goal_confirmed,
            is_path_feasible=is_path_feasible,
        )

        # Drive the tick loop on this thread until confirmation or exit.
        while not confirmed_event.is_set():
            if not self.ui.tick(
                snapshot=self.mapper.snapshot(),
                pose=self.robot.get_pose(),
                explorer_snapshot=None,
                nav_snapshot=None,
                goal_cell=None,
                fps=30,
                on_stop=None,
                on_event=None,
            ):
                # User closed the UI (ESC or QUIT).
                return None

        return goal_holder.get("cell")

    def _reposition_via_ui(self) -> bool:
        """Run the WAIT_FOR_REPLACE phase. Disables stabilization so the
        user can physically reposition the Sphero, blocks until Enter is
        pressed, then re-enables stabilization and resets pose to (0, 0)
        so navigation starts from a clean origin.

        Returns True on Enter, False if the user closed the UI."""
        # Stabilization off so the ball goes limp for repositioning.
        # Tolerate transient BLE failures here -- worst case the user
        # has to fight the gimbal slightly while placing the ball.
        try:
            self.robot.api.set_stabilization(False)
        except Exception as exc:
            print(f"[Session] set_stabilization(False) failed: {exc}", flush=True)

        confirmed_event = threading.Event()

        def on_replace_confirmed() -> None:
            confirmed_event.set()

        self.ui.set_phase_name("WAIT_FOR_REPLACE")
        self.ui.set_mode(
            UIMode.WAIT_FOR_REPLACE,
            on_replace_confirmed=on_replace_confirmed,
        )

        # Drive the tick loop until the user presses Enter or closes the UI.
        while not confirmed_event.is_set():
            if not self.ui.tick(
                snapshot=self.mapper.snapshot(),
                pose=self.robot.get_pose(),
                explorer_snapshot=None,
                nav_snapshot=None,
                goal_cell=None,
                fps=30,
                on_stop=None,
                on_event=None,
            ):
                # User closed the UI before pressing Enter.
                return False

        # User pressed Enter. Re-enable stabilization and reset pose to (0, 0).
        # Failure here is fatal -- nav cannot run without stabilization.
        self.robot.api.set_stabilization(True)
        self.robot.set_heading(0)
        self.robot.reset_pose()
        return True

    def _run_with_live_ui(
        self,
        phase_name: str,
        ui: MapUI,
        robot: Robot,
        worker: Callable[[], object],
        snapshot_fn: Callable[
            [],
            Tuple[MapSnapshot, Optional[ExplorerSnapshot], Optional[NavSnapshot]],
        ],
        goal_cell: Optional[Cell] = None,
        on_stop: Optional[Callable[[], None]] = None,
    ):
        result_box = {"value": None, "error": None}

        def worker_wrapper():
            try:
                result_box["value"] = worker()
            except Exception as exc:  # pragma: no cover - surfaced at runtime
                result_box["error"] = exc

        worker_thread = threading.Thread(target=worker_wrapper, daemon=True)
        worker_thread.start()
        ui.set_phase_name(phase_name)

        user_closed = False
        try:
            while True:
                map_snapshot, explorer_snapshot, nav_snapshot = snapshot_fn()
                pose = self._safe_pose(robot)

                if not ui.tick(
                    snapshot=map_snapshot,
                    pose=pose,
                    explorer_snapshot=explorer_snapshot,
                    nav_snapshot=nav_snapshot,
                    goal_cell=goal_cell,
                    fps=60,
                    on_stop=on_stop,
                ):
                    user_closed = True
                    break
                if not worker_thread.is_alive():
                    break
        finally:
            if user_closed:
                robot.stop()
                if on_stop is not None:
                    on_stop()
            worker_thread.join(timeout=1.0)

        if result_box["error"] is not None:
            raise result_box["error"]
        return result_box["value"]

    def _safe_pose(self, robot: Robot) -> Optional[Pose]:
        try:
            return robot.get_pose()
        except RuntimeError:
            return None
