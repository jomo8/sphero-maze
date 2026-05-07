# Sphero Maze — Design Document

## End Goal

A Sphero robot that, on each fresh run (no map persistence between runs):

1. **Explores** an unknown maze, building an occupancy-grid map of free cells and walls.
2. **Stops on user command** (ESC/Q keypress) when the map is sufficiently complete.
3. **Accepts a goal cell** chosen by the user clicking on the rendered map.
4. **Pauses** so the user can physically pick up the Sphero and place it back at the start position (facing the original direction). Stabilization is disabled during this step so the ball goes limp.
5. **Navigates** to the goal cell using A* on the map built during exploration, replanning on unexpected collisions.
6. **Reports** success or failure and exits.

## Key Architectural Decisions

- **No edits to `robot.py`.** All Sphero interaction is reused as-is from the existing wrapper.
- **Stabilization toggle, not BLE reconnect.** `api.set_stabilization(False/True)` is used to let the user reposition the ball without fighting the gimbal. BLE stays connected throughout.
- **Click-to-set goal.** Goal selection happens on the rendered pygame map after exploration ends, not via terminal input.
- **Frontier-based exploration.** The Explorer picks reachable frontier cells as targets and uses the same A* planner as the Navigator. The old reactive bonk-and-turn-90° behavior is removed entirely.
- **Same-orientation reposition.** The user is responsible for placing the Sphero at the start position with the same heading it had at the start of exploration. No calibration drive is performed.
- **No safety fallbacks on explore.** Exploration runs until the user presses ESC/Q. No automatic time or coverage cutoff.
- **Code duplication accepted.** Per-cell driving logic will appear in both Explorer and Navigator. We accept this rather than extracting a shared module.

---

## Phase 0 — Cleanup & Quick Fixes

### Scope

Self-contained bug fix and dead-code removal. No user-visible behavior change beyond a silent improvement to map accuracy.

### Changes

**`src/explore.py`**

- In `_recover_from_collision()`: delete the first two lines (`pose = self.get_pose()` and `self.robot.pin_pose(pose.x, pose.y)`) so the method body starts directly with the `with self._lock:` block.
- In `_drive_until_event()`: delete the line `self.robot.unpin_pose()`. The `self._check_collision_flag()` call immediately above stays.
- After both edits, `pin_pose` and `unpin_pose` should no longer appear anywhere in `explore.py` (grep to confirm).

**`src/navigation.py`**

- Change `MAX_PLAN_ATTEMPTS` from `3` to `10`.
- Do not modify the pin/unpin calls in `_on_collision` and `navigate_to`. They are correct: no physical motion happens between pin and unpin in nav.

**Repo root**

- Delete `sphero.py`, `adjust_heading.py`, `test.py`.

### What stays untouched

`robot.py`, `mapping.py`, `session.py`, `ui.py`, `run.py`, `requirements.txt`, `README.md`, `src/ROBOT_README.md`.

### Testing

**Test 0.1 — Static checks**

| Check | Pass criterion |
|---|---|
| `grep -n pin_pose src/explore.py` returns nothing | exit code 1, no output |
| `grep -n unpin_pose src/explore.py` returns nothing | exit code 1, no output |
| `grep -n pin_pose src/navigation.py` returns 1+ matches | navigation pin/unpin is preserved |
| `MAX_PLAN_ATTEMPTS = 10` in `src/navigation.py` | constant updated |
| `sphero.py`, `adjust_heading.py`, `test.py` no longer exist at repo root | files deleted |

**Test 0.2 — Smoke: explore phase still runs**

Run `python run.py`, type any goal at the terminal prompt to get past it, let exploration run for ~60 seconds.

Watch for:
- Sphero drives forward, bonks walls, backs up, rotates 90° CW, drives forward again. (This is the old behavior — Phase 0 doesn't change it.)
- The pygame UI renders the map filling in.
- Collision count in the UI increments on each bonk.
- After several collisions in a small area, walls appear in approximately the right physical location relative to the robot — they should not be drifting toward the robot's path with each new bonk.

**Pass:** No crashes. Mapping behavior looks visually similar to or better than pre-fix runs. Wall positions are stable across repeated bonks in the same region (you should not see walls "creep" toward the robot's trajectory over time).

**Fail:** Crash on startup. Walls visibly migrating after each collision. Sphero behaves erratically compared to pre-fix.

**Test 0.3 — Smoke: navigation phase still runs**

Continuing from Test 0.2, press ESC to end exploration. Sphero attempts navigation to the goal you typed earlier.

**Pass:** Sphero plans a path (visible as blue line on UI) and follows it. On collision, it replans (path changes, replan count increments). It can attempt up to 10 replans before giving up.

**Fail:** Crash. Sphero gives up after 3 replans (constant didn't update).

---

## Phase 1 — Frontier-Based Exploration

### Scope

Replace the reactive bonk-and-turn explorer with goal-directed frontier-based exploration. After this phase, exploration is intelligent — Sphero drives toward unmapped regions rather than randomly bouncing. Goal entry is still terminal-based (kept as a stopgap until Phase 2).

### Changes

**`src/explore.py`** (large rewrite)

Remove:
- `_recover_from_collision()` method.
- `_drive_until_event()` method.
- `_continuous_drive()` method.
- Constants `BACKUP_DISTANCE_CM`, `POST_COLLISION_ROTATION_DEG`, `MIN_COVERAGE`, `MAX_RUNTIME_S`.

Keep (reuse without modification):
- Module-level `heading_toward()` and `mark_collision_wall()`.
- Enums `ExploreState`, `DriveResult`.
- Dataclass `ExplorerSnapshot` (and its `target_cell` field, which the UI already renders).
- Methods `_on_collision()`, `_check_collision_flag()`, `_integrate_distance()`, `get_pose()`, `register()`, `snapshot()`.
- Stall-detection constants `STALL_TIMEOUT_S`, `STALL_DISTANCE_CM` and the stall logic (reused inside the new per-cell drive).

Add:
- `Explorer._stop_event: threading.Event` set when Session asks the explorer to halt (ESC/Q in explore phase).
- `Explorer.request_stop()`: public method that sets `_stop_event`.
- `Explorer._pick_frontier()`: get all frontiers from the mapper, run `plan_path` (imported from `navigation.py`) from current cell to each, return the cell whose path is shortest. Returns `None` if no frontier is reachable.
- `Explorer._drive_along_path(path)`: per-cell drive loop. For each waypoint after the start: rotate to face it (using `heading_toward`), call `robot.move_forward(CELL_SIZE_CM)`, check the collision flag. On collision: `mark_collision_wall` runs via the existing `_on_collision` callback, return early so the caller can replan. Marks every cell as free as it traverses.
- Per-frontier retry budget: track collisions per current frontier target. After `MAX_FRONTIER_COLLISIONS` (default 2) attempts to reach the same frontier, drop it and pick another.
- `IDLE_RETRY_INTERVAL_S = 1.0`: when `_pick_frontier()` returns `None`, sleep this long before retrying.
- New `run()` body:
  ```
  while not self._stop_event.is_set():
      target = self._pick_frontier()
      if target is None:
          time.sleep(IDLE_RETRY_INTERVAL_S)
          continue
      self._target_cell = target
      collisions_on_this_target = 0
      while not arrived and collisions_on_this_target < MAX_FRONTIER_COLLISIONS:
          path = plan_path(mapper, current_cell, target)
          if not path.success: break
          result = self._drive_along_path(path.path)
          if result == ARRIVED: arrived = True
          elif result == COLLIDED: collisions_on_this_target += 1
  self.robot.stop()
  state = DONE
  ```

**`src/navigation.py`**

- No code changes. (`plan_path` is imported by `explore.py`; it was already module-level and pure.)

**`src/session.py`**

- In `_run_with_live_ui`, when phase is EXPLORE, the existing user-closed-window path (`user_closed = True; robot.stop()`) needs to instead call `explorer.request_stop()` and let the worker thread finish naturally, then keep the UI open for downstream phases. This requires adding an `on_stop` callback parameter to `_run_with_live_ui` and wiring it from the explore-phase call site.
- The UI must NOT be closed (`ui.close()`) at the end of the explore phase — Session needs to keep it alive for Phase 2/3 work. Move the `ui.init()` / `ui.close()` calls out of `_run_with_live_ui` into the top level of `Session.run()` so one UI instance spans all phases.

**`src/ui.py`**

- Add a phase parameter to `tick()` (or a `set_phase()` method) so ESC/Q semantics can vary. In `EXPLORE` phase, ESC/Q triggers a `stop_requested` callback rather than closing the window. In `NAVIGATE` phase, retain current close-on-ESC behavior.

### Testing

**Test 1.1 — Static checks**

| Check | Pass criterion |
|---|---|
| `grep -n _recover_from_collision src/explore.py` returns nothing | method removed |
| `grep -n _drive_until_event src/explore.py` returns nothing | method removed |
| `grep -n BACKUP_DISTANCE_CM src/explore.py` returns nothing | constant removed |
| `grep -n POST_COLLISION_ROTATION_DEG src/explore.py` returns nothing | constant removed |
| `grep -n "from navigation import" src/explore.py` includes `plan_path` | import added |
| `IDLE_RETRY_INTERVAL_S` defined in `src/explore.py` | constant added |

**Test 1.2 — Smoke: goal-directed exploration**

Run `python run.py`, enter any terminal goal to get past the prompt, watch for ~2 minutes.

Key characteristics to watch:
- The yellow target circle (UI's `_draw_target_cell`) appears immediately on a frontier cell (a free cell at the boundary of the unknown region).
- The Sphero drives in a straight, goal-directed line toward that target. It does not drive forward indefinitely until something happens; it stops at the target cell.
- When the target is reached or invalidated, the target circle moves to a new frontier cell.
- The explorer no longer turns 90° CW after every collision. After a collision, the path is replanned and the Sphero may drive in a totally different direction depending on what makes geometric sense.

**Pass:** All four characteristics observed. The map fills in noticeably faster and more completely than under Phase 0 behavior given the same runtime.

**Fail:** Sphero drives without a visible target (random bonking persists). Sphero turns exactly 90° after every collision (old behavior leaked through). Sphero drives past the target without stopping. Target jumps wildly on every tick (picker is unstable).

**Test 1.3 — Smoke: replan on unexpected collision**

Mid-exploration, manually obstruct the Sphero's path with your hand or an object so it bonks something not on the map yet.

Key characteristics:
- Collision count in UI increments.
- A new occupied cell appears at the impact location on the map.
- The Sphero does not turn 90°. It backs off naturally (collision lock + path replanning) and either continues toward the same target via a different route or drops the target if it's been hit twice.

**Pass:** Collision marked. New path generated. Sphero continues exploring instead of getting stuck.

**Fail:** Sphero stuck against the obstacle. Sphero rotates 90° (old behavior). Crash.

**Test 1.4 — Smoke: per-frontier retry budget**

Mid-exploration, repeatedly obstruct the Sphero's path toward the same frontier target — bonk it twice on the route to that target.

Key characteristics:
- After the second collision on the same target, the target circle moves to a different frontier cell.
- Sphero starts heading toward the new target rather than continuing to retry the unreachable one.

**Pass:** Frontier target changes after `MAX_FRONTIER_COLLISIONS` (2) collisions on the route.

**Fail:** Sphero keeps retrying the same target indefinitely.

**Test 1.5 — Smoke: ESC stops exploration cleanly**

Mid-exploration, press ESC.

Key characteristics:
- Sphero stops driving within ~1 second.
- The pygame window does NOT close.
- Terminal output indicates explore phase ended.
- Whatever-was-typed-as-terminal-goal is then used for the navigate phase, which begins automatically.

**Pass:** Clean stop, UI persists, nav phase begins.

**Fail:** UI closes prematurely. Sphero keeps driving after ESC. Crash.

**Test 1.6 — End-to-end with terminal goal stopgap**

Full run: type a reachable goal (e.g. `20,26`) at startup, let explore run until coverage looks good, press ESC, watch nav drive to the goal.

**Pass:** Sphero arrives at goal cell or fails within 10 replans cleanly.

**Fail:** Crash anywhere in the pipeline.

**Test 1.7 — Idle behavior (opportunistic, hard to force)**

If during testing you notice the Sphero stop and sit motionless with no target circle drawn, observe:
- Sphero stays still (does not drive randomly).
- After roughly 1 second, picker retries; if a frontier is now reachable, target circle appears and Sphero resumes.
- ESC still stops it cleanly.

**Pass:** Polite idle, recovers when frontier becomes reachable, ESC works.

**Fail:** Sphero drives randomly during idle. Idle hammers CPU (UI stutters). ESC fails to stop it.

---

## Phase 2 — UI Goal Selection

### Scope

Replace terminal goal entry with click-to-set on the rendered map. After Phase 2, the user picks the goal visually after exploration ends.

### Changes

**`src/ui.py`** (medium)

Add:
- A `UIPhase` enum: `EXPLORE`, `SELECT_GOAL`, `NAVIGATE`.
- `MapUI.set_phase(phase)`: stores the current phase. Affects event handling and rendering overlays.
- `MapUI._screen_to_cell(mx, my)`: convert pygame mouse pixel coordinates to a `(row, col)` cell, returning `None` if outside the map area.
- During `SELECT_GOAL`: track `_hover_cell` (cell under mouse, or `None`) and `_pending_goal` (clicked cell, or `None`).
- Hover rendering: when `_hover_cell` is over a free cell, draw a translucent highlight ring; when over occupied/unknown, draw nothing (or a faint X).
- Pending-goal rendering: distinct color (e.g. cyan ring) on the clicked cell, persists until Enter or until another cell is clicked.
- Confirmed-goal rendering: existing orange ring (already used in `_draw_target_cell`).
- Banner overlay during `SELECT_GOAL`: text rendered above the map area: *"Click a free cell to set goal — Enter to confirm, ESC to re-pick"*.
- New event handling in `tick()` when phase is `SELECT_GOAL`:
  - `MOUSEMOTION` updates `_hover_cell`.
  - `MOUSEBUTTONDOWN` (left button) on a free cell sets `_pending_goal`.
  - `KEYDOWN` Enter with `_pending_goal` set: emits a "goal confirmed" signal back to Session.
  - `KEYDOWN` ESC: clears `_pending_goal`. Does NOT close the UI.

**`src/session.py`** (medium)

Remove:
- `_prompt_goal_cell` method entirely.
- The terminal-input call to it from `Session.run()`.

Add:
- `Session._select_goal()`: a new sub-phase between explore and navigate. Sets `ui.set_phase(SELECT_GOAL)`, runs the UI tick loop until the user confirms a goal, returns the chosen cell.
- The ESC behavior during `SELECT_GOAL` is "clear pending goal," not "exit program." A separate window-close (clicking the window's X) still exits.

In `Session.run()`:
- Move `ui.init()` to the very start (before explore) and `ui.close()` to the very end (after nav).
- After explore worker finishes: call `self._select_goal()` to get the goal cell. Then proceed to navigate as before but with the clicked goal instead of a terminal-prompted one.

### Testing

**Test 2.1 — Static checks**

| Check | Pass criterion |
|---|---|
| `grep -n _prompt_goal_cell src/session.py` returns nothing | method removed |
| `UIPhase` enum defined in `src/ui.py` | enum added |
| Running `python run.py` does NOT prompt for goal at terminal | terminal flow gone |

**Test 2.2 — Smoke: SELECT_GOAL transition after ESC**

Run program, let exploration begin, press ESC.

Key characteristics:
- Sphero stops driving.
- The pygame window stays open.
- A banner appears at the top or bottom of the map: "Click a free cell to set goal — Enter to confirm, ESC to re-pick".
- No terminal input requested.

**Pass:** All four characteristics. UI cleanly transitioned to goal-selection mode.

**Fail:** Window closes. Banner missing. Terminal blocks for input.

**Test 2.3 — Smoke: hover highlighting**

In SELECT_GOAL mode, move mouse over the map.

Key characteristics:
- When mouse is over a free (white-ish) cell, a highlight ring appears centered on that cell.
- When mouse is over an occupied (dark) cell, no highlight (or a faint X).
- When mouse is over an unknown (gray) cell, no highlight.
- When mouse is outside the map area, no highlight anywhere.

**Pass:** Highlight tracks the mouse over free cells only.

**Fail:** Highlight appears on occupied/unknown cells. Highlight stuck. Highlight off-by-one (drawn on wrong cell).

**Test 2.4 — Smoke: click sets pending goal**

Click on a free cell.

Key characteristics:
- The clicked cell gets a distinct visual marker (cyan ring or similar) different from the hover highlight.
- Pending marker persists when mouse moves away.
- Clicking a different free cell moves the pending marker to that cell (only one pending goal at a time).
- Clicking an occupied or unknown cell does nothing.

**Pass:** Pending goal correctly set, moved, restricted to free cells.

**Fail:** Multiple pending goals visible simultaneously. Pending goal stuck. Click on occupied cell sets a goal anyway.

**Test 2.5 — Smoke: ESC during SELECT_GOAL re-picks**

With a pending goal set, press ESC.

Key characteristics:
- Pending marker disappears.
- Banner remains visible.
- UI does NOT close.
- Hover highlighting still works.

**Pass:** Pending cleared, stay in SELECT_GOAL.

**Fail:** UI closes. Pending marker stays.

**Test 2.6 — Smoke: Enter confirms goal and exits SELECT_GOAL**

With a pending goal set, press Enter.

Key characteristics:
- The pending cyan ring becomes a confirmed orange ring (or similar).
- Banner changes (or disappears) to indicate next phase.
- Session proceeds to the next phase (Phase 3 reposition, OR if Phase 3 isn't built yet, the Phase 2 stopgap: a brief "press Enter and hope you put it back roughly right" prompt followed by nav).

**Pass:** Goal confirmed visually, transition to next phase.

**Fail:** Enter ignored. Confirmed ring missing. Goes back to explore mode.

**Test 2.7 — Smoke: Enter without pending goal does nothing**

In SELECT_GOAL mode with no pending goal set, press Enter.

**Pass:** Nothing happens. Banner remains.

**Fail:** Crash. Random cell becomes the goal.

**Test 2.8 — End-to-end with Phase 2 stopgap**

Full run: explore (frontier-driven) → ESC → click a goal → Enter → terminal stopgap "press Enter when Sphero is back at start" → press Enter at terminal → nav drives to the clicked cell.

**Pass:** End-to-end completes. Sphero physically arrives near (within ±1 cell of) the clicked cell.

**Fail:** Crash. Sphero drives in obviously wrong direction (suggests row/col mapped wrong from screen coords).

---

## Phase 3 — Reposition Workflow

### Scope

Add the physical reposition step between goal selection and navigation. After Phase 3 ships, the full end-to-end flow described in the End Goal section works: explore → ESC → click goal → Enter → ball goes limp → user repositions → SPACE → ball stabilizes → navigate.

### Changes

**`src/ui.py`**

Add:
- New phase value `WAIT_FOR_REPLACE` in `UIPhase`.
- Banner text for `WAIT_FOR_REPLACE`: *"Place Sphero at start, facing original direction. Press SPACE to begin navigation."*
- `KEYDOWN` SPACE handling during `WAIT_FOR_REPLACE`: emit a "ready to navigate" signal back to Session.
- ESC during `WAIT_FOR_REPLACE`: ignored. Forward-only per design decision.

**`src/session.py`**

Replace the Phase 2 stopgap (the terminal "press Enter" prompt) with the actual reposition step:

```
After goal confirmed:
    robot.api.set_stabilization(False)        # ball goes limp
    ui.set_phase(WAIT_FOR_REPLACE)
    block until UI emits ready-to-navigate signal
    robot.api.set_stabilization(True)
    robot.set_heading(0)
    robot.reset_pose()
    proceed to navigate phase
```

### Testing

**Test 3.1 — Static checks**

| Check | Pass criterion |
|---|---|
| `WAIT_FOR_REPLACE` defined in `UIPhase` | added |
| `set_stabilization` called in `src/session.py` | reposition logic present |
| `reset_pose` and `set_heading(0)` called after SPACE | re-init logic present |
| No terminal input prompt between goal selection and nav | Phase 2 stopgap removed |

**Test 3.2 — Smoke: stabilization disable on goal confirmation**

After clicking a goal and pressing Enter (Phase 2 confirm), physically pick up the Sphero.

Key characteristics:
- The ball is "limp" — internal mass-shifting/gimbal motors offer no resistance to rotation.
- You can spin the ball with your fingers freely.
- The pygame UI banner reads "Place Sphero at start, facing original direction. Press SPACE to begin navigation."

**Pass:** Ball goes limp on cue. Banner displayed correctly.

**Fail:** Ball still resists rotation (stabilization didn't disable). Banner missing. Sphero starts driving on its own.

**Test 3.3 — Smoke: ESC during WAIT_FOR_REPLACE is ignored**

In WAIT_FOR_REPLACE state, press ESC.

**Pass:** Nothing happens. Banner remains. UI does not close. Forward-only behavior confirmed.

**Fail:** UI closes. Returns to goal selection. Crash.

**Test 3.4 — Smoke: SPACE re-initializes pose and proceeds**

Place the Sphero physically at the start position with original orientation. Press SPACE.

Key characteristics:
- Ball stabilizes (internal motors re-engage; you can hear/feel a brief whir).
- Banner clears or changes.
- A diagnostic check (one-time, manually verifiable): immediately after SPACE, in your code add a temporary print of `robot.get_pose()` — should be `x=0.0, y=0.0, heading=0.0`.
- Sphero begins driving toward the goal.

**Pass:** All four characteristics. The pose is reset cleanly.

**Fail:** Pose shows nonzero values. Sphero drives in obviously wrong direction (suggests heading 0 isn't the original "forward" anymore). Stabilization doesn't re-engage.

**Test 3.5 — Smoke: orientation matters**

Run the program once with the Sphero placed at start in the *correct* original orientation. Then run again deliberately rotating the ball ~90° from its original orientation before pressing SPACE.

Key characteristics in case 1: Sphero navigates roughly correctly to goal.
Key characteristics in case 2: Sphero's "forward" is now physically perpendicular to what it was during exploration, so the path it drives is wildly wrong.

**Pass:** Case 1 works. Case 2 visibly fails — confirms that the "same orientation" assumption is load-bearing and the user needs to honor it. (Failure here is expected and is the design contract.)

**Fail (of the design):** Both cases produce the same nav behavior — would mean reset_pose isn't re-anchoring to the new physical orientation as expected.

**Test 3.6 — End-to-end full flow (the big one)**

Fresh run from program start:
1. Program starts, BLE connects, pygame window opens, Sphero placed at start with chosen "0° = forward" orientation.
2. Explore phase begins automatically. Sphero picks frontier targets and drives toward them. Map fills in.
3. After ~3 minutes (or whenever map looks complete), press ESC.
4. Sphero stops. Banner appears for goal selection.
5. Mouse over the map shows hover highlights on free cells.
6. Click the desired goal cell. Cyan pending ring appears.
7. (Optional) Click a different cell. Pending ring moves.
8. Press Enter. Goal becomes orange confirmed ring. Banner changes.
9. Sphero goes limp. Pick it up.
10. Place it back at start with original orientation.
11. Press SPACE. Sphero re-stabilizes.
12. Sphero drives toward the goal cell, replanning if it bonks an unmapped wall.
13. On arrival (within tolerance defined by Navigator's stop logic), terminal prints "Navigation succeeded" and program exits.

**Pass:** All 13 steps execute without intervention, crashes, or hung states. Sphero physically arrives at the goal cell.

**Fail:** Any step crashes, hangs, or visibly does the wrong thing. Sphero drives confidently in the wrong physical direction (orientation lost). Sphero doesn't replan on collision (returns to bonk-and-turn). Sphero fails to reach goal despite a clear path on the map.

---

## Reuse Summary

For your reference, here's what existing code is preserved across all phases:

| File | Status |
|---|---|
| `robot.py` | unchanged across all phases |
| `mapping.py` | unchanged across all phases |
| `navigation.py` | one-line constant change in Phase 0; otherwise unchanged |
| `explore.py` | rewrite in Phase 1; reuses `heading_toward`, `mark_collision_wall`, `ExploreState`, `DriveResult`, `ExplorerSnapshot`, `_on_collision`, `_check_collision_flag`, `_integrate_distance`, `get_pose`, `register`, `snapshot`, stall-detection logic |
| `session.py` | preserves `_install_collision_helper_guard` and the BLE-packet workaround; preserves `_scanner_toy_name`; preserves the worker-thread + UI-tick pattern in `_run_with_live_ui` |
| `ui.py` | preserves all rendering helpers (`_draw_map`, `_draw_robot`, `_draw_nav_path`, `_draw_target_cell`, `_draw_panel`), coordinate conversions (`_cell_to_screen`, `_world_to_screen`), init/close lifecycle |
| `run.py` | unchanged |
| `requirements.txt` | unchanged |

## Future Improvements (Out of Scope)

The following came up during design but are deferred until the core flow is working:

- **Yaw-based wall detection.** When forward driving, divergence between commanded heading and either measured heading or locator-frame velocity could indicate the Sphero is grinding along a wall. Was deferred because we don't yet know whether the observed drift is caused by heading torque, lateral slip, or unrelated IMU bias — building the detector on the wrong signal would stamp phantom walls into the map and corrupt navigation. Plan: instrument runs once core flow works, log commanded heading, measured heading, and locator velocity, identify the actual signal, then add the detector as a ~20-line addition.
- **Wall segment representation.** Currently a collision marks only the single impact cell. Walls appear as sparse dots that A* can plan through gaps in. A future improvement would mark lateral neighbors as occupied (with reduced log-odds weight) so multiple bonks along the same wall accumulate into a continuous segment.
- **Probabilistic localization.** The system currently trusts `api.get_location()` as ground truth. A particle filter or EKF over the occupancy grid would provide proper SLAM behavior, but is unnecessary for a single self-consistent run.
- **Smarter frontier scoring.** Currently picks shortest-path frontier. Information-gain weighting (favor frontiers that would reveal more unknown cells) could speed up exploration.
- **Heading calibration on respawn.** Allows the user to place the Sphero back without preserving original orientation. Would require a calibration drive at the start of nav phase.
