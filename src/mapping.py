"""
mapping.py -- Probabilistic occupancy grid for maze mapping.

Maintains a 2D log-odds grid where each cell stores the probability that
it is occupied by a wall. Observations from explore.py are folded in as
Bayesian log-odds updates (proposal section 3.1).

Coordinate convention (matches explore.py's pose frame):
    - World coordinates (x_cm, y_cm) come from api.get_location().
    - Heading 0 = +y in the pose frame (Sphero's "forward" at startup).
    - +x in the pose frame = 90 degrees clockwise from forward.
    - Mapping to grid indices: pose_x -> row offset, pose_y -> col offset.
"""

import math
import threading
import time
from dataclasses import dataclass
from enum import IntEnum
from typing import List, Optional, Tuple

import numpy as np


# Shared grid resolution (cm per cell). Session/explore/navigation should
# import this so all movement and planning use the same discretization.
CELL_SIZE_CM = 5.0

# --- Log-odds tuning ---
#
# Driving the robot's center across a cell is direct, low-noise evidence
# (the locator told us the robot was there), so one observation should be
# enough to flip the cell from UNKNOWN to FREE. With the prior at p=0.5
# (log-odds 0), reaching TAU_FREE=0.2 requires log-odds < ln(0.2/0.8) ~= -1.39,
# so L_FREE = -1.6 makes a single visit decisive (p ~ 0.17) with margin.
#
# Collisions are now snapped to the cardinal cell directly in front of the
# robot (see explore.mark_collision_wall), so L_OCC mirrors L_FREE: a single
# bonk drives the cell to p ~ 0.83 and crosses TAU_OCC, classifying it
# OCCUPIED. If the cell is later traversed and turns out to have been a
# false positive, two drive-throughs flip it back below TAU_FREE.

L_FREE = -1.6    # one drive-through -> FREE (p ~ 0.17)
L_OCC = 1.6      # one collision -> OCCUPIED (p ~ 0.83)
L_MAX = 5.0      # clamp: keeps |p| below ~0.993 so updates stay reversible
L_PRIOR = 0.0    # log-odds of the p = 0.5 prior
L_OCC_STICKY_FLOOR = 0.8  # keep confidently occupied cells immune to mark_free noise

# --- Classification thresholds (on probability, not log-odds) ---

TAU_FREE = 0.2   # p < TAU_FREE  -> classified FREE
TAU_OCC = 0.8    # p > TAU_OCC   -> classified OCCUPIED

# 4-connected neighbor deltas, used for frontier detection and graph search
NEIGHBOR_DELTAS = [(-1, 0), (1, 0), (0, -1), (0, 1)]


Cell = Tuple[int, int]


class CellClass(IntEnum):
    UNKNOWN = 0
    FREE = 1
    OCCUPIED = 2


@dataclass
class MapSnapshot:
    """Thread-safe, read-only export of map state for ui.py."""
    probabilities: np.ndarray       # H x W float32, values in [0, 1]
    classification: np.ndarray      # H x W int8, CellClass values
    coverage: float                 # fraction of cells classified
    cell_size_cm: float
    origin_cell: Cell
    grid_shape: Tuple[int, int]


class Mapper:
    def __init__(
        self,
        height: int,
        width: int,
        cell_size_cm: float = CELL_SIZE_CM,
        origin_cell: Optional[Cell] = None,
        inflation_cells: int = 1,
    ):
        self._height = height
        self._width = width
        self._cell_size_cm = cell_size_cm
        self._inflation_cells = inflation_cells

        # Default the origin to the grid center; callers usually override
        if origin_cell is None:
            origin_cell = (height // 2, width // 2)
        self._origin_cell = origin_cell

        # Log-odds grid starts at the uniform prior (p = 0.5 everywhere)
        self._log_odds = np.full((height, width), L_PRIOR, dtype=np.float32)

        # Single lock guards every read/write of _log_odds
        self._lock = threading.Lock()

        # The robot is provably standing at the origin at t=0, so it's free
        self.mark_free(self._origin_cell)

    # ----- Coordinate conversion -----

    def world_to_cell(self, x_cm: float, y_cm: float) -> Cell:
        """Convert pose-frame (x, y) in cm to a (row, col) cell index."""
        # Pose x maps to row, pose y maps to column (see module docstring)
        row_offset = round(x_cm / self._cell_size_cm)
        col_offset = round(y_cm / self._cell_size_cm)

        row = self._origin_cell[0] + row_offset
        col = self._origin_cell[1] + col_offset

        # Clamp silently here; the warning fires in _clamp_cell for writes
        return self._clamp_cell((row, col), warn=False)

    def cell_to_world(self, cell: Cell) -> Tuple[float, float]:
        """Convert a (row, col) to pose-frame (x, y) in cm at the cell center."""
        row, col = cell
        x_cm = (row - self._origin_cell[0]) * self._cell_size_cm
        y_cm = (col - self._origin_cell[1]) * self._cell_size_cm
        return (x_cm, y_cm)

    def _clamp_cell(self, cell: Cell, warn: bool = True) -> Cell:
        """Clamp a (row, col) to valid grid indices."""
        row, col = cell

        # Detect whether clamping actually changed anything
        in_bounds = (0 <= row < self._height) and (0 <= col < self._width)

        clamped_row = max(0, min(self._height - 1, row))
        clamped_col = max(0, min(self._width - 1, col))

        if warn and not in_bounds:
            print(
                f"[Mapper] cell {cell} out of bounds; "
                f"clamped to ({clamped_row}, {clamped_col})",
                flush=True,
            )
        return (clamped_row, clamped_col)

    # ----- Observation updates (called by explore.py) -----

    def mark_free(self, cell: Cell) -> None:
        """Fold a 'this cell was traversed' observation into the grid.

        Confident wall cells are treated as sticky so pose jitter during
        forward-drive polling cannot quickly erase a just-observed wall.
        """
        cell = self._clamp_cell(cell)
        with self._lock:
            if self._log_odds[cell] >= L_OCC_STICKY_FLOOR:
                return
            # Negative evidence, clamped so the cell can still flip later
            updated = self._log_odds[cell] + L_FREE
            self._log_odds[cell] = max(-L_MAX, updated)

    def mark_occupied(self, cell: Cell) -> None:
        """Fold a 'collision detected here' observation into the grid."""
        cell = self._clamp_cell(cell)
        with self._lock:
            # Positive evidence, clamped to L_MAX
            updated = self._log_odds[cell] + L_OCC
            self._log_odds[cell] = min(L_MAX, updated)

    # ----- Queries -----

    def probability(self, cell: Cell) -> float:
        """Probability that cell is occupied, in [0, 1]."""
        cell = self._clamp_cell(cell, warn=False)
        with self._lock:
            log_odds = float(self._log_odds[cell])
        # Sigmoid: p = 1 / (1 + exp(-L))
        return 1.0 / (1.0 + math.exp(-log_odds))

    def classify(self, cell: Cell) -> CellClass:
        """Return FREE, OCCUPIED, or UNKNOWN for a single cell."""
        p = self.probability(cell)
        if p < TAU_FREE:
            return CellClass.FREE
        if p > TAU_OCC:
            return CellClass.OCCUPIED
        return CellClass.UNKNOWN

    def is_free(self, cell: Cell) -> bool:
        return self.classify(cell) == CellClass.FREE

    def is_occupied(self, cell: Cell) -> bool:
        return self.classify(cell) == CellClass.OCCUPIED

    def coverage(self) -> float:
        """Fraction of cells that have been classified (not UNKNOWN)."""
        with self._lock:
            probs = self._sigmoid(self._log_odds)

        classified = (probs < TAU_FREE) | (probs > TAU_OCC)
        return float(classified.mean())

    def get_frontiers(self) -> List[Cell]:
        """
        Return free cells that border at least one unknown cell.

        These are safe exploration targets: the robot already knows it can
        stand there, and reaching one lets it observe new territory.
        """
        with self._lock:
            probs = self._sigmoid(self._log_odds)

        # Vectorized masks for the three cell classes
        free_mask = probs < TAU_FREE
        unknown_mask = (probs >= TAU_FREE) & (probs <= TAU_OCC)

        frontiers: List[Cell] = []

        # Scan only the free cells -- candidates for "borders unknown"
        free_rows, free_cols = np.where(free_mask)
        for row, col in zip(free_rows, free_cols):
            if self._has_unknown_neighbor(int(row), int(col), unknown_mask):
                frontiers.append((int(row), int(col)))

        return frontiers

    def _has_unknown_neighbor(
        self, row: int, col: int, unknown_mask: np.ndarray
    ) -> bool:
        """True if any in-bounds 4-neighbor of (row, col) is unknown."""
        for dr, dc in NEIGHBOR_DELTAS:
            nr, nc = row + dr, col + dc

            # Edge-of-grid neighbors just don't exist
            if not (0 <= nr < self._height and 0 <= nc < self._width):
                continue

            if unknown_mask[nr, nc]:
                return True
        return False

    # ----- Planning support (used by navigation.py after exploration) -----

    def get_inflated_grid(self) -> np.ndarray:
        """
        Boolean H x W grid: True = impassable for planning.

        Walls are dilated by INFLATION_CELLS in the 8-connected sense so
        A* keeps physical clearance from them. With inflation_cells=1 and
        1-inch cells, this adds a 1-inch buffer around each wall.
        """
        with self._lock:
            probs = self._sigmoid(self._log_odds)

        # Start from the true wall cells, then grow outward
        blocked = probs > TAU_OCC
        for _ in range(self._inflation_cells):
            blocked = self._dilate_once(blocked)

        return blocked

    @staticmethod
    def _dilate_once(mask: np.ndarray) -> np.ndarray:
        """Grow a boolean mask by one cell in all 8 directions."""
        dilated = mask.copy()

        # Shift the mask in each direction and OR it into the result.
        # Each slice pair says "cells adjacent in this direction are blocked".
        dilated[1:, :] |= mask[:-1, :]       # cell above was blocked
        dilated[:-1, :] |= mask[1:, :]       # cell below was blocked
        dilated[:, 1:] |= mask[:, :-1]       # cell to the left was blocked
        dilated[:, :-1] |= mask[:, 1:]       # cell to the right was blocked
        dilated[1:, 1:] |= mask[:-1, :-1]    # upper-left neighbor blocked
        dilated[1:, :-1] |= mask[:-1, 1:]    # upper-right neighbor blocked
        dilated[:-1, 1:] |= mask[1:, :-1]    # lower-left neighbor blocked
        dilated[:-1, :-1] |= mask[1:, 1:]    # lower-right neighbor blocked

        return dilated

    def free_neighbors(self, cell: Cell, use_inflated: bool = True) -> List[Cell]:
        """4-connected neighbors of cell that are safe to plan through."""
        row, col = cell

        # Pick which "blocked" definition to use for the traversability check
        if use_inflated:
            blocked = self.get_inflated_grid()
        else:
            with self._lock:
                probs = self._sigmoid(self._log_odds)
            blocked = probs > TAU_OCC

        neighbors: List[Cell] = []
        for dr, dc in NEIGHBOR_DELTAS:
            nr, nc = row + dr, col + dc

            if not (0 <= nr < self._height and 0 <= nc < self._width):
                continue
            if not blocked[nr, nc]:
                neighbors.append((nr, nc))
        return neighbors

    # ----- UI export -----

    def snapshot(self) -> MapSnapshot:
        """Point-in-time copy of the full map state for ui.py."""
        with self._lock:
            # Copy under lock so ui.py can read without racing future writes
            log_odds_copy = self._log_odds.copy()

        probs = self._sigmoid(log_odds_copy)

        # Build a classification grid of CellClass values
        classification = np.full(probs.shape, CellClass.UNKNOWN, dtype=np.int8)
        classification[probs < TAU_FREE] = CellClass.FREE
        classification[probs > TAU_OCC] = CellClass.OCCUPIED

        classified_fraction = float(
            ((probs < TAU_FREE) | (probs > TAU_OCC)).mean()
        )

        return MapSnapshot(
            probabilities=probs,
            classification=classification,
            coverage=classified_fraction,
            cell_size_cm=self._cell_size_cm,
            origin_cell=self._origin_cell,
            grid_shape=(self._height, self._width),
        )

    # ----- Persistence -----

    def save(self, path: str, collision_count: int) -> None:
        """Save the full map state to an .npz archive."""
        # Copy under lock so we don't capture a half-written grid
        with self._lock:
            log_odds_copy = self._log_odds.copy()

        np.savez(
            path,
            log_odds=log_odds_copy,
            cell_size_cm=np.array(self._cell_size_cm),
            origin_cell=np.array(self._origin_cell),
            grid_shape=np.array([self._height, self._width]),
            inflation_cells=np.array(self._inflation_cells),
            collision_count=np.array(collision_count),
            timestamp=np.array(time.time()),
        )

    @classmethod
    def load(cls, path: str) -> "Mapper":
        """Rebuild a Mapper from a saved .npz archive."""
        data = np.load(path)

        grid_shape = tuple(int(x) for x in data["grid_shape"])
        origin_cell = tuple(int(x) for x in data["origin_cell"])

        # Reconstruct with the original config, then overwrite the grid
        mapper = cls(
            height=grid_shape[0],
            width=grid_shape[1],
            cell_size_cm=float(data["cell_size_cm"]),
            origin_cell=origin_cell,
            inflation_cells=int(data["inflation_cells"]),
        )
        mapper._log_odds = data["log_odds"].astype(np.float32)
        return mapper

    # ----- Internals -----

    @staticmethod
    def _sigmoid(log_odds: np.ndarray) -> np.ndarray:
        """Vectorized log-odds -> probability conversion."""
        return 1.0 / (1.0 + np.exp(-log_odds))
