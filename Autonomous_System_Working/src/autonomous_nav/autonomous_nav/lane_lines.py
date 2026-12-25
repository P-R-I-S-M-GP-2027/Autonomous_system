"""
Find lane tape on a shiny floor by its shape instead of its absolute darkness.

Parallel tapes on a flat floor meet at one vanishing point on the horizon. Each
candidate line through such a point is scored by how much darker it is than the
floor on both sides, averaged over its whole length. Reflections brighten the
tape and floor together, and speckles average out, so neither looks like tape.
"""

from typing import List, NamedTuple, Optional, Tuple

import cv2
import numpy as np


LINE_TOP_RATIO = 0.34  # Search below this row, where the tape is wide enough.


class TapeLine(NamedTuple):
    """Line x = vanish_x + slope * (row - horizon) with its mean contrast."""

    slope: float
    vanish_x: float
    score: float

    def x_at(self, row: float, horizon: float) -> float:
        """Return the column of the line at an image row."""
        return self.vanish_x + self.slope * (row - horizon)


def tape_contrast(
    gray: np.ndarray, rows: np.ndarray, horizon: float, tape_slope: float
) -> np.ndarray:
    """Return how much darker each pixel's strip is than the floor beside it."""
    w = gray.shape[1]
    out = np.full((len(rows), w), np.nan, np.float32)
    cols = np.arange(w)
    for i, row in enumerate(rows):
        half = max(1, int(round(0.5 * tape_slope * (row - horizon))))
        total = np.concatenate(([0.0], np.cumsum(gray[row], dtype=np.float64)))
        inner = slice(3 * half + 1, w - 3 * half - 1)
        c = cols[inner]
        if not len(c):
            continue
        # Skip one half width on each side, where the tape edge is blurred.
        centre = (total[c + half + 1] - total[c - half]) / (2 * half + 1)
        side = half + 1
        left = (total[c - 2 * half + 1] - total[c - 2 * half + 1 - side]) / side
        right = (total[c + 2 * half + side] - total[c + 2 * half]) / side
        floor = np.minimum(left, right)
        out[i, inner] = np.clip((floor - centre) / np.maximum(floor, 20.0), -0.3, 0.5)
    return out


def find_tape_lines(
    bgr: np.ndarray,
    horizon_ratio: float,
    tape_slope: float,
    min_contrast: float,
    top_ratio: float = LINE_TOP_RATIO,
    max_vanish_offset: float = 0.40,
    min_rows: float = 0.12,
) -> Tuple[List[TapeLine], float]:
    """Return tape lines from left to right, and the horizon row."""
    h, w = bgr.shape[:2]
    horizon = h * horizon_ratio
    gray = cv2.GaussianBlur(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), (3, 9), 0)
    rows = np.arange(int(h * top_ratio), h - 2, max(1, h // 80))
    contrast = tape_contrast(gray, rows, horizon, tape_slope)
    valid = ~np.isnan(contrast)
    contrast = np.where(valid, contrast, 0.0)

    slopes = np.arange(-4.0, 4.001, 0.05)
    vanish = np.arange(w * (0.5 - max_vanish_offset), w * (0.5 + max_vanish_offset), w / 80)
    depth = rows - horizon

    def score(vx: np.ndarray, sl: np.ndarray) -> np.ndarray:
        x = np.rint(vx[:, None, None] + sl[None, :, None] * depth).astype(np.int32)
        inside = (x >= 0) & (x < w)
        x = np.clip(x, 0, w - 1)
        r = np.arange(len(rows))
        inside &= valid[r, x]
        values = contrast[r, x] * inside
        best = np.zeros(inside.shape[:2])
        count = np.zeros(inside.shape[:2])
        total = np.zeros(inside.shape[:2])
        # Grow the line upward from the robot, so that floor beyond the end of
        # the tape does not hide the piece that is left.
        stops = [int(len(rows) * f) for f in (1.0, 0.8, 0.65, 0.4, 0.0)]
        for end, start in zip(stops, stops[1:]):
            count += inside[:, :, start:end].sum(axis=2)
            total += values[:, :, start:end].sum(axis=2)
            # A few rows can match by chance, so short lines need more contrast.
            weight = np.sqrt(np.minimum(1.0, count / (0.3 * len(rows))))
            mean = weight * total / np.maximum(count, 1)
            best = np.maximum(best, np.where(count >= min_rows * len(rows), mean, 0.0))
        return best

    def refine(line: TapeLine) -> TapeLine:
        # Let each tape move a little on its own, in case the camera pitches.
        vx = np.arange(line.vanish_x - 12, line.vanish_x + 12.1, 2.0)
        sl = np.arange(line.slope - 0.12, line.slope + 0.121, 0.02)
        local = score(vx, sl)
        a, b = np.unravel_index(int(np.argmax(local)), local.shape)
        return TapeLine(float(sl[b]), float(vx[a]), float(local[a, b]))

    coarse = score(vanish, slopes)
    evidence = (np.maximum(coarse - 0.5 * min_contrast, 0.0) ** 2).sum(axis=1)
    if evidence.max() <= 0.0:
        return [], horizon
    best = vanish[int(np.argmax(evidence))]
    fine_v = np.arange(best - w / 80, best + w / 80 + 0.1, 2.0)
    fine_s = np.arange(-4.0, 4.001, 0.04)
    fine = score(fine_v, fine_s)
    k = int(np.argmax((np.maximum(fine - 0.5 * min_contrast, 0.0) ** 2).sum(axis=1)))
    profile = fine[k].copy()

    lines = []
    while len(lines) < 4:
        j = int(np.argmax(profile))
        if profile[j] < min_contrast:
            break
        lines.append(TapeLine(float(fine_s[j]), float(fine_v[k]), float(profile[j])))
        profile[np.abs(fine_s - fine_s[j]) < 0.6] = 0.0
    return sorted(refine(line) for line in lines), horizon


def pick_lane(
    lines: List[TapeLine], horizon: float, height: int, width: int,
    max_offset: float = np.inf,
) -> Tuple[Optional[TapeLine], Optional[TapeLine]]:
    """
    Return the nearest lines on each side of the robot at the image bottom.

    Lines further than max_offset pixels per row below the horizon belong to
    another lane or to the walls.
    """
    bottom = height - 1
    offsets = [(t.x_at(bottom, horizon) - width / 2.0) / (bottom - horizon) for t in lines]
    left = [t for t, off in zip(lines, offsets) if -max_offset <= off < 0.0]
    right = [t for t, off in zip(lines, offsets) if 0.0 <= off <= max_offset]
    return (left[-1] if left else None), (right[0] if right else None)
