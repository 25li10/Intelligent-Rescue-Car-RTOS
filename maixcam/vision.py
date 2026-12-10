"""Vision decision pipeline for single-axis pitch MaixCAM on Intelligent Rescue Car.

Separates pure geometric/rule processing and spatial motion estimation (fully testable
on desktop Python) from the lightweight MaixPy C++ blob/binary extraction wrapper.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, List, Optional, Sequence, Tuple

from .config import RescueVisionConfig
from .protocol import (
    CAMERA_VIEW_FAR,
    CAMERA_VIEW_NEAR,
    CAMERA_VIEW_TRANSITION,
    MISSION_DROP_BACKOUT_VERIFY,
    MISSION_DROP_OPEN_AND_PUSH,
    TARGET_BLACK_CORE,
    TARGET_CYAN_HAZARD,
    TARGET_GREEN_MATERIAL,
    TARGET_NONE,
    TARGET_ORANGE_CASUALTY,
    TEAM_BLUE,
    TEAM_RED,
    VIS_FLAG_CORRAL_SAFE,
    VIS_FLAG_DROP_BASELINE_READY,
    VIS_FLAG_DROP_CONFIRMED,
    VIS_FLAG_DROP_PATH_CLEAR,
    VIS_FLAG_GATE_OPEN_SETTLED_ACK,
    VIS_FLAG_HOME_HALF_MATCH,
    VIS_FLAG_HOME_VALID,
    VIS_FLAG_MOTION_STALLED,
    VIS_FLAG_OPPONENT_NEAR,
    VIS_FLAG_OPPONENT_ZONE_NEAR,
    VIS_FLAG_PRE_MATCH_GEN_SHIFT,
    VIS_FLAG_RAMP_VISIBLE,
    VIS_FLAG_REAR_CLEAR,
    VIS_FLAG_SETTLE_GEN_SHIFT,
    VIS_FLAG_SWEEP_CLEAR,
    VIS_FLAG_TARGET_VALID,
    VisionState,
)

_SURFACE_LABELS = ("purple_ramp", "red_zone", "blue_zone")
_OBJECT_LABELS = ("green", "black", "orange", "cyan")


@dataclass(frozen=True)
class DropBaseline:
    team: int
    first_green_unlocked: bool
    carrying_casualty: bool
    expected_cargo: Tuple[int, int, int]
    target_half_counts: Tuple[int, int, int]
    other_half_counts: Tuple[int, int, int]
    misplaced_counts: Tuple[int, int, int]


@dataclass(frozen=True)
class Blob:
    label: str  # green, black, orange, cyan, unknown, red_zone, blue_zone, purple_ramp, opponent
    x: int
    y: int
    w: int
    h: int
    pixels: int
    density: float = 1.0  # pixels / (w * h)
    in_corral: Optional[bool] = None
    in_sweep: Optional[bool] = None
    from_yolo: bool = False
    score: Optional[float] = None
    divider_x: Optional[float] = None

    @property
    def cx(self) -> float:
        return self.x + 0.5 * self.w

    @property
    def cy(self) -> float:
        return self.y + 0.5 * self.h

    @property
    def x2(self) -> int:
        return self.x + self.w

    @property
    def y2(self) -> int:
        return self.y + self.h


def _rects_intersect(ax: int, ay: int, aw: int, ah: int, bx: int, by: int, bw: int, bh: int) -> bool:
    return ax < bx + bw and ax + aw > bx and ay < by + bh and ay + ah > by


def _rect_intersection(
    ax: int, ay: int, aw: int, ah: int, bx: int, by: int, bw: int, bh: int
) -> Optional[Tuple[int, int, int, int]]:
    ix1 = max(ax, bx)
    iy1 = max(ay, by)
    ix2 = min(ax + aw, bx + bw)
    iy2 = min(ay + ah, by + bh)
    if ix2 <= ix1 or iy2 <= iy1:
        return None
    return (ix1, iy1, ix2, iy2)


def _rect_union_area(rects: Sequence[Tuple[int, int, int, int]]) -> int:
    """Exact area of the union of axis-aligned rectangles (x1, y1, x2, y2)."""
    if not rects:
        return 0
    xs = sorted({x for r in rects for x in (r[0], r[2])})
    total = 0
    for i in range(len(xs) - 1):
        x1, x2 = xs[i], xs[i + 1]
        if x2 <= x1:
            continue
        intervals = sorted((r[1], r[3]) for r in rects if r[0] < x2 and r[2] > x1)
        if not intervals:
            continue
        cur_y1, cur_y2 = intervals[0]
        y_len = 0
        for y1, y2 in intervals[1:]:
            if y1 <= cur_y2:
                if y2 > cur_y2:
                    cur_y2 = y2
            else:
                y_len += cur_y2 - cur_y1
                cur_y1, cur_y2 = y1, y2
        y_len += cur_y2 - cur_y1
        total += (x2 - x1) * y_len
    return total


def _lab_ranges_overlap(a: Sequence[int], b: Sequence[int]) -> bool:
    return (
        a[0] <= b[1]
        and b[0] <= a[1]
        and a[2] <= b[3]
        and b[2] <= a[3]
        and a[4] <= b[5]
        and b[4] <= a[5]
    )


def _find_blobs_fast(img, thresholds, *, x_stride: int = 2, y_stride: int = 2, **kwargs):
    """Call MaixPy/OpenMV find_blobs using fast strided scanning."""
    try:
        return img.find_blobs(thresholds, x_stride=x_stride, y_stride=y_stride, **kwargs)
    except TypeError:
        return img.find_blobs(thresholds, **kwargs)


def _min_area_for_label(label: str, cfg: RescueVisionConfig) -> int:
    if label.endswith("_zone"):
        return cfg.min_zone_pixels
    if label == "cyan":
        return cfg.min_hazard_pixels
    if label == "purple_ramp":
        return cfg.min_ramp_pixels
    if label == "opponent":
        return cfg.min_opponent_pixels
    return cfg.min_block_pixels


def _is_verified_object_blob(blob: Blob, min_pixels: int, cfg: Optional[RescueVisionConfig] = None) -> bool:
    if blob.label == "cyan":
        if blob.from_yolo:
            req = cfg.yolo_min_box_pixels if cfg is not None else min_pixels
        else:
            req = cfg.min_hazard_pixels if cfg is not None else min_pixels
        return blob.pixels >= req
    if blob.label not in ("green", "black", "orange"):
        return False
    if blob.from_yolo:
        min_px = cfg.yolo_min_box_pixels if cfg is not None else min_pixels
        max_px = cfg.yolo_max_box_pixels if cfg is not None else 24000
        if blob.pixels < min_px or blob.pixels > max_px:
            return False
        aspect = max(blob.w, blob.h) / max(1, min(blob.w, blob.h))
        return aspect <= 4.0
    min_px = cfg.min_block_pixels if cfg is not None else min_pixels
    max_px = cfg.max_block_pixels if cfg is not None else 9500
    if blob.pixels < min_px or blob.pixels > max_px:
        return False
    if blob.label == "black":
        min_density = cfg.min_black_density if cfg is not None else 0.42
        aspect = max(blob.w, blob.h) / max(1, min(blob.w, blob.h))
        if blob.density < min_density or aspect > 2.2:
            return False
    return True


def _group_unique_pixels(items: Sequence[Tuple[Tuple[int, int, int, int], float, int]]) -> int:
    """Estimate unique pixels using uniform density within each bounding box."""
    if not items:
        return 0
    xs = sorted({x for r, _, _ in items for x in (r[0], r[2])})
    ys = sorted({y for r, _, _ in items for y in (r[1], r[3])})
    cell_sum = 0.0
    for i in range(len(xs) - 1):
        x1, x2 = xs[i], xs[i + 1]
        if x2 <= x1:
            continue
        dx = x2 - x1
        for j in range(len(ys) - 1):
            y1, y2 = ys[j], ys[j + 1]
            if y2 <= y1:
                continue
            max_d = 0.0
            for r, d, _ in items:
                if r[0] <= x1 and r[2] >= x2 and r[1] <= y1 and r[3] >= y2:
                    if d > max_d:
                        max_d = d
            if max_d > 0.0:
                cell_sum += dx * (y2 - y1) * max_d
    cap_sum = sum(px for _, _, px in items)
    return min(int(round(cell_sum)), cap_sum)


def _unique_explained_pixels(
    fg: Blob,
    explaining_blobs: Sequence[Blob],
    cfg: Optional[RescueVisionConfig] = None,
) -> Tuple[int, int]:
    """Return estimated explained pixels and exact bounding-box union area clipped to fg."""
    clipped: List[Tuple[str, Tuple[int, int, int, int], float, int]] = []
    for eb in explaining_blobs:
        inter = _rect_intersection(fg.x, fg.y, fg.w, fg.h, eb.x, eb.y, eb.w, eb.h)
        if inter is None:
            continue
        ia = (inter[2] - inter[0]) * (inter[3] - inter[1])
        eff_d = min(1.0, max(0.0, eb.pixels / float(max(1, eb.w * eb.h))))
        est_px = min(eb.pixels, ia, int(round(ia * eff_d)))
        if est_px <= 0:
            continue
        clipped.append((eb.label, inter, eff_d, est_px))

    if not clipped:
        return 0, 0

    union_area = _rect_union_area([r for _, r, _, _ in clipped])
    if cfg is None:
        unique_px = _group_unique_pixels([(r, d, px) for _, r, d, px in clipped])
        return min(unique_px, union_area), union_area

    n = len(clipped)
    visited = [False] * n
    total_px = 0
    for i in range(n):
        if visited[i]:
            continue
        stack = [i]
        visited[i] = True
        group_items: List[Tuple[Tuple[int, int, int, int], float, int]] = []
        while stack:
            idx = stack.pop()
            lbl_a, rect_a, d_a, px_a = clipped[idx]
            group_items.append((rect_a, d_a, px_a))
            lab_a = cfg.lab_thresholds.get(lbl_a)
            for j in range(n):
                if visited[j]:
                    continue
                lbl_b = clipped[j][0]
                lab_b = cfg.lab_thresholds.get(lbl_b)
                if lbl_a == lbl_b or lab_a is None or lab_b is None or _lab_ranges_overlap(lab_a, lab_b):
                    visited[j] = True
                    stack.append(j)
        total_px += _group_unique_pixels(group_items)

    return min(total_px, union_area), union_area


def classify_unknown_foreground(
    fg_blobs: Iterable[Blob],
    known_blobs: Iterable[Blob],
    min_pixels: int,
    coverage_threshold: float = 0.70,
    cfg: Optional[RescueVisionConfig] = None,
    surface_blobs: Iterable[Blob] = (),
) -> List[Blob]:
    """Flag foreground blobs not accounted for by unique verified pixels."""
    verified_objects = [
        b for b in known_blobs if b.label in _OBJECT_LABELS and _is_verified_object_blob(b, min_pixels, cfg)
    ]
    verified_surfaces = [b for b in surface_blobs if b.label in _SURFACE_LABELS and b.pixels > 0]
    explaining = verified_objects + verified_surfaces

    unknowns: List[Blob] = []
    for fg in fg_blobs:
        if fg.pixels < min_pixels:
            continue
        fg_area = max(1, fg.w * fg.h)
        explained_px, union_area = _unique_explained_pixels(fg, explaining, cfg=cfg)
        unexplained_px = max(0, fg.pixels - explained_px)
        pixel_coverage = explained_px / float(max(1, fg.pixels))
        area_coverage = union_area / float(fg_area)
        if (
            unexplained_px >= min_pixels
            or pixel_coverage < coverage_threshold
            or (area_coverage < coverage_threshold and explained_px < fg.pixels)
        ):
            unknowns.append(Blob("unknown", fg.x, fg.y, fg.w, fg.h, fg.pixels, fg.density))
    return unknowns


def _merge_adjacent_unknowns(cands: Sequence[Blob]) -> List[Blob]:
    """Merge touching/1-px-adjacent unexplained blobs without merging distant regions."""
    clusters = [[b.x, b.y, b.x2, b.y2, b.pixels] for b in cands if b.pixels > 0]
    changed = True
    while changed and len(clusters) > 1:
        changed = False
        next_clusters: List[List[int]] = []
        while clusters:
            ax1, ay1, ax2, ay2, apx = clusters.pop(0)
            i = 0
            while i < len(clusters):
                bx1, by1, bx2, by2, bpx = clusters[i]
                if ax1 <= bx2 and ax2 >= bx1 and ay1 <= by2 and ay2 >= by1:
                    nx1 = min(ax1, bx1)
                    ny1 = min(ay1, by1)
                    nx2 = max(ax2, bx2)
                    ny2 = max(ay2, by2)
                    area = max(1, (nx2 - nx1) * (ny2 - ny1))
                    ax1, ay1, ax2, ay2, apx = nx1, ny1, nx2, ny2, min(area, apx + bpx)
                    clusters.pop(i)
                    changed = True
                else:
                    i += 1
            next_clusters.append([ax1, ay1, ax2, ay2, apx])
        clusters = next_clusters
    out: List[Blob] = []
    for x1, y1, x2, y2, px in clusters:
        w = max(1, x2 - x1)
        h = max(1, y2 - y1)
        out.append(Blob("unknown", x1, y1, w, h, px, min(1.0, px / float(w * h))))
    return out


def _blob_in_roi(blob: Blob, roi: Sequence[int]) -> bool:
    return _rects_intersect(blob.x, blob.y, blob.w, blob.h, roi[0], roi[1], roi[2], roi[3])


def _label_to_target_type(label: str) -> int:
    mapping = {
        "green": TARGET_GREEN_MATERIAL,
        "black": TARGET_BLACK_CORE,
        "orange": TARGET_ORANGE_CASUALTY,
        "cyan": TARGET_CYAN_HAZARD,
    }
    return mapping.get(label, TARGET_NONE)


class SpatialMotionEstimator:
    """Exposure-invariant 2D block-matching motion estimator on a small grayscale grid."""

    def __init__(
        self,
        width: int = 16,
        height: int = 12,
        search_radius: int = 3,
        min_texture_std: float = 6.0,
        static_sad_max: float = 4.5,
        min_cells_per_s: float = 3.0,
    ) -> None:
        self.width = width
        self.height = height
        self.search_radius = search_radius
        self.min_texture_std = min_texture_std
        self.static_sad_max = static_sad_max
        self.min_cells_per_s = min_cells_per_s
        self._prev_norm: Optional[List[float]] = None
        self._prev_time_s: Optional[float] = None

    def reset(self) -> None:
        self._prev_norm = None
        self._prev_time_s = None

    def update(self, grid: Sequence[float], now_s: float, wheels_moving: bool) -> Tuple[bool, float]:
        """Return (is_visually_stalled, estimated_speed_cells_per_s)."""
        expected = self.width * self.height
        if len(grid) != expected:
            self.reset()
            return False, 0.0

        mean = sum(grid) / float(expected)
        cur_norm = [float(v) - mean for v in grid]
        variance = sum(v * v for v in cur_norm) / float(expected)
        texture_std = math.sqrt(variance)

        if self._prev_norm is None or self._prev_time_s is None:
            self._prev_norm = cur_norm
            self._prev_time_s = now_s
            return False, 0.0

        dt_s = now_s - self._prev_time_s
        prev_norm = self._prev_norm
        self._prev_norm = cur_norm
        self._prev_time_s = now_s

        # Skip expensive 2D block matching when wheels are stationary or texture is flat.
        if not wheels_moving or dt_s < 0.01 or dt_s > 0.5 or texture_std < self.min_texture_std:
            return False, 0.0

        r = self.search_radius
        w = self.width
        h = self.height
        best_dx = 0
        best_dy = 0
        best_sad = float("inf")
        best_dist_sq = 0
        sad_zero = float("inf")
        inv_count = 1.0 / float(max(1, (h - 2 * r) * (w - 2 * r)))

        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                total = 0.0
                for y in range(r, h - r):
                    row_prev = y * w
                    row_cur = (y + dy) * w + dx
                    for x in range(r, w - r):
                        diff = cur_norm[row_cur + x] - prev_norm[row_prev + x]
                        total += diff if diff >= 0.0 else -diff
                sad = total * inv_count
                dist_sq = dx * dx + dy * dy
                if dx == 0 and dy == 0:
                    sad_zero = sad
                if (sad < best_sad - 1e-6) or (abs(sad - best_sad) <= 1e-6 and dist_sq < best_dist_sq):
                    best_sad = sad
                    best_dx = dx
                    best_dy = dy
                    best_dist_sq = dist_sq

        if sad_zero <= self.static_sad_max and sad_zero <= best_sad + 0.5:
            best_dx = 0
            best_dy = 0

        disp_cells = math.hypot(best_dx, best_dy)
        speed_cells_per_s = disp_cells / dt_s
        stalled = speed_cells_per_s < self.min_cells_per_s and sad_zero <= self.static_sad_max
        return stalled, speed_cells_per_s


class RescueVisionProcessor:
    """Converts raw frame blobs + MC02 context into compact VisionState frames."""

    def __init__(self, config: RescueVisionConfig) -> None:
        config.validate()
        self.cfg = config
        self._frame_seq = 0
        self._drop_baseline: Optional[DropBaseline] = None

    def reset_drop_baseline(self) -> None:
        self._drop_baseline = None

    def bearing_mrad(self, cx: float) -> int:
        # Positive error means target is to the LEFT of image center (matches +omega CCW).
        half_w = 0.5 * self.cfg.frame_width
        norm = (half_w - cx) / max(1.0, half_w)
        hfov_rad = math.radians(self.cfg.camera_hfov_deg)
        return int(round(norm * 0.5 * hfov_rad * 1000.0))

    def estimate_far_distance_mm(self, bottom_y: int) -> int:
        dy = max(8, bottom_y - self.cfg.far_horizon_y)
        dist = int(round(self.cfg.far_dist_k / dy))
        return max(80, min(3000, dist))

    def _is_valid_target_block(self, blob: Blob) -> bool:
        return blob.label in ("green", "black", "orange") and _is_verified_object_blob(
            blob, self.cfg.min_block_pixels, self.cfg
        )

    def _select_best_target(
        self,
        blocks: List[Blob],
        first_green_unlocked: bool,
        hazards: List[Blob],
    ) -> Optional[Blob]:
        # Rule priority: before unlock ONLY green; after unlock orange (15) > black (10) > green (5).
        priority = {"orange": 3, "black": 2, "green": 1}
        candidates: List[Tuple[int, int, float, Blob]] = []
        for b in blocks:
            if b.label not in priority:
                continue
            if not first_green_unlocked and b.label != "green":
                continue
            hazard_penalty = 0
            for hz in hazards:
                if abs(b.cx - hz.cx) < 42 and abs(b.cy - hz.cy) < 36:
                    hazard_penalty = 1
                    break
            dist_mm = self.estimate_far_distance_mm(b.y2)
            candidates.append(
                (
                    -priority[b.label],
                    hazard_penalty,
                    dist_mm + 0.4 * abs(self.bearing_mrad(b.cx)),
                    b,
                )
            )
        if not candidates:
            return None
        candidates.sort(key=lambda item: (item[0], item[1], item[2]))
        return candidates[0][3]

    def _zone_half_bounds(
        self, home: Blob, team: int, carrying_casualty: bool
    ) -> Tuple[Tuple[float, float], Tuple[float, float], float]:
        """Return ((target_x1, target_x2), (other_x1, other_x2), aim_x) past the 20 mm divider."""
        material_left = (
            self.cfg.material_half_on_left_red if team == TEAM_RED else self.cfg.material_half_on_left_blue
        )
        want_left = (not carrying_casualty) if material_left else carrying_casualty
        divider_x = float(home.divider_x) if home.divider_x is not None else home.cx
        margin = float(self.cfg.half_match_margin_px)
        left_bounds = (float(home.x), divider_x - margin)
        right_bounds = (divider_x + margin, float(home.x2))
        if want_left:
            return left_bounds, right_bounds, 0.5 * (home.x + divider_x)
        return right_bounds, left_bounds, 0.5 * (divider_x + home.x2)

    def _target_half_bounds(self, home: Blob, team: int, carrying_casualty: bool) -> Tuple[float, float, float]:
        target_bounds, _, aim_x = self._zone_half_bounds(home, team, carrying_casualty)
        return target_bounds[0], target_bounds[1], aim_x

    def _is_valid_trip_cargo(
        self,
        cargo: Tuple[int, int, int],
        first_green_unlocked: bool,
        carrying_casualty: bool,
        max_materials_per_trip: int,
    ) -> bool:
        g, b, o = cargo
        if not first_green_unlocked:
            return g == 1 and b == 0 and o == 0
        if carrying_casualty:
            return o == 1 and g == 0 and b == 0
        limit = max(1, min(3, max_materials_per_trip))
        return 1 <= (g + b) <= limit and o == 0

    def _partition_home_blocks(
        self,
        home: Blob,
        assoc_ramp: Blob,
        blocks: List[Blob],
        target_bounds: Tuple[float, float],
        other_bounds: Tuple[float, float],
    ) -> Tuple[Tuple[int, int, int], Tuple[int, int, int], Tuple[int, int, int]]:
        """Partition blocks in/on home or ramp into (target_half, other_half, misplaced) counts."""
        inner_limit_y = min(home.y2, assoc_ramp.y)
        ramp_bot_y = assoc_ramp.y2
        seam_x1 = min(home.x, assoc_ramp.x)
        seam_x2 = max(home.x2, assoc_ramp.x2)
        tgt = [0, 0, 0]
        oth = [0, 0, 0]
        mis = [0, 0, 0]
        idx_map = {"green": 0, "black": 1, "orange": 2}
        for b in blocks:
            idx = idx_map.get(b.label)
            if idx is None:
                continue
            in_home = _rects_intersect(b.x, b.y, b.w, b.h, home.x, home.y, home.w, home.h)
            on_full_ramp = _rects_intersect(b.x, b.y, b.w, b.h, assoc_ramp.x, assoc_ramp.y, assoc_ramp.w, assoc_ramp.h)
            in_home_ramp_seam = b.y < ramp_bot_y and b.y2 > inner_limit_y and b.x < seam_x2 and b.x2 > seam_x1
            on_ramp = on_full_ramp or in_home_ramp_seam
            if not (in_home or on_ramp):
                continue
            if not on_ramp and b.y >= home.y and b.y2 <= inner_limit_y:
                if target_bounds[1] > target_bounds[0] and b.x >= target_bounds[0] and b.x2 <= target_bounds[1]:
                    tgt[idx] += 1
                    continue
                if other_bounds[1] > other_bounds[0] and b.x >= other_bounds[0] and b.x2 <= other_bounds[1]:
                    oth[idx] += 1
                    continue
            mis[idx] += 1
        return (tgt[0], tgt[1], tgt[2]), (oth[0], oth[1], oth[2]), (mis[0], mis[1], mis[2])

    def _select_own_home_blob(self, own_zones: List[Blob]) -> Optional[Blob]:
        """Return the whole safe-zone blob, merging two LAB halves split by the 20 mm black divider."""
        min_yolo_zone_px = max(self.cfg.yolo_min_box_pixels, 200)
        yolo_zones = [z for z in own_zones if z.from_yolo and z.pixels >= min_yolo_zone_px]
        if yolo_zones:
            return max(yolo_zones, key=lambda z: (z.score or 0.0, z.pixels))

        min_half_px = max(1, self.cfg.min_zone_pixels // 2)
        lab_zones = sorted(
            (z for z in own_zones if not z.from_yolo and z.pixels >= min_half_px),
            key=lambda z: z.pixels,
            reverse=True,
        )
        if len(lab_zones) >= 2:
            a, b = sorted((lab_zones[0], lab_zones[1]), key=lambda z: z.cx)
            v_overlap = min(a.y2, b.y2) - max(a.y, b.y)
            min_h = max(1, min(a.h, b.h))
            max_h = max(1, max(a.h, b.h))
            gap_x = b.x - a.x2
            max_div_gap = max(self.cfg.half_match_margin_px * 2, int(0.35 * max(a.w, b.w)))
            area_ratio = min(a.pixels, b.pixels) / float(max(1, max(a.pixels, b.pixels)))
            total_px = a.pixels + b.pixels
            if (
                total_px >= self.cfg.min_zone_pixels
                and v_overlap >= 0.50 * min_h
                and (min_h / float(max_h)) >= 0.55
                and area_ratio >= 0.35
                and 0 <= gap_x <= max_div_gap
                and (b.cx - a.cx) > abs(b.cy - a.cy)
            ):
                ux1 = min(a.x, b.x)
                uy1 = min(a.y, b.y)
                ux2 = max(a.x2, b.x2)
                uy2 = max(a.y2, b.y2)
                uw = max(1, ux2 - ux1)
                uh = max(1, uy2 - uy1)
                return Blob(
                    label=a.label,
                    x=ux1,
                    y=uy1,
                    w=uw,
                    h=uh,
                    pixels=total_px,
                    density=min(1.0, total_px / float(uw * uh)),
                    from_yolo=False,
                    divider_x=0.5 * (a.x2 + b.x),
                )
        full_lab = [z for z in lab_zones if z.pixels >= self.cfg.min_zone_pixels]
        return full_lab[0] if full_lab else None

    def _lab_frame_front_edge(self, img, home: Blob, frame: Blob) -> Optional[Blob]:
        """Extract the lower front ramp strip from a 4-sided connected purple frame."""
        threshold = [tuple(self.cfg.lab_thresholds["purple_ramp"])]
        inset = home.w // 5
        left, width = home.x + inset, home.w - 2 * inset
        top = home.y2
        if width < 2 or frame.y2 <= top:
            return None
        core_min = max(12, self.cfg.min_ramp_pixels // 6)
        core = _find_blobs_fast(
            img,
            threshold,
            x_stride=2,
            y_stride=1,
            roi=(left, top, width, frame.y2 - top),
            pixels_threshold=core_min,
            area_threshold=core_min,
            merge=True,
        )
        candidates = [
            b
            for b in core
            if b.y() <= top + self.cfg.ramp_home_max_gap_px and b.w() >= int(0.6 * width) and b.w() > b.h()
        ]
        if len(candidates) != 1:
            return None
        y, h = int(candidates[0].y()), int(candidates[0].h())
        strip = _find_blobs_fast(
            img,
            threshold,
            x_stride=2,
            y_stride=1,
            roi=(frame.x, y, frame.w, h),
            pixels_threshold=self.cfg.min_ramp_pixels,
            area_threshold=self.cfg.min_ramp_pixels,
            merge=True,
        )
        for b in strip:
            if b.x() <= left and b.x() + b.w() >= left + width:
                return Blob(
                    "purple_ramp",
                    int(b.x()),
                    y,
                    int(b.w()),
                    h,
                    int(b.pixels()),
                    min(1.0, b.pixels() / float(max(1, int(b.w()) * h))),
                )
        return None

    def _evaluate_home_zone(
        self,
        zones: List[Blob],
        ramps: List[Blob],
        team: int,
        carrying_casualty: bool,
        aligned_img=None,
    ) -> Tuple[Optional[Blob], Optional[Blob], bool, bool, int, int]:
        own_label = "red_zone" if team == TEAM_RED else ("blue_zone" if team == TEAM_BLUE else "")
        opp_label = "blue_zone" if team == TEAM_RED else ("red_zone" if team == TEAM_BLUE else "")

        min_yolo_zone_px = max(self.cfg.yolo_min_box_pixels, 200)
        own_zones = [z for z in zones if z.label == own_label]
        opp_zones = [
            z
            for z in zones
            if z.label == opp_label
            and z.pixels >= (min_yolo_zone_px if z.from_yolo else self.cfg.min_zone_pixels)
        ]
        opp_near = any(z.y2 >= self.cfg.opponent_zone_near_y for z in opp_zones)

        home = self._select_own_home_blob(own_zones)
        if home is None:
            return None, None, False, opp_near, 0, 0
        half_x1, half_x2, aim_x = self._target_half_bounds(home, team, carrying_casualty)
        home_err_mrad = self.bearing_mrad(aim_x)

        max_gap = max(0, int(self.cfg.ramp_home_max_gap_px))
        if home.from_yolo:
            min_ramp_y = max(home.y + int(0.35 * home.h), home.y2 - max_gap)
            assoc_ramps = [
                r
                for r in ramps
                if r.x < home.x2
                and r.x2 > home.x
                and r.y > home.y + int(0.35 * home.h)
                and r.y >= home.y2 - r.h - max_gap
                and r.y <= home.y2 + max_gap
                and r.y2 >= min_ramp_y
            ]
        else:
            if aligned_img is not None:
                candidates = []
                for r in ramps:
                    if (
                        not r.from_yolo
                        and r.x <= home.x
                        and r.x2 >= home.x2
                        and r.y < home.y
                        and r.y2 > home.y2
                    ):
                        edge = self._lab_frame_front_edge(aligned_img, home, r)
                        if edge is not None:
                            candidates.append(edge)
                    else:
                        candidates.append(r)
                ramps = candidates
            assoc_ramps = [
                r
                for r in ramps
                if r.x < home.x2
                and r.x2 > home.x
                and r.y > home.y
                and r.y >= home.y2 - max(r.h, max_gap)
                and r.y <= home.y2 + max_gap
                and r.y2 >= home.y2 - max_gap
            ]
        assoc_ramp = assoc_ramps[0] if len(assoc_ramps) == 1 else None
        ramp_y = assoc_ramp.y2 if assoc_ramp is not None else home.y2
        home_dist_mm = self.estimate_far_distance_mm(ramp_y)

        center_x = 0.5 * self.cfg.frame_width
        half_corral = float(self.cfg.corral_align_half_w_px)
        half_matches = (
            half_x2 > half_x1
            and (center_x - half_corral) >= half_x1
            and (center_x + half_corral) <= half_x2
        )

        return home, assoc_ramp, half_matches, opp_near, home_err_mrad, home_dist_mm

    def _is_drop_path_hazards_clear(
        self,
        home: Optional[Blob],
        assoc_ramp: Optional[Blob],
        hazards: List[Blob],
        unknowns: List[Blob],
    ) -> bool:
        if home is None or assoc_ramp is None:
            return False
        corral_roi = self.cfg.near_corral_roi
        drop_roi = self.cfg.near_drop_roi
        top_y = min(home.y, corral_roi[1])
        bot_y = max(home.y2, corral_roi[1] + corral_roi[3])
        corridor_roi = [corral_roi[0], top_y, corral_roi[2], max(1, bot_y - top_y)]
        ramp_inner_y = min(home.y2, assoc_ramp.y)
        ramp_bot_y = assoc_ramp.y2
        for bad in hazards + unknowns:
            in_home = _rects_intersect(bad.x, bad.y, bad.w, bad.h, home.x, home.y, home.w, home.h)
            on_ramp = bad.y < ramp_bot_y and bad.y2 > ramp_inner_y
            if in_home or on_ramp or _blob_in_roi(bad, drop_roi) or _blob_in_roi(bad, corridor_roi):
                return False
        return True

    def _update_drop_baseline(
        self,
        home: Optional[Blob],
        assoc_ramp: Optional[Blob],
        blocks: List[Blob],
        corral_cargo: Tuple[int, int, int],
        corral_safe: bool,
        drop_path_hazards_clear: bool,
        team: int,
        first_green_unlocked: bool,
        carrying_casualty: bool,
        max_materials_per_trip: int,
        mission_state: Optional[int],
        gate_closed: Optional[bool],
        gate_settled: Optional[bool],
        drop_pushing: bool,
    ) -> Tuple[bool, Tuple[int, int, int]]:
        _ = gate_settled
        if drop_pushing or (mission_state is not None and mission_state != MISSION_DROP_OPEN_AND_PUSH):
            return False, (0, 0, 0)
        if not corral_safe or not drop_path_hazards_clear or home is None or assoc_ramp is None:
            if gate_closed is True:
                self._drop_baseline = None
            return False, (0, 0, 0)

        target_bounds, other_bounds, _ = self._zone_half_bounds(home, team, carrying_casualty)
        if target_bounds[1] <= target_bounds[0]:
            return False, (0, 0, 0)
        tgt_cnt, oth_cnt, mis_cnt = self._partition_home_blocks(home, assoc_ramp, blocks, target_bounds, other_bounds)

        if not self._is_valid_trip_cargo(corral_cargo, first_green_unlocked, carrying_casualty, max_materials_per_trip):
            return False, mis_cnt

        if mis_cnt != (0, 0, 0):
            if gate_closed is True or self._drop_baseline is None:
                self._drop_baseline = None
            return False, mis_cnt

        if gate_closed is True:
            self._drop_baseline = DropBaseline(
                team=team,
                first_green_unlocked=first_green_unlocked,
                carrying_casualty=carrying_casualty,
                expected_cargo=corral_cargo,
                target_half_counts=tgt_cnt,
                other_half_counts=oth_cnt,
                misplaced_counts=mis_cnt,
            )
            return True, mis_cnt

        if gate_closed is False:
            if self._drop_baseline is None:
                return False, mis_cnt
            prev = self._drop_baseline
            exact_match = (
                corral_cargo == prev.expected_cargo
                and tgt_cnt == prev.target_half_counts
                and oth_cnt == prev.other_half_counts
                and mis_cnt == (0, 0, 0)
            )
            if exact_match:
                return True, mis_cnt
            if sum(corral_cargo) > sum(prev.expected_cargo):
                self._drop_baseline = None
            return False, mis_cnt

        if self._drop_baseline is None:
            self._drop_baseline = DropBaseline(
                team=team,
                first_green_unlocked=first_green_unlocked,
                carrying_casualty=carrying_casualty,
                expected_cargo=corral_cargo,
                target_half_counts=tgt_cnt,
                other_half_counts=oth_cnt,
                misplaced_counts=mis_cnt,
            )
            return True, mis_cnt

        prev = self._drop_baseline
        if corral_cargo == prev.expected_cargo and tgt_cnt == prev.target_half_counts and oth_cnt == prev.other_half_counts:
            return True, mis_cnt
        if sum(corral_cargo) > sum(prev.expected_cargo):
            self._drop_baseline = None
        return False, mis_cnt

    def _verify_drop_inside_correct_half(
        self,
        home: Optional[Blob],
        assoc_ramp: Optional[Blob],
        blocks: List[Blob],
        hazards: List[Blob],
        unknowns: List[Blob],
        corral_empty: bool,
        team: int,
        first_green_unlocked: bool,
        carrying_casualty: bool,
        max_materials_per_trip: int,
        mission_state: Optional[int] = None,
    ) -> bool:
        base = self._drop_baseline
        if base is None or base.misplaced_counts != (0, 0, 0) or not corral_empty or home is None or assoc_ramp is None:
            return False
        if mission_state is not None and mission_state != MISSION_DROP_BACKOUT_VERIFY:
            return False
        if (
            base.team != team
            or base.first_green_unlocked != first_green_unlocked
            or base.carrying_casualty != carrying_casualty
        ):
            return False
        if not self._is_valid_trip_cargo(
            base.expected_cargo, first_green_unlocked, carrying_casualty, max_materials_per_trip
        ):
            return False

        target_bounds, other_bounds, _ = self._zone_half_bounds(home, team, carrying_casualty)
        if target_bounds[1] <= target_bounds[0]:
            return False

        if not self._is_drop_path_hazards_clear(home, assoc_ramp, hazards, unknowns):
            return False

        tgt_now, oth_now, mis_now = self._partition_home_blocks(home, assoc_ramp, blocks, target_bounds, other_bounds)
        if mis_now != (0, 0, 0):
            return False

        delta_target = (
            tgt_now[0] - base.target_half_counts[0],
            tgt_now[1] - base.target_half_counts[1],
            tgt_now[2] - base.target_half_counts[2],
        )
        if delta_target != base.expected_cargo:
            return False

        for i in range(3):
            if oth_now[i] > base.other_half_counts[i]:
                return False
            if base.expected_cargo[i] > 0 and oth_now[i] != base.other_half_counts[i]:
                return False

        return True

    def process(
        self,
        blobs: Iterable[Blob],
        camera_near_cmd: bool,
        camera_settled: bool,
        team: int,
        first_green_unlocked: bool,
        carrying_casualty: bool = False,
        max_materials_per_trip: int = 1,
        motion_stalled: bool = False,
        rear_clear: bool = False,
        mission_state: Optional[int] = None,
        gate_closed: Optional[bool] = None,
        gate_settled: Optional[bool] = None,
        drop_pushing: bool = False,
        wheels_moving: bool = False,
        pre_match_settle_gen: int = 0,
        gate_settle_gen: int = 0,
        aligned_img=None,
    ) -> VisionState:
        self._frame_seq = (self._frame_seq + 1) & 0xFFFF
        view = CAMERA_VIEW_TRANSITION
        if camera_settled:
            view = CAMERA_VIEW_NEAR if camera_near_cmd else CAMERA_VIEW_FAR

        if view == CAMERA_VIEW_FAR or (
            mission_state is not None
            and mission_state not in (MISSION_DROP_OPEN_AND_PUSH, MISSION_DROP_BACKOUT_VERIFY)
        ):
            self._drop_baseline = None
        elif self._drop_baseline is not None and (
            self._drop_baseline.team != team
            or self._drop_baseline.first_green_unlocked != first_green_unlocked
            or self._drop_baseline.carrying_casualty != carrying_casualty
        ):
            self._drop_baseline = None

        all_blobs = list(blobs)
        hazards: List[Blob] = []
        blocks: List[Blob] = []
        unknowns: List[Blob] = []
        for b in all_blobs:
            min_hz = self.cfg.yolo_min_box_pixels if b.from_yolo else self.cfg.min_hazard_pixels
            if b.label == "cyan":
                if b.pixels >= min_hz:
                    hazards.append(b)
            elif b.label in ("green", "black", "orange"):
                if self._is_valid_target_block(b):
                    blocks.append(b)
                elif b.pixels >= min_hz:
                    unknowns.append(b)
            elif b.label == "unknown":
                if b.pixels >= min_hz:
                    unknowns.append(b)

        zones = [b for b in all_blobs if b.label in ("red_zone", "blue_zone")]
        ramps = [b for b in all_blobs if b.label == "purple_ramp" and b.pixels >= self.cfg.min_ramp_pixels]
        opponents = [
            b
            for b in all_blobs
            if b.label == "opponent"
            and b.pixels >= (self.cfg.yolo_min_box_pixels if b.from_yolo else self.cfg.min_opponent_pixels)
        ]

        flags = 0
        if rear_clear:
            flags |= VIS_FLAG_REAR_CLEAR
        if ramps:
            flags |= VIS_FLAG_RAMP_VISIBLE
        if any(op.y2 >= self.cfg.opponent_near_y for op in opponents):
            flags |= VIS_FLAG_OPPONENT_NEAR
        if motion_stalled:
            flags |= VIS_FLAG_MOTION_STALLED

        state = VisionState(frame_seq=self._frame_seq, camera_view=view, confidence=0)

        home, assoc_ramp, half_match, opp_zone_near, home_err, home_dist = self._evaluate_home_zone(
            zones, ramps, team, carrying_casualty, aligned_img
        )
        if opp_zone_near:
            flags |= VIS_FLAG_OPPONENT_ZONE_NEAR
        if home is not None:
            flags |= VIS_FLAG_HOME_VALID
            state.home_err_x_mrad = home_err
            state.home_dist_mm = home_dist
            if half_match:
                flags |= VIS_FLAG_HOME_HALF_MATCH
            if not home.from_yolo and home.divider_x is not None and assoc_ramp is not None:
                # Ignore the black divider bar separating two LAB-detected safe-zone halves.
                halves = sorted(
                    (z for z in zones if z.label == home.label and not z.from_yolo),
                    key=lambda z: z.pixels,
                    reverse=True,
                )[:2]
                if len(halves) == 2:
                    left, right = sorted(halves, key=lambda z: z.cx)
                    top, bottom = max(left.y, right.y), min(left.y2, right.y2)
                    unknowns = [
                        b
                        for b in unknowns
                        if not (
                            b.label == "black"
                            and not b.from_yolo
                            and b.x >= left.x2 - 2
                            and b.x2 <= right.x + 2
                            and b.y >= top - 2
                            and b.y2 <= bottom + 2
                            and b.h > 2.2 * b.w
                        )
                    ]

        if view == CAMERA_VIEW_FAR:
            if (
                not camera_near_cmd
                and camera_settled
                and gate_closed is False
                and gate_settled is True
                and 1 <= pre_match_settle_gen <= 3
            ):
                flags |= (pre_match_settle_gen & 0x3) << VIS_FLAG_PRE_MATCH_GEN_SHIFT
            best = self._select_best_target(blocks, first_green_unlocked, hazards)
            if best is not None:
                flags |= VIS_FLAG_TARGET_VALID
                state.target_type = _label_to_target_type(best.label)
                state.target_err_x_mrad = self.bearing_mrad(best.cx)
                state.target_dist_mm = self.estimate_far_distance_mm(best.y2)
                state.confidence = (
                    max(1, min(100, int(round(best.score * 100.0))))
                    if best.score is not None
                    else 90
                )
            elif home is not None:
                state.confidence = 85
            else:
                state.confidence = 70

        elif view == CAMERA_VIEW_NEAR:
            corral_roi = self.cfg.near_corral_roi
            sweep_roi = self.cfg.near_sweep_roi

            def _in_corral(b: Blob) -> bool:
                return b.in_corral if b.in_corral is not None else _blob_in_roi(b, corral_roi)

            def _in_sweep(b: Blob) -> bool:
                return b.in_sweep if b.in_sweep is not None else _blob_in_roi(b, sweep_roi)

            green_cnt = sum(1 for b in blocks if b.label == "green" and _in_corral(b))
            black_cnt = sum(1 for b in blocks if b.label == "black" and _in_corral(b))
            orange_cnt = sum(1 for b in blocks if b.label == "orange" and _in_corral(b))
            cyan_cnt = sum(1 for b in hazards if _in_corral(b))
            unknown_cnt = sum(1 for b in unknowns if _in_corral(b))

            state.corral_green_cnt = min(255, green_cnt)
            state.corral_black_cnt = min(255, black_cnt)
            state.corral_orange_cnt = min(255, orange_cnt)
            state.corral_cyan_cnt = min(255, cyan_cnt)
            state.corral_unknown_cnt = min(255, unknown_cnt)

            corral_safe = cyan_cnt == 0 and unknown_cnt == 0
            if corral_safe:
                flags |= VIS_FLAG_CORRAL_SAFE

            sweep_occupied = any(_in_sweep(b) for b in blocks + hazards + unknowns)
            if not sweep_occupied:
                flags |= VIS_FLAG_SWEEP_CLEAR

            _ = wheels_moving
            drop_path_hazards_clear = self._is_drop_path_hazards_clear(home, assoc_ramp, hazards, unknowns)

            baseline_ok, mis_cnt = self._update_drop_baseline(
                home=home,
                assoc_ramp=assoc_ramp,
                blocks=blocks,
                corral_cargo=(green_cnt, black_cnt, orange_cnt),
                corral_safe=corral_safe,
                drop_path_hazards_clear=drop_path_hazards_clear,
                team=team,
                first_green_unlocked=first_green_unlocked,
                carrying_casualty=carrying_casualty,
                max_materials_per_trip=max_materials_per_trip,
                mission_state=mission_state,
                gate_closed=gate_closed,
                gate_settled=gate_settled,
                drop_pushing=drop_pushing,
            )

            corral_empty = (
                green_cnt == 0 and black_cnt == 0 and orange_cnt == 0 and cyan_cnt == 0 and unknown_cnt == 0
            )
            if drop_path_hazards_clear:
                flags |= VIS_FLAG_DROP_PATH_CLEAR

            in_pre_push_phase = (mission_state is None or mission_state == MISSION_DROP_OPEN_AND_PUSH) and not drop_pushing
            baseline_ready = (
                in_pre_push_phase
                and baseline_ok
                and corral_safe
                and drop_path_hazards_clear
                and mis_cnt == (0, 0, 0)
            )
            if baseline_ready:
                flags |= VIS_FLAG_DROP_BASELINE_READY

            if gate_closed is False and gate_settled is True and baseline_ready:
                flags |= VIS_FLAG_GATE_OPEN_SETTLED_ACK
                if 1 <= gate_settle_gen <= 3:
                    flags |= (gate_settle_gen & 0x3) << VIS_FLAG_SETTLE_GEN_SHIFT
            elif gate_closed is True and gate_settled is True and 1 <= gate_settle_gen <= 3:
                flags |= (gate_settle_gen & 0x3) << VIS_FLAG_SETTLE_GEN_SHIFT

            if self._verify_drop_inside_correct_half(
                home=home,
                assoc_ramp=assoc_ramp,
                blocks=blocks,
                hazards=hazards,
                unknowns=unknowns,
                corral_empty=corral_empty,
                team=team,
                first_green_unlocked=first_green_unlocked,
                carrying_casualty=carrying_casualty,
                max_materials_per_trip=max_materials_per_trip,
                mission_state=mission_state,
            ):
                flags |= VIS_FLAG_DROP_CONFIRMED

            state.confidence = 92

        state.flags = flags
        return state


def extract_blobs_from_maix_image(img, cfg: RescueVisionConfig, scan_unknown_near: bool = False) -> List[Blob]:
    """Fast C++ LAB blob detection on MaixPy image with lightweight near-view unknown scan."""
    blobs: List[Blob] = []
    verified_objects: List[Blob] = []
    verified_surfaces: List[Blob] = []
    verified_surface_labels: set[str] = set()
    fw, fh = cfg.frame_width, cfg.frame_height

    ordered_labels = [lbl for lbl in (_SURFACE_LABELS + _OBJECT_LABELS) if lbl in cfg.lab_thresholds]
    for lbl in cfg.lab_thresholds:
        if lbl not in ordered_labels:
            ordered_labels.append(lbl)

    for label in ordered_labels:
        thresh = cfg.lab_thresholds[label]
        min_area = _min_area_for_label(label, cfg)
        found = _find_blobs_fast(
            img,
            [tuple(thresh)],
            x_stride=2,
            y_stride=2,
            pixels_threshold=min_area,
            area_threshold=min_area,
            merge=(label == "opponent"),
        )
        for item in found:
            bx = int(item.x())
            by = int(item.y())
            bw = max(1, int(item.w()))
            bh = max(1, int(item.h()))
            px = int(item.pixels())
            if px < min_area:
                continue
            blob = Blob(label, bx, by, bw, bh, px, min(1.0, px / float(bw * bh)))
            blobs.append(blob)
            if label in _SURFACE_LABELS:
                verified_surfaces.append(blob)
                verified_surface_labels.add(label)
            elif label in _OBJECT_LABELS and _is_verified_object_blob(blob, cfg.min_hazard_pixels, cfg):
                verified_objects.append(blob)

    if not scan_unknown_near:
        return blobs

    def _clip_roi(r: Sequence[int]) -> Optional[Tuple[int, int, int, int]]:
        x1 = max(0, int(r[0]))
        y1 = max(0, int(r[1]))
        x2 = min(fw, int(r[0]) + int(r[2]))
        y2 = min(fh, int(r[1]) + int(r[3]))
        return (x1, y1, x2 - x1, y2 - y1) if (x2 > x1 and y2 > y1) else None

    scan_rois: List[Tuple[int, int, int, int]] = []
    for raw_roi in (cfg.near_corral_roi, cfg.near_sweep_roi, cfg.near_drop_roi):
        clipped = _clip_roi(raw_roi)
        if clipped is not None and clipped not in scan_rois:
            scan_rois.append(clipped)

    corral_roi = cfg.near_corral_roi
    sweep_roi = cfg.near_sweep_roi

    if hasattr(img, "crop") and hasattr(img, "binary"):
        # Fast C++ binary mask: anything matching neither floor, blocks, nor active surfaces is unknown.
        known_thresholds = [list(cfg.arena_floor_lab)]
        for lbl in _OBJECT_LABELS:
            if lbl in cfg.lab_thresholds:
                known_thresholds.append(list(cfg.lab_thresholds[lbl]))
        for lbl in verified_surface_labels:
            if lbl in cfg.lab_thresholds:
                known_thresholds.append(list(cfg.lab_thresholds[lbl]))
        black = [(0, 40, -128, 127, -128, 127)]
        seen_rects: set[Tuple[int, int, int, int]] = set()
        for rx, ry, rw, rh in scan_rois:
            mask = img.crop(rx, ry, rw, rh).binary(known_thresholds, invert=False, copy=True)
            found_unk = _find_blobs_fast(
                mask,
                black,
                x_stride=2,
                y_stride=2,
                pixels_threshold=cfg.min_hazard_pixels,
                area_threshold=cfg.min_hazard_pixels,
                merge=False,
            )
            for item in found_unk:
                ux = rx + int(item.x())
                uy = ry + int(item.y())
                uw = max(1, int(item.w()))
                uh = max(1, int(item.h()))
                upx = int(item.pixels())
                if upx < cfg.min_hazard_pixels:
                    continue
                rect = (ux, uy, uw, uh)
                if rect in seen_rects:
                    continue
                seen_rects.add(rect)
                blobs.append(
                    Blob(
                        "unknown",
                        ux,
                        uy,
                        uw,
                        uh,
                        upx,
                        min(1.0, upx / float(uw * uh)),
                        in_corral=_rects_intersect(ux, uy, uw, uh, *corral_roi),
                        in_sweep=_rects_intersect(ux, uy, uw, uh, *sweep_roi),
                    )
                )
        return blobs

    # Lightweight fallback for images exposing only find_blobs() (e.g. desktop unit test mocks).
    raw_fg: List[Blob] = []
    for rx, ry, rw, rh in scan_rois:
        fg_found = _find_blobs_fast(
            img,
            [tuple(cfg.arena_floor_lab)],
            x_stride=2,
            y_stride=2,
            roi=(rx, ry, rw, rh),
            pixels_threshold=cfg.min_hazard_pixels,
            area_threshold=cfg.min_hazard_pixels,
            invert=True,
            merge=False,
        )
        for item in fg_found:
            fx = int(item.x())
            fy = int(item.y())
            fw_b = max(1, int(item.w()))
            fh_b = max(1, int(item.h()))
            fpx = int(item.pixels())
            if fpx >= cfg.min_hazard_pixels:
                raw_fg.append(Blob("unknown", fx, fy, fw_b, fh_b, fpx, min(1.0, fpx / float(fw_b * fh_b))))
    if raw_fg:
        unknowns = classify_unknown_foreground(
            fg_blobs=raw_fg,
            known_blobs=verified_objects,
            min_pixels=cfg.min_hazard_pixels,
            cfg=cfg,
            surface_blobs=verified_surfaces,
        )
        for unk in _merge_adjacent_unknowns(unknowns):
            blobs.append(
                Blob(
                    "unknown",
                    unk.x,
                    unk.y,
                    unk.w,
                    unk.h,
                    unk.pixels,
                    unk.density,
                    in_corral=_rects_intersect(unk.x, unk.y, unk.w, unk.h, *corral_roi),
                    in_sweep=_rects_intersect(unk.x, unk.y, unk.w, unk.h, *sweep_roi),
                )
            )
    return blobs
