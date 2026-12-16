"""Strict closed-loop roundabout trajectory judge (ground-truth scoring ONLY).

Never imported by vision or chassis control code.
Evaluates exact body rectangle footprint (0.28 m x 0.21 m assumed outer body,
distinct from 0.173 m wheel track width), wheel tracks, directed gate sequence,
winding angle around inner island, entry count, minimum clearance, and rejoin
heading error.
"""
from __future__ import annotations

import math
from typing import Any, Dict, Iterable, List, Optional, Tuple
import numpy as np
from scipy.ndimage import distance_transform_edt


# Explicit physical footprint assumption (must be measured on physical car in Stage 6):
# Body length = 0.28 m (+/-0.14 m), body outer width = 0.21 m (+/-0.105 m)
# Wheel track width = 0.173 m (+/-0.0865 m, from CODE/Track_Fsm.h TRACK_WIDTH_M)
BODY_LENGTH_M = 0.28
BODY_WIDTH_M = 0.21
WHEEL_TRACK_M = 0.173


def default_footprint(ppm: float) -> Dict[str, Any]:
    return {
        "length_m": BODY_LENGTH_M,
        "width_m": BODY_WIDTH_M,
        "wheel_track_m": WHEEL_TRACK_M,
        "ppm": float(ppm),
        "body_width_assumed": True,
        "note": "Outer body 0.28x0.21m (not wheel track 0.173m); verify with caliper on real car",
    }


def _wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _pose_tuple(p: Any) -> Tuple[float, float, float]:
    if isinstance(p, (tuple, list)):
        return float(p[0]), float(p[1]), float(p[2])
    return float(p.x), float(p.y), float(p.yaw)


def _segment_crosses_gate(
    p0: Tuple[float, float],
    p1: Tuple[float, float],
    yaw1: float,
    gate: Dict[str, Any],
) -> Tuple[bool, float]:
    """Check if directed segment p0->p1 crosses gate line in gate's forward direction."""
    gx, gy = gate["point"]
    gyaw = float(gate["yaw"])
    half_w = float(gate.get("half_width", 0.30))
    yaw_tol = float(gate.get("yaw_tol", 0.90))

    tx, ty = math.cos(gyaw), math.sin(gyaw)
    nx, ny = -ty, tx

    d0_along = (p0[0] - gx) * tx + (p0[1] - gy) * ty
    d1_along = (p1[0] - gx) * tx + (p1[1] - gy) * ty

    # Forward crossing of the gate plane (from <= 0 to >= 0 with positive motion)
    if not (d0_along <= 0.0 and d1_along >= 0.0 and d1_along > d0_along + 1e-9):
        return False, 0.0

    frac = -d0_along / (d1_along - d0_along)
    ix = p0[0] + frac * (p1[0] - p0[0])
    iy = p0[1] + frac * (p1[1] - p0[1])
    lat = abs((ix - gx) * nx + (iy - gy) * ny)
    if lat > half_w:
        return False, 0.0

    heading_err = _wrap_angle(yaw1 - gyaw)
    if abs(heading_err) > yaw_tol:
        return False, 0.0

    return True, math.degrees(heading_err)


def _pose_in_trap(p: Tuple[float, float, float], trap: Optional[Dict[str, Any]]) -> bool:
    if not trap:
        return False
    tx, ty = trap["point"]
    dist = math.hypot(p[0] - tx, p[1] - ty)
    if dist > float(trap.get("radius", 0.25)):
        return False
    if "yaw" in trap:
        err = abs(_wrap_angle(p[2] - float(trap["yaw"])))
        if err > float(trap.get("yaw_tol", 0.85)):
            return False
    return True


def _check_body_and_clearance(
    x: float,
    y: float,
    yaw: float,
    road_mask: np.ndarray,
    dist_map_m: np.ndarray,
    ppm: float,
    half_l: float,
    half_w: float,
    half_track: float,
) -> Tuple[bool, float, bool]:
    """Return (body_ok, min_clearance_m, wheels_ok) for full 0.28x0.21m rectangle."""
    h_img, w_img = road_mask.shape
    c, s = math.cos(yaw), math.sin(yaw)

    # Check outer corners and wheel contact points first
    corners = [
        (x + c * f - s * l, y + s * f + c * l)
        for f, l in ((-half_l, -half_w), (-half_l, half_w), (half_l, -half_w), (half_l, half_w))
    ]
    wheels = [
        (x - s * (-half_track), y + c * (-half_track)),
        (x - s * (half_track), y + c * (half_track)),
    ]

    def _px_ok(px_m: float, py_m: float) -> Tuple[bool, float]:
        ix, iy = int(math.floor(px_m * ppm)), int(math.floor(py_m * ppm))
        if ix < 0 or iy < 0 or ix >= w_img or iy >= h_img:
            return False, 0.0
        return bool(road_mask[iy, ix]), float(dist_map_m[iy, ix])

    wheels_ok = all(_px_ok(wx, wy)[0] for wx, wy in wheels)

    # Sample perimeter of body rectangle for accurate contour clearance,
    # and test ALL interior pixels of the rectangle for strict zero-clipping.
    arr = np.asarray(corners) * ppm
    lo_x = int(math.floor(arr[:, 0].min()))
    lo_y = int(math.floor(arr[:, 1].min()))
    hi_x = int(math.ceil(arr[:, 0].max())) + 1
    hi_y = int(math.ceil(arr[:, 1].max())) + 1
    if lo_x < 0 or lo_y < 0 or hi_x > w_img or hi_y > h_img:
        return False, 0.0, False

    yy, xx = np.mgrid[lo_y:hi_y, lo_x:hi_x]
    dx = (xx + 0.5) / ppm - x
    dy = (yy + 0.5) / ppm - y
    occupied = (np.abs(c * dx + s * dy) <= half_l) & (np.abs(-s * dx + c * dy) <= half_w)
    if not np.any(occupied):
        ok, clr = _px_ok(x, y)
        return ok, clr, wheels_ok

    sub_road = road_mask[lo_y:hi_y, lo_x:hi_x]
    body_ok = not bool(np.any(occupied & ~sub_road))
    if not body_ok:
        return False, 0.0, wheels_ok

    sub_dist = dist_map_m[lo_y:hi_y, lo_x:hi_x]
    min_clr = float(sub_dist[occupied].min())
    return True, min_clr, wheels_ok


_EDT_CACHE: Dict[Tuple[int, Tuple[int, int], float], np.ndarray] = {}


def _get_dist_map(road_mask: np.ndarray, ppm: float) -> np.ndarray:
    key = (id(road_mask), road_mask.shape, float(ppm))
    cached = _EDT_CACHE.get(key)
    if cached is not None:
        return cached
    # Distance in meters from each road pixel to nearest non-road pixel
    dt_m = distance_transform_edt(road_mask).astype(np.float32) / float(ppm)
    if len(_EDT_CACHE) > 32:
        _EDT_CACHE.clear()
    _EDT_CACHE[key] = dt_m
    return dt_m


def build_scenario_gates(name: str) -> Dict[str, Any]:
    """Build directed gate definitions for ring_right, ring_left, h21_upper_ring, h21_lower_ring, etc."""
    if name == "ring_right":
        # Straight y=2.2 heading East (yaw=0), ring center (4.5, 2.95), R=0.75, inner r=0.525
        cx, cy, r = 4.5, 2.95, 0.75
        road_y = 2.2
        return {
            "name": name,
            "side": +1,
            "island_center": (cx, cy),
            "island_radius_m": r - 0.225,
            "ring_zone_m": r + 0.16,
            "near_mouth_trap": {"point": (3.80, 2.70), "yaw": +0.65 * math.pi, "radius": 0.26, "yaw_tol": 1.05},
            "reverse_exit_trap": {"point": (3.30, road_y), "yaw": math.pi, "radius": 0.26, "yaw_tol": 0.85},
            "sequence": [
                {"name": "approach", "point": (3.30, road_y), "yaw": 0.0, "half_width": 0.30, "yaw_tol": 0.85},
                {"name": "far_entry", "point": (5.12, 2.55), "yaw": +0.34 * math.pi, "half_width": 0.32, "yaw_tol": 0.95},
                {"name": "ring_q1", "point": (cx + r, cy), "yaw": +0.5 * math.pi, "half_width": 0.32, "yaw_tol": 0.95},
                {"name": "ring_q2", "point": (cx, cy + r), "yaw": math.pi, "half_width": 0.32, "yaw_tol": 0.95},
                {"name": "ring_q3", "point": (cx - r, cy), "yaw": -0.5 * math.pi, "half_width": 0.32, "yaw_tol": 0.95},
                {"name": "correct_exit", "point": (4.55, road_y), "yaw": 0.0, "half_width": 0.32, "yaw_tol": 0.85},
                {"name": "rejoin", "point": (5.75, road_y), "yaw": 0.0, "half_width": 0.30, "yaw_tol": 0.75},
            ],
        }
    if name == "ring_left":
        # Exact vertical mirror of ring_right across y=3.0: straight y=3.8 heading East, center (4.5, 3.05)
        cx, cy, r = 4.5, 3.05, 0.75
        road_y = 3.8
        return {
            "name": name,
            "side": -1,
            "island_center": (cx, cy),
            "island_radius_m": r - 0.225,
            "ring_zone_m": r + 0.16,
            "near_mouth_trap": {"point": (3.80, 3.30), "yaw": -0.65 * math.pi, "radius": 0.26, "yaw_tol": 1.05},
            "reverse_exit_trap": {"point": (3.30, road_y), "yaw": math.pi, "radius": 0.26, "yaw_tol": 0.85},
            "sequence": [
                {"name": "approach", "point": (3.30, road_y), "yaw": 0.0, "half_width": 0.30, "yaw_tol": 0.85},
                {"name": "far_entry", "point": (5.12, 3.45), "yaw": -0.34 * math.pi, "half_width": 0.32, "yaw_tol": 0.95},
                {"name": "ring_q1", "point": (cx + r, cy), "yaw": -0.5 * math.pi, "half_width": 0.32, "yaw_tol": 0.95},
                {"name": "ring_q2", "point": (cx, cy - r), "yaw": math.pi, "half_width": 0.32, "yaw_tol": 0.95},
                {"name": "ring_q3", "point": (cx - r, cy), "yaw": +0.5 * math.pi, "half_width": 0.32, "yaw_tol": 0.95},
                {"name": "correct_exit", "point": (4.55, road_y), "yaw": 0.0, "half_width": 0.32, "yaw_tol": 0.85},
                {"name": "rejoin", "point": (5.75, road_y), "yaw": 0.0, "half_width": 0.30, "yaw_tol": 0.75},
            ],
        }
    if name == "h21_upper_ring":
        # H21 upper right ring: tangent straight y=1.502 heading East, island center (2.063, 2.081),
        # r_in=0.361, R_mid=0.586, exits East toward x=3.10 then curves right at x~3.30
        cx, cy, r = 2.063, 2.081, 0.586
        road_y = 1.502
        return {
            "name": name,
            "side": +1,
            "island_center": (cx, cy),
            "island_radius_m": 0.361,
            "ring_zone_m": 0.586 + 0.16,
            "near_mouth_trap": {"point": (1.55, 1.92), "yaw": +0.60 * math.pi, "radius": 0.24, "yaw_tol": 1.05},
            "reverse_exit_trap": {"point": (1.15, road_y), "yaw": math.pi, "radius": 0.24, "yaw_tol": 0.85},
            "sequence": [
                {"name": "approach", "point": (1.20, road_y), "yaw": 0.0, "half_width": 0.30, "yaw_tol": 0.85},
                {"name": "far_entry", "point": (2.56, 1.78), "yaw": +0.34 * math.pi, "half_width": 0.32, "yaw_tol": 0.95},
                {"name": "ring_q1", "point": (cx + r, cy), "yaw": +0.5 * math.pi, "half_width": 0.32, "yaw_tol": 0.95},
                {"name": "ring_q2", "point": (cx, cy + r), "yaw": math.pi, "half_width": 0.32, "yaw_tol": 0.95},
                {"name": "ring_q3", "point": (cx - r, cy), "yaw": -0.5 * math.pi, "half_width": 0.32, "yaw_tol": 0.95},
                {"name": "correct_exit", "point": (2.15, road_y), "yaw": 0.0, "half_width": 0.32, "yaw_tol": 0.85},
                # 0.5m downstream past far mouth (~2.65 + 0.50 = 3.15)
                {"name": "rejoin", "point": (3.15, road_y), "yaw": 0.0, "half_width": 0.32, "yaw_tol": 0.85},
            ],
        }
    if name == "h21_upper_ring_left":
        # Vertical mirror of h21_upper_ring across map height 8.0 m (y' = 8.0 - y)
        base = build_scenario_gates("h21_upper_ring")
        return mirror_gates_y(base, 8.0, "h21_upper_ring_left")
    if name == "h21_lower_ring":
        # H21 lower right ring: tangent straight y=6.492 heading West (yaw=pi),
        # island center (5.280, 5.996), r_in=0.266, R_mid=0.491,
        # exits West along y=6.492 past x=4.70 to rejoin at x=4.15 (before bend at x=3.8)
        cx, cy, r = 5.280, 5.996, 0.491
        road_y = 6.492
        return {
            "name": name,
            "side": +1,
            "island_center": (cx, cy),
            "island_radius_m": 0.266,
            "ring_zone_m": 0.491 + 0.16,
            "near_mouth_trap": {"point": (5.72, 6.14), "yaw": -0.40 * math.pi, "radius": 0.24, "yaw_tol": 1.05},
            "reverse_exit_trap": {"point": (6.20, road_y), "yaw": 0.0, "radius": 0.24, "yaw_tol": 0.85},
            "sequence": [
                {"name": "approach", "point": (6.15, road_y), "yaw": math.pi, "half_width": 0.30, "yaw_tol": 0.85},
                {"name": "far_entry", "point": (4.86, 6.24), "yaw": -0.66 * math.pi, "half_width": 0.32, "yaw_tol": 0.95},
                {"name": "ring_q1", "point": (cx - r, cy), "yaw": -0.5 * math.pi, "half_width": 0.32, "yaw_tol": 0.95},
                {"name": "ring_q2", "point": (cx, cy - r), "yaw": 0.0, "half_width": 0.32, "yaw_tol": 0.95},
                {"name": "ring_q3", "point": (cx + r, cy), "yaw": +0.5 * math.pi, "half_width": 0.32, "yaw_tol": 0.95},
                {"name": "correct_exit", "point": (5.20, road_y), "yaw": math.pi, "half_width": 0.32, "yaw_tol": 0.85},
                # 0.5m downstream past west mouth (~4.75 - 0.50 = 4.25)
                {"name": "rejoin", "point": (4.20, road_y), "yaw": math.pi, "half_width": 0.32, "yaw_tol": 0.85},
            ],
        }
    if name == "h21_lower_ring_left":
        base = build_scenario_gates("h21_lower_ring")
        return mirror_gates_y(base, 8.0, "h21_lower_ring_left")
    raise ValueError(f"Unknown ring scenario gates: {name}")


def mirror_gates_y(gates: Dict[str, Any], map_height_m: float, new_name: str) -> Dict[str, Any]:
    """Mirror a gate set vertically (y -> H - y, yaw -> -yaw, side -> -side)."""
    def _mirror_pt(pt):
        return (float(pt[0]), float(map_height_m - pt[1]))

    out = {
        "name": new_name,
        "side": -int(gates["side"]),
        "island_center": _mirror_pt(gates["island_center"]),
        "island_radius_m": float(gates["island_radius_m"]),
        "ring_zone_m": float(gates["ring_zone_m"]),
        "sequence": [],
    }
    for trap_key in ("near_mouth_trap", "reverse_exit_trap"):
        if trap_key in gates and gates[trap_key]:
            tr = dict(gates[trap_key])
            tr["point"] = _mirror_pt(tr["point"])
            if "yaw" in tr:
                tr["yaw"] = _wrap_angle(-float(tr["yaw"]))
            out[trap_key] = tr
    for g in gates["sequence"]:
        ng = dict(g)
        ng["point"] = _mirror_pt(g["point"])
        ng["yaw"] = _wrap_angle(-float(g["yaw"]))
        out["sequence"].append(ng)
    return out


def score(
    poses: Iterable[Any],
    footprint: Dict[str, Any],
    gates: Dict[str, Any],
    road_mask: np.ndarray,
) -> Dict[str, Any]:
    """Score a trajectory against strict roundabout geometric & topological criteria.

    Args:
        poses: sequence of (x, y, yaw) or Pose objects.
        footprint: dict with length_m, width_m, wheel_track_m, ppm.
        gates: dict built by build_scenario_gates(...).
        road_mask: 2D bool array (True=road, False=off-road/island).

    Returns:
        Structured dictionary with pass/fail status, primary reason, gate progress,
        winding angle, entry count, minimum body clearance, and rejoin heading error.
    """
    pose_list = [_pose_tuple(p) for p in poses]
    if len(pose_list) < 2:
        return {
            "passed": False,
            "reason": "empty_trajectory",
            "gates_passed": [],
            "missing_gates": [g["name"] for g in gates["sequence"]],
            "winding_deg": 0.0,
            "entry_count": 0,
            "min_clearance_m": 0.0,
            "rejoin_heading_err_deg": float("nan"),
            "hit_island": False,
            "off_road": True,
            "near_mouth": False,
            "reverse_exit": False,
            "double_lap": False,
            "first_violation_idx": 0,
            "body_assumption": footprint,
        }

    ppm = float(footprint["ppm"])
    half_l = 0.5 * float(footprint.get("length_m", BODY_LENGTH_M))
    half_w = 0.5 * float(footprint.get("width_m", BODY_WIDTH_M))
    half_track = 0.5 * float(footprint.get("wheel_track_m", WHEEL_TRACK_M))
    dist_map_m = _get_dist_map(road_mask, ppm)

    side = int(gates["side"])  # +1 right (CW in y-down, +angle), -1 left (CCW, -angle)
    icx, icy = gates["island_center"]
    irad = float(gates["island_radius_m"])
    ring_zone = float(gates.get("ring_zone_m", irad + 0.60))
    seq = gates["sequence"]

    next_idx = 0
    gates_passed: List[str] = []
    rejoin_heading_err_deg = float("nan")

    hit_island = False
    off_road = False
    near_mouth = False
    reverse_exit = False
    wrong_direction = False
    double_lap = False
    skipped_ring = False
    first_violation_idx = -1

    min_clearance_m = float("inf")
    winding_rad = 0.0
    max_winding_rad = 0.0
    min_winding_rad = 0.0
    prev_island_ang: Optional[float] = None
    entry_count = 0
    far_entry_gate = next((g for g in seq if g["name"] == "far_entry"), None)
    rejoin_gate = next((g for g in seq if g["name"] == "rejoin"), None)
    last_entry_step = -1000

    for i, (x, y, yaw) in enumerate(pose_list):
        body_ok, clr_m, _wheels_ok = _check_body_and_clearance(
            x, y, yaw, road_mask, dist_map_m, ppm, half_l, half_w, half_track
        )
        if clr_m < min_clearance_m:
            min_clearance_m = clr_m
        if not body_ok:
            dist_ic = math.hypot(x - icx, y - icy)
            if dist_ic <= irad + half_l + 0.06:
                if not hit_island and first_violation_idx < 0:
                    first_violation_idx = i
                hit_island = True
            else:
                if not off_road and first_violation_idx < 0:
                    first_violation_idx = i
                off_road = True

        # Winding angle around island center in expected turn direction (+side)
        ox, oy = x - icx, y - icy
        r_ic = math.hypot(ox, oy)
        if r_ic <= ring_zone:
            ang = math.atan2(oy, ox)
            if prev_island_ang is not None:
                da = _wrap_angle(ang - prev_island_ang) * float(side)
                winding_rad += da
                if winding_rad > max_winding_rad:
                    max_winding_rad = winding_rad
                if winding_rad < min_winding_rad:
                    min_winding_rad = winding_rad
            prev_island_ang = ang
        else:
            prev_island_ang = None

        # Check near-mouth wrong entry BEFORE far_entry is passed
        if "far_entry" not in gates_passed and _pose_in_trap((x, y, yaw), gates.get("near_mouth_trap")):
            if not near_mouth and first_violation_idx < 0:
                first_violation_idx = i
            near_mouth = True

        # Check reverse exit (returning west back onto approach after entering ring)
        if "ring_q2" in gates_passed and _pose_in_trap((x, y, yaw), gates.get("reverse_exit_trap")):
            if not reverse_exit and first_violation_idx < 0:
                first_violation_idx = i
            reverse_exit = True

        if i > 0:
            p0 = (pose_list[i - 1][0], pose_list[i - 1][1])
            p1 = (x, y)

            # Count every crossing of far_entry to detect double-lapping
            if far_entry_gate is not None and (i - last_entry_step) > 15:
                crossed_fe, _ = _segment_crosses_gate(p0, p1, yaw, far_entry_gate)
                if crossed_fe:
                    entry_count += 1
                    last_entry_step = i

            # Check skipped ring (reaches downstream rejoin without ever passing far_entry)
            if rejoin_gate is not None and "far_entry" not in gates_passed:
                crossed_rj, _ = _segment_crosses_gate(p0, p1, yaw, rejoin_gate)
                if crossed_rj and "approach" in gates_passed:
                    if not skipped_ring and first_violation_idx < 0:
                        first_violation_idx = i
                    skipped_ring = True

            # Advance ordered gate sequence (allow multiple consecutive gates on large step)
            while next_idx < len(seq):
                crossed, hdg_err = _segment_crosses_gate(p0, p1, yaw, seq[next_idx])
                if crossed:
                    gname = seq[next_idx]["name"]
                    gates_passed.append(gname)
                    if gname == "rejoin":
                        rejoin_heading_err_deg = hdg_err
                    next_idx += 1
                else:
                    break

    winding_deg = math.degrees(max_winding_rad)
    neg_winding_deg = math.degrees(min_winding_rad)
    if neg_winding_deg < -120.0:
        wrong_direction = True
    if entry_count >= 2 or winding_deg >= 560.0:
        double_lap = True

    missing_gates = [g["name"] for g in seq[next_idx:]]
    all_gates = len(missing_gates) == 0

    # Determine primary failure reason in priority order
    reason = "ok"
    if hit_island:
        reason = "hit_island"
    elif off_road:
        reason = "off_road"
    elif near_mouth:
        reason = "near_mouth"
    elif reverse_exit:
        reason = "reverse_exit"
    elif double_lap:
        reason = "double_lap"
    elif wrong_direction:
        reason = "wrong_direction"
    elif skipped_ring:
        reason = "skipped_ring"
    elif not all_gates:
        if "correct_exit" in gates_passed and "rejoin" not in gates_passed:
            reason = "missed_rejoin"
        elif "far_entry" in gates_passed and "correct_exit" not in gates_passed:
            reason = "stopped_before_exit"
        else:
            reason = "incomplete"
    elif winding_deg < 270.0:
        reason = "insufficient_winding"

    passed = (reason == "ok")
    return {
        "passed": passed,
        "reason": reason,
        "gates_passed": gates_passed,
        "missing_gates": missing_gates,
        "winding_deg": round(winding_deg, 2),
        "entry_count": entry_count,
        "min_clearance_m": round(min_clearance_m if math.isfinite(min_clearance_m) else 0.0, 4),
        "rejoin_heading_err_deg": round(rejoin_heading_err_deg, 2) if math.isfinite(rejoin_heading_err_deg) else float("nan"),
        "hit_island": hit_island,
        "off_road": off_road,
        "near_mouth": near_mouth,
        "reverse_exit": reverse_exit,
        "double_lap": double_lap,
        "wrong_direction": wrong_direction,
        "skipped_ring": skipped_ring,
        "first_violation_idx": first_violation_idx,
        "body_assumption": footprint,
    }


def render_gate_overlay(track_rgb: np.ndarray, ppm: float, gates: Dict[str, Any], out_path: str) -> None:
    """Save a PNG showing road map + all directed gates & traps for visual audit."""
    from PIL import Image, ImageDraw
    img = Image.fromarray(track_rgb.copy())
    draw = ImageDraw.Draw(img)
    icx, icy = gates["island_center"]
    ir = gates["island_radius_m"] * ppm
    draw.ellipse((icx * ppm - ir, icy * ppm - ir, icx * ppm + ir, icy * ppm + ir), outline=(0, 255, 128), width=2)
    for g in gates["sequence"]:
        gx, gy = g["point"]
        gyaw = g["yaw"]
        hw = g.get("half_width", 0.30)
        tx, ty = math.cos(gyaw), math.sin(gyaw)
        nx, ny = -ty, tx
        p0 = ((gx - nx * hw) * ppm, (gy - ny * hw) * ppm)
        p1 = ((gx + nx * hw) * ppm, (gy + ny * hw) * ppm)
        pa = ((gx + tx * 0.25) * ppm, (gy + ty * 0.25) * ppm)
        draw.line([p0, p1], fill=(255, 80, 0), width=3)
        draw.line([(gx * ppm, gy * ppm), pa], fill=(0, 255, 0), width=2)
        draw.text((gx * ppm + 4, gy * ppm - 12), g["name"], fill=(255, 255, 0))
    for trap_key, col in (("near_mouth_trap", (255, 0, 255)), ("reverse_exit_trap", (255, 0, 0))):
        tr = gates.get(trap_key)
        if tr:
            tx, ty = tr["point"]
            rr = tr["radius"] * ppm
            draw.ellipse((tx * ppm - rr, ty * ppm - rr, tx * ppm + rr, ty * ppm + rr), outline=col, width=2)
    img.save(out_path)
