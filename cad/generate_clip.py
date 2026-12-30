#!/usr/bin/env python3
"""
Parametric build123d CAD generator for the 38 mm Roland drum rack wire clamp.

Architecture:
  3-Part Rotary Spiral Cam-Claw Split Collar + 20 x 28 mm PLA spring-gate cable bay
  * Zero screws, zero zip ties, zero metal pins/springs, zero supports (100% PLA)
  * Top (+Y): Full-height captive 225° C-socket (Part 1) + Ø9.50 mm barrel arch-over arm (Part 3)
  * Bottom (-Y): Open Ø6.0 mm hinge pin (Part 1) + 215° wrap-under J-hook (Part 2)
  * Clamping: 3 sculpted C² over-center spiral detents (Relaxed / Nominal / Tight)
  * Release: Lift the curved thumb lever with one finger to drop clamping tension to zero
  * Cable bay: 4.0 mm solid bridge, 20 x 28 mm pocket, tapered 1.65 -> 1.52 -> 1.76 mm PLA spring flap

Default outputs (relative to the repository root):
  - models/3mf/roland_wire_clamp_38mm_print_plate.3mf
  - models/3mf/roland_wire_clamp_38mm_{main_body,front_saddle,cam_lever}.3mf
  - models/step/roland_wire_clamp_38mm_{assembly,main_body,front_saddle,cam_lever}.step
  - docs/{clip_overview,clip_cross_section,cam_lever_detail}.png
"""

from __future__ import annotations

import argparse
import math
import sys
import time
import zipfile
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import List, Sequence, Tuple

from build123d import (
    Align,
    Axis,
    BuildLine,
    BuildSketch,
    CenterArc,
    Compound,
    Cylinder,
    FontStyle,
    Line,
    Location,
    Locations,
    Mesher,
    Plane,
    Polygon,
    Text,
    ThreePointArc,
    chamfer,
    export_step,
    extrude,
    fillet,
    make_face,
    revolve,
)


# ---------------------------------------------------------------------------
# Core parametric dimensions (mm / deg)
# ---------------------------------------------------------------------------
TUBE_D = 38.0
R_TUBE = TUBE_D / 2.0  # 19.00
CLIP_H = 24.0
CLEAR = 0.22  # Proven PLA radial bearing/hinge clearance

# Shared pivot & center coordinates
CAM_O = (0.0, 28.0)         # Part 1 C-socket & Part 3 cam barrel center
H_PIV = (0.5, -27.0)        # Part 1 bottom hinge pin & Part 2 J-hook center
P2_LOCKED_CX = -0.25        # Part 2 bore center at locked Stop 3 (flush preload)

# Part 1 tube cradle & bearing/pin
P1_R_BORE = 19.00
P1_R_OUTER = 22.80
P1_A_START = 85.0           # +85 deg CCW through 180 deg to 278 deg (193 deg wrap)
P1_A_SWEEP = 193.0
R_EYE_OUT = 7.90
R_EYE_IN = 4.97             # Ø9.94 mm bore for Ø9.50 mm barrel (0.22 mm radial clear)
R_BARREL = 4.75             # Ø9.50 mm solid PLA barrel
R_PIN = 3.00                # Ø6.00 mm hinge pin

# Part 2 front saddle, J-hook, flex neck & catch lug
P2_R_BORE = 19.00
P2_R_OUTER = 22.80
P2_A_START = -68.0
P2_A_SWEEP = 134.0          # -68 deg to +66 deg
R_HOOK_IN = R_PIN + CLEAR   # 3.22 mm
R_HOOK_OUT = 6.20           # 2.98 mm wall thickness
LUG_C = (12.80, 27.50)      # Catch lug center at locked Stop 3
R_LUG = 3.20                # Ø6.40 mm rounded catch lug

def log(msg: str):
    print(msg, flush=True)


def _catmull_rom_2d(
    pts: Sequence[Tuple[float, float]],
    n_per_seg: int = 10,
    t0: Tuple[float, float] | None = None,
    t1: Tuple[float, float] | None = None,
) -> List[Tuple[float, float]]:
    """Uniform Catmull-Rom 2D spline with exact start/end tangent control.

    In standard Catmull-Rom, tangent at P[0] is 0.5 * (P[1] - p_start), so setting
    p_start = P[1] - 2 * t0 matches tangent t0 exactly (and likewise for t1).
    """
    p_list = [(float(p[0]), float(p[1])) for p in pts]
    if t0 is not None:
        p_start = (p_list[1][0] - 2.0 * t0[0], p_list[1][1] - 2.0 * t0[1])
    else:
        p_start = (2.0 * p_list[0][0] - p_list[1][0], 2.0 * p_list[0][1] - p_list[1][1])
    if t1 is not None:
        p_end = (p_list[-2][0] + 2.0 * t1[0], p_list[-2][1] + 2.0 * t1[1])
    else:
        p_end = (2.0 * p_list[-1][0] - p_list[-2][0], 2.0 * p_list[-1][1] - p_list[-2][1])
    ext = [p_start] + p_list + [p_end]
    out: List[Tuple[float, float]] = []
    for i in range(len(p_list) - 1):
        p0, p1, p2, p3 = ext[i], ext[i + 1], ext[i + 2], ext[i + 3]
        steps = n_per_seg if i < len(p_list) - 2 else n_per_seg + 1
        for k in range(steps):
            t = k / n_per_seg
            t2, t3 = t * t, t * t * t
            x = 0.5 * (
                (2.0 * p1[0])
                + (-p0[0] + p2[0]) * t
                + (2.0 * p0[0] - 5.0 * p1[0] + 4.0 * p2[0] - p3[0]) * t2
                + (-p0[0] + 3.0 * p1[0] - 3.0 * p2[0] + p3[0]) * t3
            )
            y = 0.5 * (
                (2.0 * p1[1])
                + (-p0[1] + p2[1]) * t
                + (2.0 * p0[1] - 5.0 * p1[1] + 4.0 * p2[1] - p3[1]) * t2
                + (-p0[1] + 3.0 * p1[1] - 3.0 * p2[1] + p3[1]) * t3
            )
            out.append((x, y))
    return out


def _spiral_r_clean(deg: float) -> float:
    """Smooth monotone spiral baseline with 3 sculpted raised-cosine detent scallops."""
    if deg < -29.0:
        u = (-29.0 - deg) / 4.0
        r_base = 17.08 + 0.062 * (-29.0 - deg) + 1.77 * (u ** 2.2)
    elif deg <= -8.5:
        t = (deg - (-29.0)) / (-8.5 - (-29.0))
        r_base = 17.08 - 1.66 * t + 0.44 * t * t
    else:
        r_base = 15.86

    def _bell(d: float, center: float, hw: float, amp: float) -> float:
        x = (d - center) / hw
        if abs(x) >= 1.0:
            return 0.0
        return amp * (0.5 * (1.0 + math.cos(math.pi * x))) ** 1.15

    r = r_base + _bell(deg, -24.2, 4.4, 0.56) + _bell(deg, -13.8, 4.4, 0.52)
    if deg > -8.5:
        u = min(1.0, (deg - (-8.5)) / (-2.2 - (-8.5)))
        s = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
        r = 15.86 + (16.20 - 15.86) * s
    return r


def _arc_points(cx: float, cy: float, r: float, a0_deg: float, a1_deg: float, n: int) -> List[Tuple[float, float]]:
    pts = []
    for i in range(n + 1):
        a = math.radians(a0_deg + (a1_deg - a0_deg) * i / n)
        pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return pts


def _cam_polar(r: float, deg: float) -> Tuple[float, float]:
    a = math.radians(deg)
    return (CAM_O[0] + r * math.cos(a), CAM_O[1] + r * math.sin(a))


def _annular_sector_solid(cx: float, cy: float, r_in: float, r_out: float, a_start_deg: float, a_sweep_deg: float, height: float):
    a0 = math.radians(a_start_deg)
    a1 = math.radians(a_start_deg + a_sweep_deg)
    p_out_0 = (cx + r_out * math.cos(a0), cy + r_out * math.sin(a0))
    p_out_1 = (cx + r_out * math.cos(a1), cy + r_out * math.sin(a1))
    p_in_0 = (cx + r_in * math.cos(a0), cy + r_in * math.sin(a0))
    p_in_1 = (cx + r_in * math.cos(a1), cy + r_in * math.sin(a1))
    with BuildSketch(Plane.XY) as sk:
        with BuildLine():
            CenterArc((cx, cy), r_out, a_start_deg, a_sweep_deg)
            Line(p_out_1, p_in_1)
            CenterArc((cx, cy), r_in, a_start_deg + a_sweep_deg, -a_sweep_deg)
            Line(p_in_0, p_out_0)
        make_face()
    return extrude(sk.sketch, amount=height)


def _make_ribs_compound_extrude(
    cx: float,
    cy: float,
    specs: Sequence[Tuple[float, float]],
    r_base: float,
    height: float,
    base_w: float = 1.18,
):
    hw = base_w / 2.0
    embed = 0.45
    with BuildSketch(Plane.XY) as sk:
        for angle_deg, r_tip in specs:
            ang = math.radians(angle_deg)
            ux, uy = math.cos(ang), math.sin(ang)
            tx, ty = -uy, ux
            p_emb_l = (cx + (r_base + embed) * ux - hw * tx, cy + (r_base + embed) * uy - hw * ty)
            p_bas_l = (cx + r_base * ux - hw * tx, cy + r_base * uy - hw * ty)
            p_crest = (cx + r_tip * ux, cy + r_tip * uy)
            p_bas_r = (cx + r_base * ux + hw * tx, cy + r_base * uy + hw * ty)
            p_emb_r = (cx + (r_base + embed) * ux + hw * tx, cy + (r_base + embed) * uy + hw * ty)
            with BuildLine():
                Line(p_emb_l, p_bas_l)
                ThreePointArc(p_bas_l, p_crest, p_bas_r)
                Line(p_bas_r, p_emb_r)
                Line(p_emb_r, p_emb_l)
            make_face()
    return extrude(sk.sketch, amount=height)


def _axial_notch_cutter(r_start: float, r_end: float, z_center: float, z_span: float = 1.2, step_r: float = 0.20, a0_deg: float = 154.0, a1_deg: float = 206.0):
    half_outer = z_span / 2.0
    half_inner = max(0.20, half_outer - step_r)
    with BuildSketch(Plane.XZ) as sk:
        Polygon(
            (r_start, z_center - half_outer),
            (r_end, z_center - half_inner),
            (r_end, z_center + half_inner),
            (r_start, z_center + half_outer),
            align=None,
        )
    return revolve(sk.sketch, axis=Axis.Z, revolution_arc=a1_deg - a0_deg).rotate(Axis.Z, a0_deg)


def _bore_chamfer_cutter(cx: float, cy: float, r_bore: float, z_edge: float, is_bottom: bool, ch: float = 0.55):
    r_in = r_bore - 1.20
    r_out = r_bore + ch
    if is_bottom:
        pts = [(r_in, z_edge - 0.10), (r_out + 0.10, z_edge - 0.10), (r_in, z_edge + ch + 1.20)]
    else:
        pts = [(r_in, z_edge + 0.10), (r_out + 0.10, z_edge + 0.10), (r_in, z_edge - ch - 1.20)]
    with BuildSketch(Plane.XZ) as sk:
        Polygon(*pts, align=None)
    return revolve(sk.sketch, axis=Axis.Z, revolution_arc=360.0).translate((cx, cy, 0.0))


def _outer_pin_chamfer_cutter(cx: float, cy: float, r_pin: float, z_edge: float, is_bottom: bool, ch: float = 0.45):
    r_out = r_pin + 1.00
    r_in = r_pin - ch
    if is_bottom:
        pts = [(r_in - 0.10, z_edge - 0.10), (r_out, z_edge - 0.10), (r_out, z_edge + ch + 1.00)]
    else:
        pts = [(r_in - 0.10, z_edge + 0.10), (r_out, z_edge + 0.10), (r_out, z_edge - ch - 1.00)]
    with BuildSketch(Plane.XZ) as sk:
        Polygon(*pts, align=None)
    return revolve(sk.sketch, axis=Axis.Z, revolution_arc=360.0).translate((cx, cy, 0.0))


def _fillet_vertical_edges(shape, target_xy: Sequence[Tuple[float, float]], height: float, radius: float, tol: float = 0.35):
    edges = []
    for e in shape.edges():
        c = e.center()
        if abs(e.length - height) < 1.2 and abs(c.Z - height / 2.0) < 1.5:
            if any(math.hypot(c.X - tx, c.Y - ty) < tol for tx, ty in target_xy):
                edges.append(e)
    if edges:
        try:
            shape = fillet(edges, radius=radius)
        except Exception as exc:
            log(f"  [warn] fillet r={radius} skipped at {target_xy}: {exc}")
    return shape


def _build_cable_bay(height: float):
    """
    Cable bay on -X side of Part 1 (thickened flap flare & rounded tip):
      - Solid shared bridge wall X in [-23.0, -19.0] (4.0 mm thick)
      - Inner pocket X in [-43.0, -23.0] (20.0 mm) x Y in [-14.0, +14.0] (28.0 mm), R3 fillets
      - Top wall Y in [14.0, 17.0] ending at X = -39.6 with R1.5 rounded nose (tip at -41.1)
      - Bottom wall Y in [-17.2, -14.0]
      - PLA-tuned spring-flap gate on -X: 1.65 mm at Y=2.0 tapering to 1.52 mm min flex taper
        at Y=11.0, thickening smoothly to 1.76 mm along the upper flare with a tangent R0.88 mm
        (Ø1.76 mm) rounded push-in funnel tip at (-46.90, +18.05) and ~2.56 mm resting throat gap
    """
    ctrl = [
        (-43.825,  2.00, 0.825),  # 1.65 mm at Y=2.0 (exact match to -43.00 / -44.65 vertical wall)
        (-43.850,  7.00, 0.785),  # 1.57 mm
        (-43.980, 11.00, 0.760),  # 1.52 mm min flex taper
        (-44.180, 13.50, 0.780),  # 1.56 mm
        (-44.520, 15.05, 0.825),  # 1.65 mm
        (-45.150, 16.25, 0.865),  # 1.73 mm
        (-46.000, 17.20, 0.880),  # 1.76 mm
        (-46.900, 18.05, 0.880),  # 1.76 mm uniform flare -> R0.88 mm semicircular tip
    ]

    # Uniform Catmull-Rom interpolation over (cx, cy, half_width) with reflected endpoints
    n_per_seg = 3
    ext = [tuple(2.0 * ctrl[0][j] - ctrl[1][j] for j in range(3))] + list(ctrl) + [
        tuple(2.0 * ctrl[-1][j] - ctrl[-2][j] for j in range(3))
    ]
    dense = []
    for i in range(len(ctrl) - 1):
        p0, p1, p2, p3 = ext[i], ext[i + 1], ext[i + 2], ext[i + 3]
        steps = n_per_seg if i < len(ctrl) - 2 else n_per_seg + 1
        for k in range(steps):
            t = k / n_per_seg
            t2, t3 = t * t, t * t * t
            dense.append(
                tuple(
                    0.5 * (
                        (2.0 * p1[j])
                        + (-p0[j] + p2[j]) * t
                        + (2.0 * p0[j] - 5.0 * p1[j] + 4.0 * p2[j] - p3[j]) * t2
                        + (-p0[j] + 3.0 * p1[j] - 3.0 * p2[j] + p3[j]) * t3
                    )
                    for j in range(3)
                )
            )

    inner_pts = []
    outer_pts = []
    for i, (cx, cy, hw) in enumerate(dense):
        if i == 0:
            tx, ty = 0.0, 1.0
        elif i == len(dense) - 1:
            dx, dy = cx - dense[i - 1][0], cy - dense[i - 1][1]
            L = math.hypot(dx, dy)
            tx, ty = dx / L, dy / L
        else:
            dx, dy = dense[i + 1][0] - dense[i - 1][0], dense[i + 1][1] - dense[i - 1][1]
            L = math.hypot(dx, dy)
            tx, ty = dx / L, dy / L
        # Right-hand normal (towards +X / bay interior) when tangent goes up-left
        nx, ny = ty, -tx
        inner_pts.append((cx + hw * nx, cy + hw * ny))
        outer_pts.append((cx - hw * nx, cy - hw * ny))

    tip_cx, tip_cy, r_tip = dense[-1]
    a_in = math.degrees(math.atan2(inner_pts[-1][1] - tip_cy, inner_pts[-1][0] - tip_cx))
    a_out = math.degrees(math.atan2(outer_pts[-1][1] - tip_cy, outer_pts[-1][0] - tip_cx))
    while a_out <= a_in:
        a_out += 360.0
    tip_arc = _arc_points(tip_cx, tip_cy, r_tip, a_in, a_out, 12)

    pts_outer = [
        (-14.0, 17.0),
        (-19.5, 17.0),
        (-39.6, 17.0),
        *_arc_points(-39.6, 15.5, 1.5, 90.0, 270.0, 14)[1:],
        (-26.0, 14.0),
        *_arc_points(-26.0, 11.0, 3.0, 90.0, 0.0, 10)[1:],
        (-23.0, -11.0),
        *_arc_points(-26.0, -11.0, 3.0, 0.0, -90.0, 10)[1:],
        (-40.0, -14.0),
        *_arc_points(-40.0, -11.0, 3.0, -90.0, -180.0, 10)[1:],
        *inner_pts,
        *tip_arc[1:-1],
        *reversed(outer_pts),
        (-44.65, -2.0),
        (-44.65, -11.5),
        *_arc_points(-39.65, -12.2, 5.0, 180.0, 270.0, 14),
        (-19.5, -17.2),
        (-14.0, -17.2),
    ]
    with BuildSketch(Plane.XY) as sk_bay:
        Polygon(*pts_outer, align=None)
    return extrude(sk_bay.sketch, amount=height)


# ---------------------------------------------------------------------------
# Part 1: Main Clip Body (24 mm full clip with cable bay)
# ---------------------------------------------------------------------------
def build_part1(height: float = CLIP_H):
    # 1. Back 193° analytical tube cradle shell (85° CCW through 180° to 278°)
    body = _annular_sector_solid(0.0, 0.0, P1_R_BORE, P1_R_OUTER, P1_A_START, P1_A_SWEEP, height)

    # 2. Top (+Y) full-height captive 225° C-socket centered at CAM_O = (0.0, 28.0)
    ox, oy = CAM_O
    body = body + _annular_sector_solid(ox, oy, R_EYE_IN, R_EYE_OUT, 190.0, 225.0, height)

    # Solid tangent shoulder tying the C-socket bottom arc (190°..-38°) down cleanly
    # into the cable bay's Y=+17.00 outer wall at (-15.00, 17.00) with zero V-notch!
    shoulder_pts = [
        *_arc_points(ox, oy, R_EYE_OUT - 0.15, 190.0, 322.0, 28),
        (4.10, 20.50),
        (1.66, 19.00),
        (-8.00, 19.00),
        (-15.00, 17.00),
    ]
    with BuildSketch(Plane.XY) as sk_sh:
        Polygon(*shoulder_pts, align=None)
    body = body + extrude(sk_sh.sketch, amount=height)

    # 3. Bottom (-Y) solid Ø6.0 mm open hinge pin centered at H_PIV = (0.5, -27.0)
    px, py = H_PIV
    with BuildSketch(Plane.XY) as sk_pin:
        Polygon(
            (-0.50, -27.00),
            (-0.50, -19.00),
            (2.80, -19.00),
            (2.80, -27.00),
            align=None,
        )
    body = body + extrude(sk_pin.sketch, amount=height)
    body = body + Cylinder(R_PIN, height, align=(Align.CENTER, Align.CENTER, Align.MIN)).translate((px, py, 0.0))

    # 4. Cable bay on -X side (fused before main bore re-cut)
    body = body + _build_cable_bay(height)

    # 5. Re-cut clean analytical main bore (R_BORE = 19.00) and top C-socket bore (R_EYE_IN = 4.97)
    body = body - Cylinder(P1_R_BORE, height + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).translate((0.0, 0.0, -1.0))
    body = body - Cylinder(R_EYE_IN, height + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).translate((ox, oy, -1.0))

    csock_tips = [
        _cam_polar(R_EYE_IN, 55.0),
        _cam_polar(R_EYE_OUT, 55.0),
        _cam_polar(R_EYE_IN, 190.0),
        _cam_polar(R_EYE_OUT, 190.0),
    ]
    body = _fillet_vertical_edges(body, csock_tips, height, radius=0.45, tol=0.25)

    tip_targets = [
        (P1_R_BORE * math.cos(math.radians(P1_A_START)), P1_R_BORE * math.sin(math.radians(P1_A_START))),
        (P1_R_BORE * math.cos(math.radians(P1_A_START + P1_A_SWEEP)), P1_R_BORE * math.sin(math.radians(P1_A_START + P1_A_SWEEP))),
    ]
    body = _fillet_vertical_edges(body, tip_targets, height, radius=0.45, tol=0.25)

    # 6. Single batched extrude & fuse for all 25 inner flute ribs (90°..270°, 7.5° pitch)
    rib_specs = []
    for k in range(-12, 13):
        ang_deg = 180.0 + k * 7.5
        d_back = abs(ang_deg - 180.0)
        if d_back <= 22.5 + 1e-6:
            r_tip = P1_R_BORE - 0.40  # 18.60
        elif d_back <= 52.5 + 1e-6:
            r_tip = P1_R_BORE - 0.32  # 18.68
        else:
            r_tip = P1_R_BORE - 0.25  # 18.75
        rib_specs.append((ang_deg, r_tip))
    body = body + _make_ribs_compound_extrude(0.0, 0.0, rib_specs, P1_R_BORE, height, base_w=1.18)

    # 7. Three evenly spaced 45°-beveled horizontal axial anti-slip notches (Z = 6, 12, 18 mm)
    for zc in (6.0, 12.0, 18.0):
        body = body - _axial_notch_cutter(18.20, 18.80, zc, z_span=1.20, step_r=0.20, a0_deg=154.0, a1_deg=206.0)

    # 8. Lead-in bore bevels (0.55 mm main bore, 0.45 mm top C-socket bore)
    body = body - _bore_chamfer_cutter(0.0, 0.0, P1_R_BORE - 0.45, 0.0, is_bottom=True, ch=0.55)
    body = body - _bore_chamfer_cutter(0.0, 0.0, P1_R_BORE - 0.45, height, is_bottom=False, ch=0.55)
    body = body - _bore_chamfer_cutter(ox, oy, R_EYE_IN, 0.0, is_bottom=True, ch=0.45)
    body = body - _bore_chamfer_cutter(ox, oy, R_EYE_IN, height, is_bottom=False, ch=0.45)

    # 9. Light 0.40 mm bottom outer chamfer on cable bay (elephant's foot resistance)
    bot_bay_edges = [
        e for e in body.edges()
        if abs(e.bounding_box().min.Z) < 0.02 and abs(e.bounding_box().max.Z) < 0.02
        and e.center().X < -21.0
    ]
    if bot_bay_edges:
        try:
            body = chamfer(bot_bay_edges, length=0.40)
        except Exception as exc:
            log(f"  [warn] bottom bay chamfer skipped: {exc}")

    # 10. Subtle recessed "v5" mark (0.40 mm deep) on solid bridge top face (-21.0, 0.0) so Z_max = 24.00 exact
    with BuildSketch(Plane.XY.offset(height - 0.40)) as sk_lbl:
        with Locations((-21.0, 0.0)):
            Text("v5", font_size=2.8, font_style=FontStyle.BOLD, rotation=90.0)
    body = body - extrude(sk_lbl.sketch, amount=0.60)

    solids = body.solids()
    assert len(solids) == 1, f"Expected 1 solid for Part 1, got {len(solids)}"
    return solids[0]


# ---------------------------------------------------------------------------
# Part 2: Front Fluted Saddle + Wrap-Under J-Hook + Flex Neck & Catch Lug
# ---------------------------------------------------------------------------
def build_part2(height: float = CLIP_H):
    cx = P2_LOCKED_CX
    px, py = H_PIV
    lx, ly = LUG_C

    saddle = _annular_sector_solid(cx, 0.0, P2_R_BORE, P2_R_OUTER, P2_A_START, P2_A_SWEEP, height)

    inner_ccw = _arc_points(px, py, R_HOOK_IN, 175.0, 390.0, 48)
    outer_cw = _arc_points(px, py, R_HOOK_OUT, 360.0, 175.0, 44)
    r_mid = 0.5 * (R_HOOK_IN + R_HOOK_OUT)
    r_tip_cap = 0.5 * (R_HOOK_OUT - R_HOOK_IN)
    t_ang = math.radians(175.0)
    tcx, tcy = px + r_mid * math.cos(t_ang), py + r_mid * math.sin(t_ang)
    tip_cap = _arc_points(tcx, tcy, r_tip_cap, 175.0, -5.0, 12)[1:-1]

    hook_pts = [
        *inner_ccw,
        (7.40, -19.00),
        (11.60, -18.50),
        (11.40, -20.50),
        (8.60, -23.80),
        *outer_cw,
        *tip_cap,
    ]
    with BuildSketch(Plane.XY) as sk_hook:
        Polygon(*hook_pts, align=None)
    saddle = saddle + extrude(sk_hook.sketch, amount=height)

    neck_pts = [
        (7.80, 18.20),
        (7.60, 21.80),
        (8.45, 24.40),
        (9.95, 26.80),
        (12.80, 26.80),
        (12.80, 24.80),
        (11.15, 23.40),
        (10.50, 21.20),
        (10.60, 18.00),
    ]
    with BuildSketch(Plane.XY) as sk_neck:
        Polygon(*neck_pts, align=None)
    saddle = saddle + extrude(sk_neck.sketch, amount=height)
    saddle = saddle + Cylinder(R_LUG, height, align=(Align.CENTER, Align.CENTER, Align.MIN)).translate((lx, ly, 0.0))

    saddle = saddle - Cylinder(P2_R_BORE, height + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).translate((cx, 0.0, -1.0))

    tip_targets = [
        (cx + P2_R_BORE * math.cos(math.radians(P2_A_START)), P2_R_BORE * math.sin(math.radians(P2_A_START))),
        (cx + P2_R_BORE * math.cos(math.radians(P2_A_START + P2_A_SWEEP)), P2_R_BORE * math.sin(math.radians(P2_A_START + P2_A_SWEEP))),
    ]
    saddle = _fillet_vertical_edges(saddle, tip_targets, height, radius=0.9, tol=0.35)

    rib_specs = []
    for k in range(-7, 8):
        ang_deg = k * 7.5
        r_tip = (P2_R_BORE - 0.35) if abs(ang_deg) <= 22.5 + 1e-6 else (P2_R_BORE - 0.25)
        rib_specs.append((ang_deg, r_tip))
    saddle = saddle + _make_ribs_compound_extrude(cx, 0.0, rib_specs, P2_R_BORE, height, base_w=1.18)

    saddle = saddle - _bore_chamfer_cutter(cx, 0.0, P2_R_BORE - 0.40, 0.0, is_bottom=True, ch=0.55)
    saddle = saddle - _bore_chamfer_cutter(cx, 0.0, P2_R_BORE - 0.40, height, is_bottom=False, ch=0.55)
    saddle = saddle - _bore_chamfer_cutter(px, py, R_HOOK_IN, 0.0, is_bottom=True, ch=0.40)
    saddle = saddle - _bore_chamfer_cutter(px, py, R_HOOK_IN, height, is_bottom=False, ch=0.40)

    solids = saddle.solids()
    assert len(solids) == 1, f"Expected 1 solid for Part 2, got {len(solids)}"
    return solids[0]


# ---------------------------------------------------------------------------
# Part 3: Spiral Cam-Claw Lever (smoothed arch, belly, tip & C2 detents)
# ---------------------------------------------------------------------------
def build_part3(height: float = CLIP_H):
    ox, oy = CAM_O

    def _unit(vx: float, vy: float) -> Tuple[float, float]:
        mag = math.hypot(vx, vy)
        return (vx / mag, vy / mag)

    # 1. Smooth C2 spiral cam track (-33.0° to +6.0°, 160 samples)
    n_sp = 159
    degs = [-33.0 + (6.0 - (-33.0)) * i / n_sp for i in range(n_sp + 1)]
    spiral_pts = [_cam_polar(_spiral_r_clean(d), d) for d in degs]
    sp_t0 = _unit(spiral_pts[1][0] - spiral_pts[0][0], spiral_pts[1][1] - spiral_pts[0][1])
    sp_t1 = _unit(spiral_pts[-1][0] - spiral_pts[-2][0], spiral_pts[-1][1] - spiral_pts[-2][1])

    # 2. Inner arch around C-socket + smooth lug ceiling bridge (exact C1 tangents)
    inner_arch = _arc_points(ox, oy, 8.55, 38.0, 68.0, 24)
    ia_t0 = (-math.sin(math.radians(38.0)), math.cos(math.radians(38.0)))
    bridge_ceiling = _catmull_rom_2d(
        [spiral_pts[-1], (15.55, 32.10), (13.00, 33.15), (9.90, 32.85), (7.95, 32.60), inner_arch[0]],
        n_per_seg=10,
        t0=(sp_t1[0] * 2.5, sp_t1[1] * 2.5),
        t1=(ia_t0[0] * 2.0, ia_t0[1] * 2.0),
    )

    # 3. Rounded top-left shoulder + outer arch + smooth monotone outer lever sweep
    p_sh_start = _cam_polar(9.20, 108.0)
    sh_t0 = (math.cos(math.radians(108.0)), math.sin(math.radians(108.0)))
    outer_arc_top = _arc_points(ox, oy, 12.60, 92.0, 68.0, 18)
    oa_t0 = (math.sin(math.radians(92.0)), -math.cos(math.radians(92.0)))
    oa_t1 = (math.sin(math.radians(68.0)), -math.cos(math.radians(68.0)))
    shoulder_tl = _catmull_rom_2d(
        [p_sh_start, (-3.32, 39.15), (-2.35, 40.32), outer_arc_top[0]],
        n_per_seg=10,
        t0=(sh_t0[0] * 2.2, sh_t0[1] * 2.2),
        t1=(oa_t0[0] * 2.0, oa_t0[1] * 2.0),
    )

    lever_outer = _arc_points(0.0, 0.0, 30.60, 24.0, -1.5, 30)
    lo_t0 = (math.sin(math.radians(24.0)), -math.cos(math.radians(24.0)))
    lo_t1 = (math.sin(math.radians(-1.5)), -math.cos(math.radians(-1.5)))
    outer_sweep = _catmull_rom_2d(
        [
            outer_arc_top[-1],
            (12.20, 38.30),
            (18.50, 35.20),
            (22.20, 30.10),
            (24.35, 24.20),
            (26.15, 18.40),
            lever_outer[0],
        ],
        n_per_seg=10,
        t0=(oa_t1[0] * 7.2, oa_t1[1] * 7.2),
        t1=(lo_t0[0] * 6.0, lo_t0[1] * 6.0),
    )

    # 4. Clean smooth rounded thumb-pull curl (zero notched cylinder bites)
    lever_inner = _arc_points(0.0, 0.0, 26.80, -5.0, 30.0, 34)
    li_t0 = (-math.sin(math.radians(-5.0)), math.cos(math.radians(-5.0)))
    li_t1 = (-math.sin(math.radians(30.0)), math.cos(math.radians(30.0)))
    thumb_tip = _catmull_rom_2d(
        [
            lever_outer[-1],
            (30.80, -2.25),
            (31.65, -3.70),
            (31.50, -5.00),
            (30.25, -5.65),
            (28.75, -5.25),
            (27.35, -4.00),
            lever_inner[0],
        ],
        n_per_seg=10,
        t0=(lo_t1[0] * 1.5, lo_t1[1] * 1.5),
        t1=(li_t0[0] * 1.8, li_t0[1] * 1.8),
    )

    # 5. Smooth underside belly fillet clearing Part 2 outer shell by >= 1.14 mm
    belly_curve = _catmull_rom_2d(
        [
            lever_inner[-1],
            (21.75, 15.65),
            (19.45, 16.55),
            (17.10, 16.95),
            spiral_pts[0],
        ],
        n_per_seg=10,
        t0=(li_t1[0] * 2.5, li_t1[1] * 2.5),
        t1=(sp_t0[0] * 1.4, sp_t0[1] * 1.4),
    )

    arm_pts = [
        _cam_polar(R_BARREL - 0.30, 108.0),
        _cam_polar(8.55, 108.0),
        *shoulder_tl,
        *outer_arc_top[1:],
        *outer_sweep[1:],
        *lever_outer[1:],
        *thumb_tip[1:],
        *lever_inner[1:],
        *belly_curve[1:],
        *spiral_pts[1:],
        *bridge_ceiling[1:],
        *inner_arch[1:],
        _cam_polar(R_BARREL - 0.30, 68.0),
    ]
    with BuildSketch(Plane.XY) as sk_arm:
        Polygon(*arm_pts, align=None)
    lever = extrude(sk_arm.sketch, amount=height)
    lever = lever + Cylinder(R_BARREL, height, align=(Align.CENTER, Align.CENTER, Align.MIN)).translate((ox, oy, 0.0))

    lever = lever - _outer_pin_chamfer_cutter(ox, oy, R_BARREL, 0.0, is_bottom=True, ch=0.45)
    lever = lever - _outer_pin_chamfer_cutter(ox, oy, R_BARREL, height, is_bottom=False, ch=0.45)

    solids = lever.solids()
    assert len(solids) == 1, f"Expected 1 solid for Part 3, got {len(solids)}"
    return solids[0]


# ---------------------------------------------------------------------------
# Verification suite
# ---------------------------------------------------------------------------
def _rot_around(shape, cx: float, cy: float, deg: float):
    return shape.moved(Location((cx, cy, 0.0)) * Location((0.0, 0.0, 0.0), (0.0, 0.0, deg)) * Location((-cx, -cy, 0.0)))


def _overlap_vol(a, b) -> float:
    inter = a & b
    return inter.volume if (inter and inter.solids()) else 0.0


def verify_all(part1, part2, part3) -> bool:
    ok = True
    log("\n=== Verifying Solid Integrity (H = 24.0 mm) ===")
    for name, s in (("Part 1 Main Body (24mm)", part1), ("Part 2 Front Saddle (24mm)", part2), ("Part 3 Cam Lever (24mm)", part3)):
        bb = s.bounding_box()
        n_sol = len(s.solids())
        log(
            f"  [solid] {name:28s}: valid={s.is_valid}, solids={n_sol}, vol={s.volume:8.1f} mm^3, "
            f"X=[{bb.min.X:6.2f},{bb.max.X:6.2f}] Y=[{bb.min.Y:6.2f},{bb.max.Y:6.2f}] Z=[{bb.min.Z:5.2f},{bb.max.Z:5.2f}]"
        )
        assert s.is_valid and n_sol == 1 and abs(bb.min.Z) < 0.05 and abs(bb.max.Z - CLIP_H) < 0.05

    log("\n=== Verifying Top 225° C-Socket & Cable-Bay Clearance (Part 1 vs Part 3) ===")
    for deg in (0.0, 12.0, 23.0, 45.0, 70.0):
        p3r = _rot_around(part3, CAM_O[0], CAM_O[1], deg)
        ov = _overlap_vol(part1, p3r)
        dist = part1.distance(p3r)
        good = ov < 1e-4 and abs(dist - CLEAR) <= 0.015
        if not good:
            ok = False
        log(f"  [eye  ] lever={deg:+5.1f}°: overlap={ov:8.5f} mm^3, min_dist={dist:.4f} mm [{'OK' if good else 'FAIL'}]")

    log("\n=== Verifying Bottom J-Hook Hinge (Part 1 vs Part 2) ===")
    for deg in (0.0, -5.0, -15.0, -30.0):
        p2r = _rot_around(part2, H_PIV[0], H_PIV[1], deg)
        ov = _overlap_vol(part1, p2r)
        dist = part1.distance(p2r)
        good = ov < 1e-4 and abs(dist - CLEAR) <= 0.015
        if not good:
            ok = False
        log(f"  [hinge] jaw  ={deg:+5.1f}°: overlap={ov:8.5f} mm^3, min_dist={dist:.4f} mm [{'OK' if good else 'FAIL'}]")

    log("\n=== Verifying Cam-Claw Engagement & Wide-Open Release (Part 2 vs Part 3) ===")
    ov_l = _overlap_vol(part2, part3)
    d_l = part2.distance(part3)
    good_l = ov_l < 1e-4 and d_l >= 0.05
    if not good_l:
        ok = False
    log(f"  [lock ] lever=  +0.0°, jaw=  +0.0°: overlap={ov_l:8.5f} mm^3, min_dist={d_l:.4f} mm [{'OK' if good_l else 'FAIL'}]")

    p3_open = _rot_around(part3, CAM_O[0], CAM_O[1], 70.0)
    for jdeg in (0.0, -10.0, -25.0, -35.0):
        p2r = _rot_around(part2, H_PIV[0], H_PIV[1], jdeg)
        ov = _overlap_vol(p2r, p3_open)
        dist = p2r.distance(p3_open)
        good = ov < 1e-4 and dist >= 2.0
        if not good:
            ok = False
        log(f"  [open ] lever=+70.0°, jaw={jdeg:+5.1f}°: overlap={ov:8.5f} mm^3, min_dist={dist:.4f} mm [{'OK' if good else 'FAIL'}]")

    return ok


def export_3mf(shapes: Sequence[Tuple[str, object]], out_path: Path):
    mesher = Mesher()
    for name, shp in shapes:
        c = shp.moved(Location((0.0, 0.0, 0.0)))
        c.label = name
        mesher.add_shape(c, linear_deflection=0.04, angular_deflection=0.18)
    mesher.write(str(out_path))


def verify_3mf_file(path: Path, expected_objects: int):
    with zipfile.ZipFile(path) as z:
        model_name = [n for n in z.namelist() if n.endswith(".model")][0]
        root = ET.fromstring(z.read(model_name))
        ns = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"}
        objs = [o for o in root.findall(".//m:object", ns) if o.findall(".//m:vertex", ns)]
        zmins, tot_tris, bad_edges = [], 0, 0
        for o in objs:
            vs = o.findall(".//m:vertex", ns)
            ts = o.findall(".//m:triangle", ns)
            tot_tris += len(ts)
            zmins.append(min(float(v.attrib["z"]) for v in vs))
            ec = {}
            for t in ts:
                v1, v2, v3 = int(t.attrib["v1"]), int(t.attrib["v2"]), int(t.attrib["v3"])
                for a, b in ((v1, v2), (v2, v3), (v3, v1)):
                    k = (a, b) if a < b else (b, a)
                    ec[k] = ec.get(k, 0) + 1
            bad_edges += sum(1 for c in ec.values() if c != 2)
        log(f"  [3mf  ] {path.name:44s}: objs={len(objs)} (exp {expected_objects}), tris={tot_tris:6d}, z_min={[round(z, 3) for z in zmins]}, bad_edges={bad_edges}")
        assert len(objs) == expected_objects and bad_edges == 0 and all(abs(zm) < 0.05 for zm in zmins)


# ---------------------------------------------------------------------------
# Preview rendering (matplotlib)
# ---------------------------------------------------------------------------
def _mesh_tris(shape, lin_def=0.14, ang_def=0.35):
    import numpy as np
    verts, tris = shape.tessellate(lin_def, ang_def)
    V = np.array([(v.X, v.Y, v.Z) for v in verts], dtype=float)
    return V[np.array(tris, dtype=int)]


def _slice_z(tris, z0: float):
    import numpy as np
    segs = []
    for tri in tris:
        pts = []
        for i, j in ((0, 1), (1, 2), (2, 0)):
            za, zb = tri[i, 2], tri[j, 2]
            if (za <= z0 < zb) or (zb <= z0 < za):
                t = (z0 - za) / (zb - za)
                pts.append(tri[i, :2] + t * (tri[j, :2] - tri[i, :2]))
        if len(pts) == 2:
            segs.append((pts[0], pts[1]))
    return np.array(segs) if segs else np.zeros((0, 2, 2))


def render_previews(part1, part2, part3, plate_p1, plate_p2, plate_p3, out_dir: Path):
    import numpy as np
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    from matplotlib.collections import LineCollection

    out_dir.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9})

    t1 = _mesh_tris(part1, 0.16, 0.35)
    t2 = _mesh_tris(part2, 0.14, 0.35)
    t3 = _mesh_tris(part3, 0.14, 0.35)
    tp1 = _mesh_tris(plate_p1, 0.20, 0.40)
    tp2 = _mesh_tris(plate_p2, 0.18, 0.40)
    tp3 = _mesh_tris(plate_p3, 0.18, 0.40)

    def add_mesh(ax, tris, color, alpha=1.0):
        v1 = tris[:, 1] - tris[:, 0]
        v2 = tris[:, 2] - tris[:, 0]
        n = np.cross(v1, v2)
        norms = np.linalg.norm(n, axis=1, keepdims=True)
        norms[norms == 0] = 1.0
        n = n / norms
        light = np.array([0.45, 0.55, 0.70])
        light /= np.linalg.norm(light)
        shade = np.clip(0.45 + 0.55 * np.abs(n @ light), 0.35, 1.0)
        base = np.array(matplotlib.colors.to_rgb(color))
        fc = np.column_stack([base[0] * shade, base[1] * shade, base[2] * shade, np.full(len(shade), alpha)])
        ax.add_collection3d(Poly3DCollection(tris, facecolors=fc, edgecolors="none", linewidths=0.0))

    s1 = _slice_z(_mesh_tris(part1, 0.03, 0.14), 12.0)
    s2 = _slice_z(_mesh_tris(part2, 0.03, 0.14), 12.0)
    s3 = _slice_z(_mesh_tris(part3, 0.03, 0.14), 12.0)

    p2_open = _rot_around(part2, H_PIV[0], H_PIV[1], -25.0)
    p3_open = _rot_around(part3, CAM_O[0], CAM_O[1], 70.0)
    s2o = _slice_z(_mesh_tris(p2_open, 0.06, 0.20), 12.0)
    s3o = _slice_z(_mesh_tris(p3_open, 0.06, 0.20), 12.0)

    # --- Figure 1: clip_overview.png ---
    fig = plt.figure(figsize=(16.5, 5.5), dpi=160, facecolor="#f7f8fa")

    ax1 = fig.add_subplot(1, 3, 1, projection="3d", facecolor="#f7f8fa")
    add_mesh(ax1, t1, "#2f6690")
    add_mesh(ax1, t2, "#e07a3f")
    add_mesh(ax1, t3, "#0d9488")
    th = np.linspace(0, 2 * np.pi, 48)
    TH, ZZ = np.meshgrid(th, np.array([-6.0, CLIP_H + 6.0]))
    ax1.plot_surface(19 * np.cos(TH), 19 * np.sin(TH), ZZ, color="#a82a2a", alpha=0.22, linewidth=0, shade=True)
    ax1.set_xlim(-50, 35); ax1.set_ylim(-36, 42); ax1.set_zlim(-8, 32)
    ax1.set_box_aspect([85, 78, 40])
    ax1.view_init(elev=28, azim=-52)
    ax1.set_title("Assembled 38 mm Clamp (24 mm)\nPart 1 (blue) + Part 2 (orange) + Part 3 (teal)", fontweight="bold", pad=8)
    ax1.set_xlabel("X (mm)"); ax1.set_ylabel("Y (mm)"); ax1.set_zlabel("Z (mm)")

    ax2 = fig.add_subplot(1, 3, 2, projection="3d", facecolor="#f7f8fa")
    add_mesh(ax2, tp1, "#2f6690")
    add_mesh(ax2, tp2, "#e07a3f")
    add_mesh(ax2, tp3, "#0d9488")
    all_p = np.vstack([tp1.reshape(-1, 3), tp2.reshape(-1, 3), tp3.reshape(-1, 3)])
    xmin, ymin = all_p[:, 0].min() - 4, all_p[:, 1].min() - 4
    xmax, ymax = all_p[:, 0].max() + 4, all_p[:, 1].max() + 4
    span = max(xmax - xmin, ymax - ymin)
    cxm, cym = (xmin + xmax) / 2, (ymin + ymax) / 2
    ax2.set_xlim(cxm - span / 2, cxm + span / 2); ax2.set_ylim(cym - span / 2, cym + span / 2); ax2.set_zlim(0, span * 0.45)
    ax2.set_box_aspect([1, 1, 0.45])
    ax2.view_init(elev=68, azim=-90)
    ax2.set_title("3-Part Print Plate (Z = 0, zero supports)\n~10 mm spacing, PLA ready", fontweight="bold", pad=8)
    ax2.set_xlabel("X (mm)"); ax2.set_ylabel("Y (mm)"); ax2.set_zlabel("Z (mm)")

    ax3 = fig.add_subplot(1, 3, 3, facecolor="#ffffff")
    ax3.add_collection(LineCollection(s1, colors="#2f6690", linewidths=1.35, label="Part 1 (fixed)"))
    ax3.add_collection(LineCollection(s2, colors="#e07a3f", linewidths=1.35, label="Locked (0°, 0°)"))
    ax3.add_collection(LineCollection(s3, colors="#0d9488", linewidths=1.35))
    ax3.add_collection(LineCollection(s2o, colors="#e07a3f", linewidths=1.05, linestyles="--", alpha=0.65, label="Open (jaw -25°, lever +70°)"))
    ax3.add_collection(LineCollection(s3o, colors="#0d9488", linewidths=1.05, linestyles="--", alpha=0.65))
    ax3.add_patch(plt.Circle((0, 0), 19.0, fill=False, edgecolor="#a82a2a", linestyle=":", linewidth=1.1, label="Ø38.0 mm Tube"))
    ax3.set_xlim(-51, 46); ax3.set_ylim(-38, 62)
    ax3.set_aspect("equal"); ax3.grid(True, alpha=0.25)
    ax3.set_xlabel("X (mm)"); ax3.set_ylabel("Y (mm)")
    ax3.set_title("Open vs Locked Overlay (Z = 12.0 mm)", fontweight="bold")
    ax3.legend(loc="lower left", fontsize=7.5, framealpha=0.92)

    fig.tight_layout(pad=1.8, rect=[0, 0, 1, 0.95])
    p1_img = out_dir / "clip_overview.png"
    fig.savefig(p1_img, dpi=160)
    plt.close(fig)

    # --- Figure 2: clip_cross_section.png ---
    fig, (axL, axM, axR) = plt.subplots(1, 3, figsize=(16.8, 5.6), dpi=160, facecolor="#f7f8fa")
    for ax in (axL, axM, axR):
        ax.set_facecolor("#ffffff")
        ax.add_collection(LineCollection(s1, colors="#2f6690", linewidths=1.45, label="Part 1 Main Body"))
        ax.add_collection(LineCollection(s2, colors="#e07a3f", linewidths=1.45, label="Part 2 Front Saddle"))
        ax.add_collection(LineCollection(s3, colors="#0d9488", linewidths=1.45, label="Part 3 Cam Lever"))
        ax.add_patch(plt.Circle((0, 0), 19.0, fill=False, edgecolor="#a82a2a", linestyle="--", linewidth=1.0, label="Ø38.0 Tube"))
        ax.set_aspect("equal"); ax.grid(True, alpha=0.25)
        ax.set_xlabel("X (mm)"); ax.set_ylabel("Y (mm)")

    axL.set_xlim(-50, 36); axL.set_ylim(-37, 44)
    axL.set_title("Full XY Cross-Section (Z = 12.0 mm)", fontweight="bold")
    axL.legend(loc="lower left", fontsize=7.5, framealpha=0.92)

    axM.set_xlim(-11, 27); axM.set_ylim(15, 43)
    axM.set_title("Top Captive 225° C-Socket + Cam-Claw\n(Smoothed lever & C² detents)", fontweight="bold")
    axM.annotate("0.22 mm clear", xy=(-4.8, 28.0), xytext=(-10.5, 38.2),
                 arrowprops=dict(arrowstyle="->", color="#2f6690", lw=1.0), fontsize=7.5, color="#2f6690")
    axM.annotate("Smooth outer sweep", xy=(12.2, 38.3), xytext=(13.8, 40.8),
                 arrowprops=dict(arrowstyle="->", color="#0d9488", lw=1.0), fontsize=7.5, color="#0d9488")
    axM.annotate("3 clean C2 detents", xy=(16.5, 22.0), xytext=(16.8, 16.0),
                 arrowprops=dict(arrowstyle="->", color="#0d9488", lw=1.0), fontsize=7.5, color="#0d9488")

    axR.set_xlim(-49.5, 4); axR.set_ylim(-22, 34)
    axR.set_title("Cable Bay & C-Socket Shoulder Join\n(Thickened flare & tip, zero pinch)", fontweight="bold")
    axR.annotate("Smooth Y=17 join", xy=(-15.0, 17.0), xytext=(-32.0, 24.5),
                 arrowprops=dict(arrowstyle="->", color="#2f6690", lw=1.0), fontsize=7.5, color="#2f6690")
    axR.annotate("20 × 28 mm bay\n1.76 mm flare & tip\n~2.56 mm throat", xy=(-46.2, 17.5), xytext=(-48.5, 25.0),
                 arrowprops=dict(arrowstyle="->", color="#2f6690", lw=1.0), fontsize=7.5, color="#2f6690")

    fig.tight_layout(pad=1.5)
    p2_img = out_dir / "clip_cross_section.png"
    fig.savefig(p2_img, dpi=160)
    plt.close(fig)

    # --- Figure 3: cam_lever_detail.png (solo silhouette + detent zoom) ---
    from matplotlib.patches import Polygon as MplPolygon

    def _chain_loop(segs):
        adj = {}
        for a, b in segs:
            ka = (round(float(a[0]), 3), round(float(a[1]), 3))
            kb = (round(float(b[0]), 3), round(float(b[1]), 3))
            if ka == kb:
                continue
            adj.setdefault(ka, []).append(kb)
            adj.setdefault(kb, []).append(ka)
        if not adj:
            return None
        start = next(iter(adj))
        loop = [start]
        prev, cur = None, start
        for _ in range(len(adj) + 2):
            nxts = [n for n in adj.get(cur, []) if n != prev]
            if not nxts:
                break
            nxt = nxts[0]
            if nxt == start:
                return loop
            loop.append(nxt)
            prev, cur = cur, nxt
        return None

    s3_loop = _chain_loop(s3)
    fig, (axS, axZ) = plt.subplots(1, 2, figsize=(13.2, 6.2), dpi=160, facecolor="#232528")
    for ax in (axS, axZ):
        ax.set_facecolor("#2f3236")
        ax.grid(True, color="#52565c", linewidth=0.7, alpha=0.8)
        ax.set_aspect("equal")
        ax.tick_params(colors="#cbd5e1")
        ax.set_xlabel("X (mm)", color="#cbd5e1")
        ax.set_ylabel("Y (mm)", color="#cbd5e1")
        for sp in ax.spines.values():
            sp.set_color("#52565c")

    if s3_loop is not None:
        axS.add_patch(MplPolygon(s3_loop, closed=True, facecolor="#d4d7dc", edgecolor="#a6abb3", linewidth=1.0, zorder=2))
        axZ.add_patch(MplPolygon(s3_loop, closed=True, facecolor="#d4d7dc", edgecolor="#a6abb3", linewidth=1.0, zorder=2))
    else:
        axS.add_collection(LineCollection(s3, colors="#d4d7dc", linewidths=1.5, zorder=2))
        axZ.add_collection(LineCollection(s3, colors="#d4d7dc", linewidths=1.5, zorder=2))

    # Subtle barrel top chamfer reference rings
    axS.add_patch(plt.Circle(CAM_O, R_BARREL, fill=False, edgecolor="#94a3b8", linewidth=0.9, alpha=0.8, zorder=3))
    axS.add_patch(plt.Circle(CAM_O, R_BARREL - 0.45, fill=False, edgecolor="#b0b8c4", linewidth=0.6, alpha=0.5, zorder=3))
    axS.set_xlim(-9, 36); axS.set_ylim(-9, 44)
    axS.set_title("Cam Lever — Top Silhouette\n(Flat print orientation, rounded thumb tip)", color="#f1f5f9", fontweight="bold", pad=10)
    axS.annotate("Smooth outer sweep", xy=(17.8, 35.6), xytext=(18.5, 40.5),
                 arrowprops=dict(arrowstyle="->", color="#f87171", lw=1.2), fontsize=8.5, color="#fca5a5")
    axS.annotate("Smooth inner arch", xy=(10.2, 32.8), xytext=(-8.0, 15.0),
                 arrowprops=dict(arrowstyle="->", color="#f87171", lw=1.2), fontsize=8.5, color="#fca5a5")
    axS.annotate("Clean rounded\nthumb tip", xy=(31.6, -3.7), xytext=(10.0, -5.8),
                 arrowprops=dict(arrowstyle="->", color="#f87171", lw=1.2), fontsize=8.5, color="#fca5a5")

    # Right zoomed panel: C2 spiral detents + bridge ceiling + smooth belly + locked lug reference
    axZ.add_patch(plt.Circle(LUG_C, R_LUG, fill=False, edgecolor="#fb923c", linestyle="--", linewidth=1.2, label="Catch lug (locked Stop 3)", zorder=4))
    axZ.add_patch(plt.Circle(CAM_O, R_EYE_OUT, fill=False, edgecolor="#60a5fa", linestyle=":", linewidth=1.0, label="Part 1 C-socket OD", zorder=4))
    axZ.set_xlim(5.5, 25.5); axZ.set_ylim(13.5, 36.5)
    axZ.set_title("Zoom: Smooth C² Spiral Detents & Lug Ceiling\n(Equal-depth scallops, zero mid-ramp plateaus)", color="#f1f5f9", fontweight="bold", pad=10)
    axZ.annotate("Stop 3 (Tight)", xy=(16.18, 27.4), xytext=(17.6, 29.5),
                 arrowprops=dict(arrowstyle="->", color="#0f766e", lw=1.2), fontsize=8.2, fontweight="bold", color="#0f766e")
    axZ.annotate("Stop 2 (Nominal)", xy=(16.10, 23.9), xytext=(17.8, 24.4),
                 arrowprops=dict(arrowstyle="->", color="#0f766e", lw=1.2), fontsize=8.2, fontweight="bold", color="#0f766e")
    axZ.annotate("Stop 1 (Relaxed)", xy=(15.72, 20.8), xytext=(17.8, 20.0),
                 arrowprops=dict(arrowstyle="->", color="#0f766e", lw=1.2), fontsize=8.2, fontweight="bold", color="#0f766e")
    axZ.annotate("Smooth belly\n(≥1.14 mm clear)", xy=(17.3, 16.9), xytext=(6.4, 15.6),
                 arrowprops=dict(arrowstyle="->", color="#f87171", lw=1.1), fontsize=8, color="#fca5a5")
    axZ.legend(loc="upper left", fontsize=7.5, facecolor="#232528", edgecolor="#52565c", labelcolor="#e2e8f0")

    fig.tight_layout(pad=1.6)
    p3_img = out_dir / "cam_lever_detail.png"
    fig.savefig(p3_img, dpi=160, facecolor="#232528")
    plt.close(fig)
    log(f"  [img  ] Wrote {p1_img}, {p2_img}, and {p3_img}")


REPO_ROOT = Path(__file__).resolve().parent.parent


def main():
    parser = argparse.ArgumentParser(
        description="Generate 3MF, STEP, and preview images for the 38 mm Roland drum rack wire clamp."
    )
    parser.add_argument(
        "--models-dir",
        type=Path,
        default=REPO_ROOT / "models",
        help="Output directory for 3mf/ and step/ subdirectories (default: <repo>/models)",
    )
    parser.add_argument(
        "--docs-dir",
        type=Path,
        default=REPO_ROOT / "docs",
        help="Output directory for rendered PNG diagrams (default: <repo>/docs)",
    )
    parser.add_argument(
        "--skip-previews",
        action="store_true",
        help="Skip rendering matplotlib preview images",
    )
    args = parser.parse_args()

    dir_3mf: Path = args.models_dir / "3mf"
    dir_step: Path = args.models_dir / "step"
    dir_3mf.mkdir(parents=True, exist_ok=True)
    dir_step.mkdir(parents=True, exist_ok=True)

    t_all = time.time()
    log("=== Building 38 mm Drum Rack Wire Clamp (24 mm tall) ===")
    t0 = time.time(); part1 = build_part1(CLIP_H); log(f"  built part1 in {time.time()-t0:.2f}s")
    t0 = time.time(); part2 = build_part2(CLIP_H); log(f"  built part2 in {time.time()-t0:.2f}s")
    t0 = time.time(); part3 = build_part3(CLIP_H); log(f"  built part3 in {time.time()-t0:.2f}s")

    ok = verify_all(part1, part2, part3)

    # Compact 3-part print plate laid flat on Z = 0 (~10 mm spacing)
    bb1, bb2, bb3 = part1.bounding_box(), part2.bounding_box(), part3.bounding_box()
    plate_p1 = part1.moved(Location((0.0, 0.0, 0.0)))
    plate_p2 = part2.moved(Location((bb1.max.X - bb2.min.X + 10.0, 0.0, 0.0)))
    bb2_p = plate_p2.bounding_box()
    plate_p3 = part3.moved(Location((bb2_p.max.X - bb3.min.X + 10.0, -3.0, 0.0)))

    log("\n=== Exporting STEP & 3MF Deliverables ===")
    export_step(part1, str(dir_step / "roland_wire_clamp_38mm_main_body.step"))
    export_step(part2, str(dir_step / "roland_wire_clamp_38mm_front_saddle.step"))
    export_step(part3, str(dir_step / "roland_wire_clamp_38mm_cam_lever.step"))
    assy = Compound(
        label="roland_wire_clamp_38mm_assembly",
        children=[part1.moved(Location((0, 0, 0))), part2.moved(Location((0, 0, 0))), part3.moved(Location((0, 0, 0)))],
    )
    export_step(assy, str(dir_step / "roland_wire_clamp_38mm_assembly.step"))

    p_plate = dir_3mf / "roland_wire_clamp_38mm_print_plate.3mf"
    p_main = dir_3mf / "roland_wire_clamp_38mm_main_body.3mf"
    p_sad = dir_3mf / "roland_wire_clamp_38mm_front_saddle.3mf"
    p_lev = dir_3mf / "roland_wire_clamp_38mm_cam_lever.3mf"

    export_3mf([("main_body", plate_p1), ("front_saddle", plate_p2), ("cam_lever", plate_p3)], p_plate)
    export_3mf([("main_body", part1)], p_main)
    export_3mf([("front_saddle", part2)], p_sad)
    export_3mf([("cam_lever", part3)], p_lev)

    log("\n=== Verifying Exported 3MF Files ===")
    verify_3mf_file(p_plate, 3)
    verify_3mf_file(p_main, 1)
    verify_3mf_file(p_sad, 1)
    verify_3mf_file(p_lev, 1)

    if not args.skip_previews:
        log("\n=== Rendering Visual Previews ===")
        render_previews(part1, part2, part3, plate_p1, plate_p2, plate_p3, args.docs_dir)

    log(f"\n=== DONE in {time.time()-t_all:.2f}s (all_checks_ok={ok}) ===")
    if not ok:
        sys.exit(2)


if __name__ == "__main__":
    main()
