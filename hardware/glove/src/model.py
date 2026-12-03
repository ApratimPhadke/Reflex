"""Reflex rehab glove: parametric model (build123d).

Mechanical design derived from FlexHand by Amish Chadha (CERN-OHL-S-2.0), modified for a single
MG995R servo, whiffletree and QNX guardian. Original: https://github.com/BoujeeEnjinia1701/flexhand
This file is a modified version of FlexHand cad/src/model.py; see ../README.md for every change.

Run from hardware/glove:
    python src/model.py --drive    print the spool radius, cord travel and servo tension numbers
    python src/model.py --check    run the constructability checks (overlaps, contacts, clearances)
    python src/model.py            export STEP and STL into step/ and stl/

Axes (right forearm and hand, palm down): X runs from the elbow toward the fingertips with the wrist at
X = 0, Y is across the forearm with +Y on the thumb (radial) side, Z is dorsal (up).
PRELIMINARY, NOT FOR FABRICATION. Values marked ASSUMED were not measured: see MEAS and the README.
"""
from math import cos, pi, radians, sin, sqrt, exp, acos
from pathlib import Path

# ---------------------------------------------------------------------------------------------
# YOUR MEASUREMENTS. The task left these blank, so every value here is an ASSUMPTION (taken from the
# anthropometry already used in the Reflex Onshape model). Replace them and re-run --drive / --check.
MEAS = {
    "finger_len": (72.0, 80.0, 74.0, 60.0),   # ASSUMED index/middle/ring/little length from knuckle, mm
    "palm_w": 83.0,                            # ASSUMED knuckle breadth, mm
    "wrist_circ": 176.0,                       # ASSUMED, mm
    "forearm_circ_5cm": 250.0,                 # ASSUMED forearm circumference 5 cm below the elbow, mm
    "straw_od": 4.5,                           # ASSUMED cocktail straw outer diameter, mm
    "cord_d": 0.8,                             # ASSUMED braided line (Dyneema/PE) diameter, mm
    "bed": (220.0, 220.0),                     # ASSUMED printer bed, mm
    "tpu": False,                              # ASSUMED no TPU: cuffs and thimbles are PETG/PLA C-clips + Velcro
}
_R_W = MEAS["wrist_circ"] / (2 * pi)
_R_5 = MEAS["forearm_circ_5cm"] / (2 * pi)
_ARM_L = 270.0
_R_E = _R_W + (_R_5 - _R_W) * _ARM_L / (_ARM_L - 50.0)     # radius at the elbow end of the arm model (x = -270)

# Servo (TowerPro MG995R) as given in the brief. UNCERTAIN items are flagged: confirm on the datasheet / your part.
SERVO = {
    "body": (40.7, 19.7, 42.9),     # given. Whether 42.9 includes the output spline is UNCERTAIN.
    "tab_span": 54.5,               # given (mounting tabs across)
    "hole_pitch_x": 49.5,           # UNCERTAIN (typical MG995 hole spacing along the tab span)
    "hole_pitch_z": 10.0,           # UNCERTAIN (two holes per tab, typical)
    "hole_d": 4.5,                  # UNCERTAIN (typical tab hole); fixed with M3 screws and nuts
    "shaft_from_front": 10.3,       # UNCERTAIN: shaft centre from the nearer body end
    "tab_from_bottom": 26.0,        # UNCERTAIN: tab plane height above the body bottom; tab thickness 2.5
    "boss_h": 3.5, "boss_d": 12.0, "spline_d": 5.8, "spline_h": 4.5,
    "horn_d": 22.0, "horn_t": 2.5, "horn_pcd": 16.0,   # UNCERTAIN round horn size and its 4 screw circle
    # stall torque N*m: datasheet class values 8.5 kg*cm @4.8 V, 10 kg*cm @6 V (MG995). MG995R datasheet not verified.
    "stall_5v": 8.8 * 0.0980665, "stall_6v": 10.0 * 0.0980665,
}

PARAMS = {
    # ---- context anthropometry ----
    "arm_l": _ARM_L, "r_elbow": _R_E, "r_wrist": _R_W,
    "palm_l": 95.0, "palm_w": MEAS["palm_w"], "palm_t": 28.0,
    # finger (lateral y, length from MCP, radius); index, middle, ring, little (lengths from MEAS)
    "fingers": [(36.0, MEAS["finger_len"][0], 9.0), (12.0, MEAS["finger_len"][1], 9.0),
                (-12.0, MEAS["finger_len"][2], 8.5), (-34.5, MEAS["finger_len"][3], 7.5)],
    "phalanx_frac": (0.47, 0.28, 0.25),
    "thumb_o": (15.0, 38.0, -6.0), "thumb_d": (0.83, 0.5, -0.25), "thumb_l": 62.0, "thumb_r": 10.5,
    # ---- forearm cuff (kept from FlexHand; made longer to carry two pods) ----
    "cuff_x": (-240.0, -46.0), "cuff_t": 2.0, "liner_t": 4.0, "strap_w": 38.0, "strap_x": (-199.0, -83.0),
    "strap_t": 1.8, "cuff_edge_z": -8.0,
    "cuff_hole_d": 12.0, "cuff_hole_x": (-222.0, -56.0, 17.0), "cuff_hole_ang": (-75.0, -50.0, -25.0, 0.0, 25.0, 50.0, 75.0),
    "rib_t": 3.0, "rib_boss_y": 9.0, "rib_boss_d": 8.0,
    "brain_ribs": (-232.0, -172.0, -142.0), "motor_ribs": (-110.0, -56.0),
    # ---- pods ----
    "pod_w": 76.0, "wall": 2.0, "floor_t": 2.5, "lid_t": 2.0, "floor_z": 53.0,
    "brain_x": (-236.0, -134.0), "motor_x": (-116.0, -51.0), "nose_x": (-51.0, -14.0), "nose_w": 62.0,
    # brain pod parts (Pi 4, 2 x 18650, boards)
    "pi": (85.0, 56.0, 1.4), "pi_holes": (58.0, 49.0), "pi_h": 17.0, "pi_soc": (30.0, 28.0), "pi_post_d": 6.4,
    "cell_d": 18.4, "cell_l": 65.0, "cell_x": (-215.8, -196.8),
    "buck": (43.0, 21.0, 12.0),     # LM2596 module, ASSUMED (confirm)
    "bms": (40.0, 17.0, 4.0),       # 2S USB-C BMS/charger, ASSUMED size
    "fuse": (22.0, 7.5, 9.0),       # fuse holder, ASSUMED
    "led_d": 5.0, "estop_d": 18.0, "estop_depth": 18.0, "estop_cap_d": 24.0,
    "ina": (26.0, 21.0, 5.0),       # INA219 module, ASSUMED (confirm)
    "mpu": (21.0, 16.0, 3.0), "mpu_hole_pitch": 15.2,   # GY-521, M3 holes pitch ASSUMED
    # ---- drive ----
    "straw_od": MEAS["straw_od"], "cord_d": MEAS["cord_d"], "clip_gap": 0.3,
    "flange_t": 2.0, "groove_w": 3.0, "spool_slack": 3.0,
    "ang_mcp": 80.0, "ang_pip": 100.0,           # full flexion used to size the cord travel (ASSUMED range of motion)
    "tau_mcp": 0.06, "tau_pip": 0.04,            # N*m passive joint torque of a relaxed hand at full flexion (ASSUMED)
    "band_force": 3.0, "straw_mu": 0.2,          # N rubber band per finger at full flexion; friction cord on straw (ASSUMED)
    "wrap_extra": 0.9,                           # rad of extra bend in the pods and nose (ASSUMED)
    "stop_y": (24.0, 8.0, -8.0, -23.0),
    # ---- hand side ----
    "glove_t": 2.5, "plate_t": 2.5,
    "guide_cuff_w": 14.0, "anchor_cuff_w_max": 20.0, "thimble_w_max": 20.0, "thimble_t": 2.0,
    "joint_clear": 3.0, "cuff_t": 2.5, "cuff_liner_t": 2.0, "clip_arm_deg": 45.0, "strap_slot_w": 6.4,
}


def derived(p=None):
    p = dict(PARAMS if p is None else p)
    d = dict(p)
    d["clip_d"] = p["straw_od"] + p["clip_gap"]                    # clip hole diameter = straw OD + 0.3
    d["clip_h"] = d["clip_d"] + 2 * p["wall"]                      # clip boss height / width (walls >= 2 mm)
    d["clip_c"] = d["clip_h"] / 2 - 0.5                            # hole centre above the cuff outer surface
    d["box_bot"] = p["floor_z"] - p["floor_t"]
    # ---- servo and drive ----
    S = SERVO
    bl, bw, bh = S["body"]
    # shaft x: rear ear tip = xs - (bl - sff) - (tab_span - bl)/2 sits 1 mm in front of the rear wall inner face
    d["xs"] = p["motor_x"][0] + p["wall"] + 1.0 + (bl - S["shaft_from_front"]) + (S["tab_span"] - bl) / 2
    d["servo_c"] = d["xs"] - (bl / 2 - S["shaft_from_front"])        # body centre x
    d["ye"] = -p["pod_w"] / 2 + p["wall"] + 0.6 + S["tab_from_bottom"] + 2.5   # tab plane (wall face) y
    d["y_s0"] = d["ye"] + 13.0                                      # spool back face (boss top)
    # ---- finger geometry and cord travel ----
    fP, fM, fD = p["phalanx_frac"]
    mcp = p["palm_l"] - 4.0
    fingers = []
    for (y, L, r) in p["fingers"]:
        lp, lm, ld = fP * L, fM * L, fD * L
        usable = lm - 2 * p["joint_clear"]
        w = min(p["anchor_cuff_w_max"], usable)
        tw = min(p["thimble_w_max"], ld - p["joint_clear"])
        hc = r + p["cuff_liner_t"] + p["cuff_t"] + d["clip_c"]      # cord height above the finger axis at the cuffs
        fingers.append(dict(y=y, L=L, r=r, lp=lp, lm=lm, ld=ld, mcp_x=mcp, pip_x=mcp + lp, dip_x=mcp + lp + lm,
                            guide_x=mcp + lp / 2, anchor_x=mcp + lp + lm / 2, anchor_w=w, usable=usable,
                            thimble_w=tw, thimble_x=mcp + L - tw / 2, hc=hc,
                            travel=hc * radians(p["ang_mcp"] + p["ang_pip"])))
    d["finger_geom"] = fingers
    d["hand_length"] = p["palm_l"] - 4.0 + max(L for _, L, _ in p["fingers"])
    d["travel_need"] = max(f["travel"] for f in fingers)           # whiffletree passes this to every free finger
    d["travel_cord"] = d["travel_need"] + p["spool_slack"]
    d["r_eff"] = d["travel_cord"] / pi                              # 180 deg of servo = pi * r
    d["r_core"] = d["r_eff"] - p["cord_d"] / 2
    d["r_flange"] = d["r_eff"] + 3.5
    d["spool_w"] = 2 * p["flange_t"] + p["groove_w"] + 2.0          # recess side flange is thicker (+2)
    d["zs"] = p["floor_z"] + 1.0 + d["r_flange"] + 0.2             # servo axis height (spool flange clears the floor)
    d["z_w"] = d["zs"] - d["r_eff"]                                 # whiffletree height = bottom tangent of the groove
    return d


def drive_numbers(p=None):
    """Spool radius, servo tension and gear-stage numbers from the model's own finger geometry."""
    d = derived(p)
    T5, T6 = SERVO["stall_5v"], SERVO["stall_6v"]
    r = d["r_eff"] / 1000.0
    # cord tension needed to close a relaxed hand: per finger joint torque / cord height at that joint
    need = []
    for f in d["finger_geom"]:
        h = f["hc"] / 1000.0
        F = max(d["tau_mcp"] / h, d["tau_pip"] / h) + d["band_force"]
        need.append(F)
    wrap = sum(_turn(pts) for _, pts in straw_routes(d)) / 4.0 + d["wrap_extra"]   # rad: mean bend of the four straw routes plus pod bends
    fr = exp(d["straw_mu"] * wrap)
    F_need = sum(need) * fr
    out = dict(
        travel_need_mm=d["travel_need"], travel_cord_mm=d["travel_cord"], r_eff_mm=d["r_eff"],
        F_need_N=F_need, friction=fr, wrap_rad=wrap,
        F_avail_5v=T5 / r, F_avail_6v=T6 / r, F_cont_5v=0.5 * T5 / r,
        gear_same_r_F=2 * T5 / r, gear_same_r_travel=d["travel_cord"] / 2,
        gear_same_travel_r=2 * d["r_eff"], gear_same_travel_F=2 * T5 / (2 * d["r_eff"] / 1000.0) / 2 * 1.0,
        work_avail_J=T5 * pi, work_need_J=F_need * d["travel_cord"] / 1000.0 * 0.6,
    )
    out["margin_stall"] = out["F_avail_5v"] / F_need
    out["margin_cont"] = out["F_cont_5v"] / F_need
    return out


def print_drive():
    q = drive_numbers()
    print("== DRIVE (direct, single groove spool) ==")
    print(f"cord travel needed per finger (max of 4)  {q['travel_need_mm']:.1f} mm (MCP {PARAMS['ang_mcp']:.0f} + PIP {PARAMS['ang_pip']:.0f} deg x cord height)")
    print(f"travel incl. {PARAMS['spool_slack']:.0f} mm slack            {q['travel_cord_mm']:.1f} mm  ->  spool effective radius r = {q['r_eff_mm']:.2f} mm (travel = pi*r)")
    print(f"tension needed at the spool (assumed relaxed-hand torques, bands, friction x{q['friction']:.2f}): {q['F_need_N']:.0f} N")
    print(f"MG995R stall torque at 5 V (class value {SERVO['stall_5v']:.2f} N*m): tension available {q['F_avail_5v']:.0f} N  -> stall margin {q['margin_stall']:.2f}")
    print(f"  continuous (50% of stall) {q['F_cont_5v']:.0f} N -> margin {q['margin_cont']:.2f};   at 6 V ({SERVO['stall_6v']:.2f} N*m): {q['F_avail_6v']:.0f} N")
    print("== OPTIONAL 1:2 GEAR STAGE (20T servo gear, 40T spool gear, module 1) ==")
    print(f"same spool radius: tension {q['gear_same_r_F']:.0f} N but travel only {q['gear_same_r_travel']:.1f} mm (not enough to close the hand)")
    print(f"radius doubled to {q['gear_same_travel_r']:.1f} mm for the same travel: tension {q['F_avail_5v']:.0f} N again (a gear trades force for travel; servo work over 180 deg = {q['work_avail_J']:.2f} J)")
    print(f"work needed to close (about 60% of peak x travel) {q['work_need_J']:.2f} J")
    base = q["F_need_N"] / q["friction"]
    print("== SENSITIVITY of the tension margin (stall, 5 V) ==")
    for mu in (0.05, 0.1, 0.2):
        fr = exp(mu * q["wrap_rad"])
        print(f"  straw friction mu={mu:.2f}: need {base * fr:.0f} N -> margin {q['F_avail_5v'] / (base * fr):.2f}   (half the passive joint torque: {0.5 * (base - 4 * PARAMS['band_force']) * fr + 4 * PARAMS['band_force'] * fr:.0f} N)")
    print(f"  need without any straw friction {base:.0f} N -> margin {q['F_avail_5v'] / base:.2f}")
    return q


def arm_r(x, p=PARAMS):
    return p["r_wrist"] + (p["r_elbow"] - p["r_wrist"]) * (-x) / p["arm_l"]


# ------------------------------------------------------------------ shape helpers (as FlexHand)
def _B():
    import build123d as b
    return b


def _box(x0, x1, y0, y1, z0, z1):
    b = _B()
    return b.Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * b.Box(x1 - x0, y1 - y0, z1 - z0)


def _cyl_x(x0, x1, y, z, r):
    b = _B()
    return b.Pos((x0 + x1) / 2, y, z) * b.Rot(0, 90, 0) * b.Cylinder(r, x1 - x0)


def _cyl_y(y0, y1, x, z, r):
    b = _B()
    return b.Pos(x, (y0 + y1) / 2, z) * b.Rot(90, 0, 0) * b.Cylinder(r, y1 - y0)


def _cyl_z(z0, z1, x, y, r):
    b = _B()
    return b.Pos(x, y, (z0 + z1) / 2) * b.Cylinder(r, z1 - z0)


def _cone_x(xa, xb, ra, rb):
    b = _B()
    return b.Pos((xa + xb) / 2, 0, 0) * b.Rot(0, 90, 0) * b.Cone(ra, rb, xb - xa)


def _tube(a, c, r):
    b = _B()
    a = b.Vector(*a); c = b.Vector(*c); v = c - a
    return b.Solid.make_cylinder(r, v.length, b.Plane(origin=a, z_dir=v.normalized()))


def _path(pts, r):
    b = _B()
    s = None
    for a, c in zip(pts[:-1], pts[1:]):
        seg = _tube(a, c, r)
        s = seg if s is None else s + seg
    for q in pts[1:-1]:
        s = s + b.Pos(*q) * b.Sphere(r)
    return s


def _plen(pts):
    return sum(sqrt(sum((c[i] - a[i]) ** 2 for i in range(3))) for a, c in zip(pts[:-1], pts[1:]))


def _fuse(shapes):
    out = None
    for s in shapes:
        if s is None:
            continue
        out = s if out is None else out + s
    return out


def _sector(x0, x1, y, r_in, r_out, a0, a1):
    """Ring sector about an axis along X at (y, 0): radii r_in..r_out, angles a0..a1 in degrees measured
    from +Z (dorsal) toward +Y."""
    b = _B()
    R = r_out + 5
    pts = [(0.0, 0.0)]
    n = max(2, int(abs(a1 - a0) / 10) + 1)
    for i in range(n + 1):
        a = radians(a0 + (a1 - a0) * i / n)
        pts.append((R * sin(a) / cos(radians((a1 - a0) / (2 * n))), R * cos(a) / cos(radians((a1 - a0) / (2 * n)))))
    with b.BuildPart() as bp:
        with b.BuildSketch(b.Plane.YZ.offset(x0)):
            b.Polygon(*pts, align=None)
        b.extrude(amount=x1 - x0)
    wedge = b.Pos(0, y, 0) * bp.part
    ring = _cyl_x(x0, x1, y, 0, r_out) - _cyl_x(x0 - 1, x1 + 1, y, 0, r_in)
    return ring & wedge


def _turn(pts):
    """total turning angle (rad) of a polyline"""
    t = 0.0
    for a, c, e in zip(pts[:-2], pts[1:-1], pts[2:]):
        u = [c[i] - a[i] for i in range(3)]; v = [e[i] - c[i] for i in range(3)]
        nu = sqrt(sum(x * x for x in u)); nv = sqrt(sum(x * x for x in v))
        if nu > 1e-9 and nv > 1e-9:
            t += acos(max(-1.0, min(1.0, sum(u[i] * v[i] for i in range(3)) / (nu * nv))))
    return t


def straw_routes(d):
    """Neutral paths of the four bendy straws from the nose clips to the palmar plate clips (flexion only):
    [(finger index, points)]. They run down the side of the wrist and under the palm like the FlexHand flexor sheaths."""
    p = d
    gz = p["palm_t"] / 2 + p["glove_t"]
    zsp = -(gz + p["plate_t"] + p["clip_h"] / 2)
    nx = p["nose_x"][1] + 6.0                         # straw leaves the nose clip
    yi = p["palm_w"] / 2 + p["glove_t"] + 4.5          # lateral station of the inner straws beside the glove
    yo = yi + 4.5                                      # outer straws
    zn = d["z_w"]
    out = []
    order = [(1, 24.0), (1, 8.0), (-1, -8.0), (-1, -23.0)]    # index, middle, ring, little
    for k, (sg, ys) in enumerate(order):
        outer = k in (0, 3)
        ye = p["stop_y"][k]
        if outer:
            pts = [(nx, ye, zn), (nx + 4, sg * 24.0, zn - 3), (-3.0, sg * yo, 22.0), (-4.5, sg * yo, -12.0), (-4.0, sg * (yo - 4.0), -20.0),
                   (-1.5, sg * (abs(ye) + 10.0), zsp), (3.0, ye, zsp), (5.0, ye, zsp)]
        else:
            pts = [(nx, ye, zn), (nx + 4, sg * 22.0, zn - 3), (2.0, sg * yi, 22.0), (2.0, sg * yi, -12.0), (3.5, sg * (yi - 1.0), -20.0),
                   (4.0, sg * 30.0, zsp - 5.25), (4.0, sg * (abs(ye) + 6.0), zsp - 4.25), (4.5, ye, zsp), (5.0, ye, zsp)]
        out.append((k, pts))
    return out


# ------------------------------------------------------------------ the parts, one by one
def components(params=None):
    """Return {'c': {key: shape}, 'context': shape, 'd': derived, 'sub': {...}}."""
    b = _B()
    from build123d import Box, Cylinder, Pos, Rot, Solid, Plane, Vector, Sphere
    d = derived(params)
    p = d
    S = SERVO
    C = {}
    sub = {}
    ar = lambda x: arm_r(x, p)  # noqa: E731
    wl = p["wall"]
    W = p["pod_w"]
    iw = W / 2 - wl
    fz, bb = p["floor_z"], d["box_bot"]

    # ---------------- context: forearm and hand ----------------
    forearm = _cone_x(-p["arm_l"], 0, p["r_elbow"], p["r_wrist"])
    PL, PW, PT = p["palm_l"], p["palm_w"], p["palm_t"]
    palm = Pos(PL / 2, 0, 0) * Box(PL, PW, PT)
    digits = None
    for y, L, r in p["fingers"]:
        dg = _cyl_x(PL - 4, PL - 4 + L, y, 0, r) + Pos(PL + L - 4, y, 0) * Sphere(r)
        digits = dg if digits is None else digits + dg
    to, td, tl, tr = p["thumb_o"], p["thumb_d"], p["thumb_l"], p["thumb_r"]
    thumb_end = tuple(to[i] + td[i] * tl for i in range(3))
    thumb = _tube(to, thumb_end, tr) + Pos(*thumb_end) * Sphere(tr)
    context = forearm + palm + digits + thumb

    # ---------------- forearm cuff: perforated half shell, foam liner, two straps (FlexHand) ----------------
    cx0, cx1 = p["cuff_x"]
    lt, ct = p["liner_t"], p["cuff_t"]
    ez = p["cuff_edge_z"]
    keep_top = _box(-1000, 1000, -100, 100, ez, 200)
    shell = (_cone_x(cx0, cx1, ar(cx0) + lt + ct, ar(cx1) + lt + ct)
             - _cone_x(cx0 - 1, cx1 + 1, ar(cx0 - 1) + lt, ar(cx1 + 1) + lt)) & keep_top
    liner = (_cone_x(cx0, cx1, ar(cx0) + lt, ar(cx1) + lt)
             - _cone_x(cx0 - 1, cx1 + 1, ar(cx0 - 1), ar(cx1 + 1))) & keep_top
    hx0, hx1, hstep = p["cuff_hole_x"]
    holes = []
    xh = hx0
    while xh <= hx1 + 1e-6:
        for a in p["cuff_hole_ang"]:
            holes.append(Pos(xh, 0, 0) * Rot(a, 0, 0) * Pos(0, 0, 50) * Cylinder(p["cuff_hole_d"] / 2, 60))
        xh += hstep
    holes = b.Compound(children=holes)
    by_ = p["rib_boss_y"]
    all_ribs = list(p["brain_ribs"]) + list(p["motor_ribs"])
    cs_holes, cuff_screws, liner_holes, inserts = [], [], [], []
    for xr in all_ribs:
        r_in = ar(xr) + lt
        for sy in (by_, -by_):
            z_in = sqrt(r_in ** 2 - sy ** 2)
            zs = sqrt((r_in + ct) ** 2 - sy ** 2)
            cs_holes.append(_cyl_z(z_in - 3, z_in + 10, xr, sy, 1.7))
            liner_holes.append(_cyl_z(z_in - 9, z_in + 1, xr, sy, 3.2))
            head = _cyl_z(z_in - 1.7, z_in + 1.5, xr, sy, 2.85) & _cone_x(xr - 5, xr + 5, ar(xr - 5) + lt, ar(xr + 5) + lt)
            cuff_screws.append(head + _cyl_z(z_in - 0.5, zs + 5.0, xr, sy, 1.5))
            inserts.append(_cyl_z(zs + 0.7, zs + 5.0, xr, sy, 2.0) - _cyl_z(zs - 1, zs + 6, xr, sy, 1.5))
    C["cuff_shell"] = shell - holes - b.Compound(children=cs_holes)
    C["cuff_liner"] = liner - holes - b.Compound(children=liner_holes)
    C["cuff_screws"] = _fuse(cuff_screws)
    sw, st = p["strap_w"], p["strap_t"]
    straps = []
    for xs in p["strap_x"]:
        xa, xb = xs - sw / 2, xs + sw / 2
        top = (_cone_x(xa, xb, ar(xa) + lt + ct + st, ar(xb) + lt + ct + st)
               - _cone_x(xa - 1, xb + 1, ar(xa - 1) + lt + ct, ar(xb + 1) + lt + ct)) & keep_top
        under = (_cone_x(xa, xb, ar(xa) + st, ar(xb) + st) - _cone_x(xa - 1, xb + 1, ar(xa - 1), ar(xb + 1))) \
            & _box(-1000, 1000, -100, 100, -200, ez)
        step = (_cone_x(xa, xb, ar(xa) + lt + ct + st, ar(xb) + lt + ct + st)
                - _cone_x(xa - 1, xb + 1, ar(xa - 1), ar(xb + 1))) & _box(-1000, 1000, -100, 100, ez - st, ez)
        straps.append(top + under + step)
    C["straps"] = _fuse(straps)
    cuff_outer = _cone_x(cx0 - 20, cx1 + 20, ar(cx0 - 20) + lt + ct, ar(cx1 + 20) + lt + ct)

    # ---------------- generic pod base (box with saddle ribs down to the cuff) ----------------
    def pod_base(x0, x1, tz, ribs, width=W):
        iw_ = width / 2 - wl
        base = _box(x0, x1, -width / 2, width / 2, bb, tz) - _box(x0 + wl, x1 - wl, -iw_, iw_, fz, tz + 1)
        ins_ = []
        for xr in ribs:
            base = base + _box(xr - p["rib_t"] / 2, xr + p["rib_t"] / 2, -(width / 2 - 3), width / 2 - 3, 18, bb)
            for sy in (by_, -by_):
                base = base + _cyl_z(18, bb, xr, sy, p["rib_boss_d"] / 2)
        base = base - cuff_outer
        for xr in ribs:
            r_out = ar(xr) + lt + ct
            for sy in (by_, -by_):
                zs_ = sqrt(r_out ** 2 - sy ** 2)
                ins_.append(_cyl_z(zs_ - 1, zs_ + 5.5, xr, sy, 2.0))     # heat-set insert hole from below
        return base, ins_

    def pads(base, x0, x1, y0, y1, h=3.0, t=2.0):
        """two ribs along Y under a board so that it rests on printed pads"""
        base = base + _box(x0 + 1.0, x0 + 1.0 + t, y0, y1, fz, fz + h)
        return base + _box(x1 - 1.0 - t, x1 - 1.0, y0, y1, fz, fz + h)

    # ---------------- BRAIN POD: Pi 4 (hangs under the lid), 2 x 18650, BMS, 2 bucks, fuse, switch, LED ----------------
    x0, x1 = p["brain_x"]
    cz = fz + 1.0 + p["cell_d"] / 2
    cell_top = cz + p["cell_d"] / 2
    bk_l, bk_w, bk_h = p["buck"]
    bms_l, bms_w, bms_h = p["bms"]
    fu_l, fu_w, fu_h = p["fuse"]
    tier_top = max(cell_top, fz + 3.0 + bk_h + 1.6)
    pi_l, pi_w, pi_t = p["pi"]
    pi_z0 = tier_top + 2.0                            # PCB bottom (solder side faces the tier below; Pi is mounted upside down)
    pi_z1 = pi_z0 + pi_t
    d["pi_z"] = (pi_z0, pi_z1)
    tz_b = pi_z0 + p["pi_h"] + 1.5                    # top of the base walls = lid underside
    d["brain_top_z"] = tz_b
    base, ins_b = pod_base(x0, x1, tz_b, p["brain_ribs"])
    for cxp in p["cell_x"]:
        for sy in (20.0, -20.0):
            s = _box(cxp - 7, cxp + 7, sy - 4, sy + 4, fz, cz) - _cyl_y(sy - 5, sy + 5, cxp, cz, p["cell_d"] / 2)
            base = base + s
    # boards on pads: two LM2596 bucks (43 long across Y), BMS and fuse holder in the strip beside them
    bx0_ = -186.5
    b5 = (bx0_, bx0_ + bk_w, -35.0, -35.0 + bk_l)
    b6 = (bx0_ + bk_w + 1.0, bx0_ + 2 * bk_w + 1.0, -35.0, -35.0 + bk_l)
    bm = (bx0_ + 1.0, bx0_ + 1.0 + bms_l, iw - bms_w, iw)
    fu = (bx0_ + 1.0, bx0_ + 1.0 + fu_l, 9.5, 9.5 + fu_w)
    for (xa, xb, ya, yb) in (b5, b6, bm, fu):
        base = pads(base, xa, xb, ya, yb)
    # lid bosses (inserts) on the side walls
    lid_bx = (-229.5, -138.5)
    for lx in lid_bx:
        for sg in (1, -1):
            y = sg * (iw - 3.5)
            base = base + (_cyl_z(fz, tz_b, lx, y, 3.5) & _box(lx - 4, lx + 4, -iw, iw, fz, tz_b))
            ins_b.append(_cyl_z(tz_b - 6, tz_b + 1, lx, y, 2.0))
    # openings: USB-C charge port of the BMS in the +Y wall, power switch in the front wall
    usb_x = bm[1] - 10.0
    sw_y = -22.0
    open_ = [_box(usb_x - 5.0, usb_x + 5.0, W / 2 - wl - 1, W / 2 + 1, fz + 3.0 + 0.3, fz + 3.0 + 4.3),
             _box(x1 - wl - 1, x1 + 1, sw_y - 6.25, sw_y + 6.25, fz + 5.0, fz + 11.5)]
    # cable exit toward the cable channel (front wall, +Y side) and a vent slot over the cells' end
    open_.append(_box(x1 - wl - 1, x1 + 1, 18.0, 30.0, fz + 14.0, fz + 21.0))
    C["brain_base"] = base - b.Compound(children=ins_b + open_)
    for lx in lid_bx:
        for sg in (1, -1):
            y = sg * (iw - 3.5)
            inserts.append(_cyl_z(tz_b - 5, tz_b, lx, y, 2.0) - _cyl_z(tz_b - 6, tz_b + 1, lx, y, 1.5))
    # brain lid with the four Pi posts, 7 vent slots over the SoC and a LED window
    lid = _box(x0, x1, -W / 2, W / 2, tz_b, tz_b + p["lid_t"])
    pi_x0 = x0 + wl + 1.0                              # Pi corner (rear, -Y)
    pi_y0 = -pi_w / 2
    soc = (pi_x0 + p["pi_soc"][0], pi_y0 + p["pi_soc"][1])
    d["pi_origin"] = (pi_x0, pi_y0)
    holes_xy = [(pi_x0 + 3.5 + i * p["pi_holes"][0], pi_y0 + 3.5 + j * p["pi_holes"][1]) for i in (0, 1) for j in (0, 1)]
    for (hx, hy) in holes_xy:
        post = _cyl_z(pi_z1, tz_b, hx, hy, p["pi_post_d"] / 2) - _cyl_z(pi_z1 - 1, pi_z1 + 8.0, hx, hy, 1.15)
        lid = lid + post
    for k in range(7):
        lid = lid - _box(soc[0] - 21 + 7.0 * k, soc[0] - 21 + 7.0 * k + 2.6, soc[1] - 12, soc[1] + 12, tz_b - 1, tz_b + p["lid_t"] + 1)
    led_xy = (x1 - 12.0, 31.0)
    lid = lid - _cyl_z(tz_b - 1, tz_b + p["lid_t"] + 1, led_xy[0], led_xy[1], p["led_d"] / 2 + 0.1)
    lscr = []
    for lx in lid_bx:
        for sg in (1, -1):
            lid = lid - _cyl_z(tz_b - 1, tz_b + 3, lx, sg * (iw - 3.5), 1.7)
            lscr.append(_cyl_z(tz_b + p["lid_t"], tz_b + p["lid_t"] + 1.8, lx, sg * (iw - 3.5), 2.75)
                        + _cyl_z(tz_b + p["lid_t"] - 8.0, tz_b + p["lid_t"], lx, sg * (iw - 3.5), 1.5))
    C["brain_lid"] = lid
    # bought parts of the brain pod
    cells = [_cyl_y(-p["cell_l"] / 2, p["cell_l"] / 2, cxp, cz, p["cell_d"] / 2) for cxp in p["cell_x"]]
    C["cells"] = _fuse(cells)
    zb = fz + 3.0
    C["bucks"] = _box(b5[0], b5[1], b5[2], b5[3], zb, zb + bk_h) + _box(b6[0], b6[1], b6[2], b6[3], zb, zb + bk_h)
    C["bms"] = _box(bm[0], bm[1], bm[2], bm[3], zb, zb + bms_h) + _box(usb_x - 4.5, usb_x + 4.5, bm[3] - 0.5, bm[3] + 0.4, zb + 0.5, zb + 3.7)
    C["fuse_holder"] = _box(fu[0], fu[1], fu[2], fu[3], zb, zb + fu_h)
    C["power_switch"] = _box(x1 - wl - 5.5, x1 - 0.5, sw_y - 5.5, sw_y + 5.5, fz + 5.6, fz + 10.9) + _box(x1 - wl - 1.0, x1 - wl, sw_y - 7.0, sw_y + 7.0, fz + 4.8, fz + 11.7)
    C["status_led"] = _cyl_z(tz_b - 2.0, tz_b + p["lid_t"] + 0.5, led_xy[0], led_xy[1], p["led_d"] / 2) + _cyl_z(tz_b - 2.0, tz_b, led_xy[0], led_xy[1], p["led_d"] / 2 + 1.2)
    pi = _box(pi_x0, pi_x0 + pi_l, pi_y0, pi_y0 + pi_w, pi_z0, pi_z1)
    pi = pi + _box(pi_x0 + pi_l - 18.0, pi_x0 + pi_l, pi_y0 + 2.0, pi_y0 + pi_w - 2.0, pi_z1, pi_z0 + p["pi_h"])   # USB / Ethernet stack
    for (hx, hy) in holes_xy:
        pi = pi - _cyl_z(pi_z0 - 1, pi_z1 + 1, hx, hy, 1.4)
    C["raspberry_pi"] = pi
    C["pi_heatsink"] = _box(soc[0] - 7, soc[0] + 7, soc[1] - 7, soc[1] + 7, pi_z1, pi_z1 + 6.0)
    C["lid_screws"] = _fuse(lscr)
    d["lid_vent_soc"] = soc

    # ---------------- MOTOR POD: MG995R on a mounting wall, single-groove spool, INA219, nose with whiffletree ----------------
    mx0, mx1 = p["motor_x"]
    nx0, nx1 = p["nose_x"]
    bl, bw, bh = S["body"]
    xs, ye = d["xs"], d["ye"]
    r_f = d["r_flange"]
    zs_ = d["zs"]
    z_w = d["z_w"]
    tz_m = zs_ + r_f + 2.0
    d["motor_top_z"] = tz_m
    mbase, ins_m = pod_base(mx0, mx1, tz_m, p["motor_ribs"])
    mbase_c = _box(mx0 + wl, mx1 - wl, -iw, iw, fz, tz_m + 1)
    # servo mounting wall (plane y = ye .. ye+4) with a window for the body and four M3 holes
    plate_x1 = xs + S["tab_span"] / 2 + 2.0 - (S["tab_span"] / 2 - (bl - S["shaft_from_front"]) * 0) * 0
    plate_x1 = xs + (S["tab_span"] - bl) / 2 + S["shaft_from_front"] + 2.0
    plate = _box(mx0 + wl - 0.1, plate_x1, ye, ye + 4.0, fz, tz_m)
    sx = d["servo_c"]
    plate = plate - _box(sx - bl / 2 - 0.15, sx + bl / 2 + 0.15, ye - 1, ye + 5, zs_ - bw / 2 - 0.15, zs_ + bw / 2 + 0.15)
    hole_pts = [(sx + a * S["hole_pitch_x"] / 2, zs_ + c * S["hole_pitch_z"] / 2) for a in (1, -1) for c in (1, -1)]
    for (hx, hz) in hole_pts:
        plate = plate - _cyl_y(ye - 1, ye + 5, hx, hz, 1.7)
    mbase = mbase + plate
    # INA219 on pads under the servo
    ina_l, ina_w, ina_h = p["ina"]
    ina_x = (sx - 22.0, sx - 22.0 + ina_l)
    ina_y = (-iw + 4.0, -iw + 4.0 + ina_w)
    mbase = pads(mbase, ina_x[0], ina_x[1], ina_y[0], ina_y[1], h=3.0)
    # nose: a narrower box with the whiffletree cavity and four straw clips on its front wall
    nw = p["nose_w"]
    niw = nw / 2 - wl
    tz_n = z_w + 7.0 + 2.5
    d["nose_top_z"] = tz_n
    nose = _box(nx0, nx1, -nw / 2, nw / 2, bb, tz_n) - _box(nx0 + wl, nx1 - wl, -niw, niw, fz, tz_n + 1)
    clip_len = 8.0
    cpos = []
    for k, ys in enumerate(p["stop_y"]):
        boss = _box(nx1, nx1 + clip_len, ys - d["clip_h"] / 2, ys + d["clip_h"] / 2, z_w - d["clip_h"] / 2, z_w + d["clip_h"] / 2)
        nose = nose + boss
        cpos.append(ys)
    nose_ins = []
    for lx in (nx0 + 6.0, nx1 - 6.0):
        for sg in (1, -1):
            y = sg * (niw - 3.5)
            nose = nose + (_cyl_z(fz, tz_n, lx, y, 3.5) & _box(lx - 4, lx + 4, -niw, niw, fz, tz_n))
            nose_ins.append(_cyl_z(tz_n - 6, tz_n + 1, lx, y, 2.0))
    mbase = mbase + nose
    # opening between the body and the nose for the main cord, and the clip holes
    mbase = mbase - _box(mx1 - wl - 0.1, nx0 + wl + 0.1, -16.0, 16.0, z_w - 5.0, z_w + 5.0) \
        - b.Compound(children=[_cyl_x(nx1 - wl - 1, nx1 + clip_len + 1, ys, z_w, d["clip_d"] / 2) for ys in cpos])
    # a second cut-out so the body front wall is open to the nose; and the inserts
    C["motor_base"] = mbase - b.Compound(children=ins_m + nose_ins)
    for lx in (nx0 + 6.0, nx1 - 6.0):
        for sg in (1, -1):
            y = sg * (niw - 3.5)
            inserts.append(_cyl_z(tz_n - 5, tz_n, lx, y, 2.0) - _cyl_z(tz_n - 6, tz_n + 1, lx, y, 1.5))
    # motor lid with the 18 mm e-stop hole
    est = (sx, 26.0)
    d["estop_xy"] = est
    mlid = _box(mx0, mx1, -W / 2, W / 2, tz_m, tz_m + p["lid_t"])
    mlid = mlid - _cyl_z(tz_m - 1, tz_m + 3, est[0], est[1], p["estop_d"] / 2 + 0.5)
    mlid_lbx = (mx0 + 8.0, mx1 - 8.0)
    mscr = []
    mins = []
    for lx in mlid_lbx:
        for y in (iw - 3.5, ye + 2.0):
            mlid = mlid - _cyl_z(tz_m - 1, tz_m + 3, lx, y, 1.7)
            mscr.append(_cyl_z(tz_m + p["lid_t"], tz_m + p["lid_t"] + 1.8, lx, y, 2.75)
                        + _cyl_z(tz_m + p["lid_t"] - 8.0, tz_m + p["lid_t"], lx, y, 1.5))
            mbase_boss = (_cyl_z(zs_ + 10.5 if y < 0 else fz, tz_m, lx, y, 4.0 if y < 0 else 3.5) & _box(lx - 4, lx + 4, -iw, iw, fz, tz_m))
            C["motor_base"] = C["motor_base"] + mbase_boss - _cyl_z(tz_m - 6, tz_m + 1, lx, y, 2.0)
            inserts.append(_cyl_z(tz_m - 5, tz_m, lx, y, 2.0) - _cyl_z(tz_m - 6, tz_m + 1, lx, y, 1.5))
    C["motor_lid"] = mlid
    C["lid_screws"] = _fuse([C["lid_screws"]] + mscr)
    C["estop"] = (_cyl_z(tz_m + p["lid_t"] - p["estop_depth"], tz_m, est[0], est[1], p["estop_d"] / 2)
                  + _cyl_z(tz_m, tz_m + p["lid_t"], est[0], est[1], p["estop_d"] / 2)
                  + _cyl_z(tz_m + p["lid_t"], tz_m + p["lid_t"] + 1.0, est[0], est[1], 12.0)
                  + _cyl_z(tz_m + p["lid_t"] + 1.0, tz_m + p["lid_t"] + 8, est[0], est[1], 8)
                  + _cyl_z(tz_m + p["lid_t"] + 7, tz_m + p["lid_t"] + 12, est[0], est[1], p["estop_cap_d"] / 2))
    # nose cover
    cover = _box(nx0, nx1, -nw / 2, nw / 2, tz_n, tz_n + p["lid_t"])
    cscr = []
    for lx in (nx0 + 6.0, nx1 - 6.0):
        for sg in (1, -1):
            y = sg * (niw - 3.5)
            cover = cover - _cyl_z(tz_n - 1, tz_n + 3, lx, y, 1.7)
            cscr.append(_cyl_z(tz_n + p["lid_t"], tz_n + p["lid_t"] + 1.8, lx, y, 2.75)
                        + _cyl_z(tz_n + p["lid_t"] - 8.0, tz_n + p["lid_t"], lx, y, 1.5))
    C["nose_cover"] = cover
    C["lid_screws"] = _fuse([C["lid_screws"]] + cscr)
    # MG995R servo (bought) with ears, output boss, spline and the round horn
    sc = d["servo_c"]
    servo = _box(sc - bl / 2, sc + bl / 2, ye - S["tab_from_bottom"] - 2.5, ye + 9.5, zs_ - bw / 2, zs_ + bw / 2)
    servo = servo + _box(sc - S["tab_span"] / 2, sc + S["tab_span"] / 2, ye - 2.5, ye, zs_ - bw / 2, zs_ + bw / 2)
    servo = servo + _cyl_y(ye + 9.5, ye + 13.0, xs, zs_, S["boss_d"] / 2) + _cyl_y(ye + 13.0, ye + 13.0 + S["spline_h"], xs, zs_, S["spline_d"] / 2)
    for (hx, hz) in hole_pts:
        servo = servo - _cyl_y(ye - 3, ye + 0.5, hx, hz, S["hole_d"] / 2)
    C["servo"] = servo
    C["horn"] = _cyl_y(d["y_s0"], d["y_s0"] + S["horn_t"], xs, zs_, S["horn_d"] / 2) - _cyl_y(d["y_s0"] - 1, d["y_s0"] + 4, xs, zs_, 2.9)
    sscr = []
    for (hx, hz) in hole_pts:
        sscr.append(_cyl_y(ye + 4.0, ye + 6.4, hx, hz, 2.75) + _cyl_y(ye - 3.5, ye + 4.0, hx, hz, 1.5) + _cyl_y(ye - 5.0, ye - 2.5, hx, hz, 3.0))
    C["servo_screws"] = _fuse(sscr)
    C["ina219"] = _box(ina_x[0], ina_x[1], ina_y[0], ina_y[1], fz + 3.0, fz + 3.0 + ina_h)

    # ---------------- single-groove spool on the horn (printed) ----------------
    fl_t, gw = p["flange_t"], p["groove_w"]
    y0s = d["y_s0"]
    sp = _cyl_y(y0s, y0s + fl_t + 2.0, xs, zs_, d["r_flange"])                    # recess-side flange (thicker, holds the horn recess)
    sp = sp + _cyl_y(y0s, y0s + fl_t + 2.0 + gw + fl_t, xs, zs_, d["r_core"])
    sp = sp + _cyl_y(y0s + fl_t + 2.0 + gw, y0s + fl_t + 2.0 + gw + fl_t, xs, zs_, d["r_flange"])
    sp = sp - _cyl_y(y0s - 1, y0s + S["horn_t"], xs, zs_, S["horn_d"] / 2 + 0.2)      # horn recess (floor touches the horn top)
    sp = sp - _cyl_y(y0s - 1, y0s + 20, xs, zs_, 3.2)                                  # bore for the servo retaining screw
    for k in range(4):
        a = radians(45 + 90 * k)
        sp = sp - _cyl_y(y0s + S["horn_t"] - 0.1, y0s + 7.0, xs + S["horn_pcd"] / 2 * cos(a), zs_ + S["horn_pcd"] / 2 * sin(a), 0.9)   # M2 pilots
    ycord = y0s + fl_t + 2.0 + gw / 2
    sp = sp - _cyl_x(xs - d["r_flange"], xs, ycord, zs_ - d["r_core"] + 0.4, p["cord_d"] / 2 + 0.2)          # cord anchor hole
    C["spool"] = sp
    d["ycord"] = ycord

    # ---------------- whiffletree: main bar and two small bars (cord-through holes, 3 mm pins) ----------------
    xb = (nx0 + nx1) / 2 - 2.0
    d["xb"] = xb
    pin_y = (p["stop_y"][0] + p["stop_y"][1]) / 2, (p["stop_y"][2] + p["stop_y"][3]) / 2
    ymid = (pin_y[0] + pin_y[1]) / 2
    mb = _box(xb - 6, xb + 6, ymid - (pin_y[0] - ymid) - 6, ymid + (pin_y[0] - ymid) + 6, z_w - 2.5, z_w + 2.5)
    mb = mb - _cyl_z(z_w - 4, z_w + 4, xb, ymid, p["cord_d"] / 2 + 0.4)
    for py in pin_y:
        mb = mb - _cyl_z(z_w - 4, z_w + 4, xb, py, 1.6)
    C["whiffle_main"] = mb
    sm = []
    for k, py in enumerate(pin_y):
        y_a, y_b = (p["stop_y"][0], p["stop_y"][1]) if k == 0 else (p["stop_y"][2], p["stop_y"][3])
        half = abs(y_a - y_b) / 2 + 4.0
        s_ = _box(xb - 5, xb + 5, py - half, py + half, z_w + 3.0, z_w + 7.0)
        s_ = s_ - _cyl_z(z_w + 2, z_w + 8, xb, py, 1.6)
        for ye_ in (y_a, y_b):
            s_ = s_ - _cyl_z(z_w + 2, z_w + 8, xb, ye_, p["cord_d"] / 2 + 0.4)
        sm.append(s_)
    C["whiffle_small"] = _fuse(sm)
    C["whiffle_pins"] = _fuse([_cyl_z(z_w - 3.5, z_w + 9.0, xb, py, 1.5) for py in pin_y])

    # ---------------- cable channel on the cuff between the pods (printed) ----------------
    ch0, ch1 = p["brain_x"][1] + 0.5, p["motor_x"][0] - 0.5
    rc = lambda x: ar(x) + lt + ct       # noqa: E731
    chan = _sector(ch0, ch1, 0, rc(ch0) + 0.0, rc(ch0) + 2.0, -14.0, 14.0)
    chan = chan + _sector(ch0, ch1, 0, rc(ch0) + 0.0, rc(ch0) + 8.0, -14.0, -11.0) + _sector(ch0, ch1, 0, rc(ch0) + 0.0, rc(ch0) + 8.0, 11.0, 14.0)
    C["cable_channel"] = chan
    C["cable"] = _tube((ch0, 0.0, rc(ch0) + 4.5), (ch1, 0.0, rc(ch1) + 4.5), 1.6)

    # ---------------- hand side ----------------
    GT, pt = p["glove_t"], p["plate_t"]
    gz = PT / 2 + GT
    mcp = PL - 4.0
    glove = _box(0, mcp, -(PW / 2 + GT), PW / 2 + GT, -gz, gz) - _box(-1, mcp + 1, -PW / 2, PW / 2, -PT / 2, PT / 2)
    glove = glove - (_tube(to, thumb_end, tr) + Pos(*thumb_end) * Sphere(tr))
    C["glove"] = glove
    stitch = lambda x0_, x1_, y0_, y1_, z0_, z1_, skip=None: [  # noqa: E731
        _cyl_z(z0_ - 1, z1_ + 1, xx, yy, 0.75)
        for xx, yy in ([(x0_ + 3 + 6 * i, y) for i in range(int((x1_ - x0_ - 6) // 6) + 1) for y in (y0_ + 3, y1_ - 3)]
                       + [(x, y0_ + 3 + 6 * i) for i in range(1, int((y1_ - y0_ - 6) // 6)) for x in (x0_ + 3, x1_ - 3)])
        if skip is None or not skip(xx)]
    clipd, cliph = d["clip_d"], d["clip_h"]
    # dorsal plate: no cord (flexion only), carries the MPU6050 on two M3 posts and four rubber band hooks
    dp = _box(13, 63, -30, 30, gz, gz + pt)
    dp = dp - b.Compound(children=stitch(13, 63, -30, 30, gz, gz + pt, skip=lambda xx: xx < 23))
    mpu_l, mpu_w, mpu_t = p["mpu"]
    mpx, mpy = 36.0, 0.0
    for sx_ in (-p["mpu_hole_pitch"] / 2, p["mpu_hole_pitch"] / 2):
        dp = dp + (_cyl_z(gz + pt - 0.2, gz + pt + 5.0, mpx + sx_, mpy, 3.2) - _cyl_z(gz + pt + 1.0, gz + pt + 5.5, mpx + sx_, mpy, 1.25))
    for ys in p["stop_y"]:
        dp = dp + _cyl_z(gz + pt - 0.2, gz + pt + 6.0, 59.0, ys, 2.0) + _cyl_z(gz + pt + 4.5, gz + pt + 6.0, 59.0, ys, 3.2)   # T-post hook
    C["dorsal_plate"] = dp
    C["mpu_hand"] = _box(mpx - mpu_l / 2, mpx + mpu_l / 2, mpy - mpu_w / 2, mpy + mpu_w / 2, gz + pt + 5.0, gz + pt + 5.0 + mpu_t)
    # palmar plate with four straw clips (hole = straw OD + 0.3)
    pp = _box(7, 41, -30, 30, -gz - pt, -gz)
    pp = pp - b.Compound(children=stitch(7, 41, -30, 30, -gz - pt, -gz, skip=lambda xx: xx < 17))
    zsp = -(gz + pt + cliph / 2)
    blk = _box(7, 17, -28, 28, -gz - pt - cliph, -gz - pt)
    for ys in p["stop_y"]:
        blk = blk - _cyl_x(6, 18, ys, zsp, clipd / 2)
    C["palmar_plate"] = pp + blk

    # bendy straws from the nose clips to the palmar clips; 4.5 mm solid stand-ins
    so = p["straw_od"] / 2
    paths = straw_routes(d)
    C["straws"] = _fuse([_path(pts, so) for _, pts in paths])
    d["straw_pts"] = [pts for _, pts in paths]
    d["straw_len"] = [_plen(pts) for _, pts in paths]
    # short straws glued in the nose clips (stand-ins; same material)
    C["clip_straws"] = _fuse([_cyl_x(nx1 + 1.5, nx1 + clip_len + 6.0, ys, z_w, so) for ys in p["stop_y"]])

    # finger cuffs (C-clips) and thimbles: dorsal and palmar saddles joined by one 2 mm band, open on the other side
    ha = p["clip_arm_deg"]
    ct2 = p["cuff_t"] + p["cuff_liner_t"]
    cuffs_t, cuffs_l, th_t, th_l, tendons, tab_straws = [], [], [], [], [], []
    tr_ = p["cord_d"] / 2
    sbt = 2.0

    def cclip(x0_, x1_, y, r, liner, wall_, palmar_clip, dorsal_hook, mpu_pad, strap_w=6.4):
        ro = r + liner + wall_
        parts_t = []
        for c0 in (0.0, 180.0):
            parts_t.append(_sector(x0_, x1_, y, r + liner, ro, c0 - ha, c0 + ha))
            for e0 in (c0 - ha - 4.0, c0 + ha):
                parts_t.append(_sector(x0_, x1_, y, r, ro, e0, e0 + 4.0))
        parts_t.append(_sector(x0_, x1_, y, r, r + sbt, 90.0 - (90.0 - ha - 4.0), 90.0 + (90.0 - ha - 4.0)))
        lin = [_sector(x0_, x1_, y, r, r + liner, c0 - ha, c0 + ha) for c0 in (0.0, 180.0)]
        tabs = []
        cut_ = []
        we = min(10.0, x1_ - x0_)
        xm = (x0_ + x1_) / 2
        if palmar_clip:      # straw clip under the finger
            t = _box(xm - we / 2, xm + we / 2, y - cliph / 2, y + cliph / 2, -(ro + cliph - 0.5), -(ro - 0.5))
            t = t - _cyl_x(xm - we, xm + we, y, -(ro + d["clip_c"]), clipd / 2)
            tabs.append(t)
        if dorsal_hook:      # rubber band T-post
            tabs.append(_cyl_z(ro - 0.5, ro + 6.0, xm, y, 2.0) + _cyl_z(ro + 4.5, ro + 6.0, xm, y, 3.2))
        if mpu_pad:          # MPU6050 platform with two M3 posts on top of the dorsal saddle
            pl_ = _box(xm - mpu_l / 2, xm + mpu_l / 2, y - mpu_w / 2, y + mpu_w / 2, ro - 0.3, ro + 1.7)
            tabs.append(pl_)
            for sx_ in (-p["mpu_hole_pitch"] / 2, p["mpu_hole_pitch"] / 2):
                tabs.append(_cyl_z(ro + 1.5, ro + 6.5, xm + sx_, y, 3.2) - _cyl_z(ro + 2.5, ro + 7.0, xm + sx_, y, 1.25))
        # Velcro strap slots through both saddles at the open edge (6 mm strap)
        sl = min(strap_w, (x1_ - x0_) - 4.0)
        for ang_ in (-ha + 8.0, 180.0 + ha - 8.0):
            cut_.append(Pos(xm, y, 0) * Rot(-ang_, 0, 0) * Pos(0, 0, ro - wall_ / 2) * Box(sl, 1.6, wall_ + 1.0))
        out = _fuse(parts_t + tabs)
        for cs in cut_:
            out = out - cs
        return out, _fuse(lin), (ro, xm, we)

    d["tendon_h"] = []
    d["finger_parts"] = []
    for i, fg in enumerate(d["finger_geom"]):
        y, r = fg["y"], fg["r"]
        gxa, gxb = fg["guide_x"] - p["guide_cuff_w"] / 2, fg["guide_x"] + p["guide_cuff_w"] / 2
        axa, axb = fg["anchor_x"] - fg["anchor_w"] / 2, fg["anchor_x"] + fg["anchor_w"] / 2
        txa, txb = fg["thimble_x"] - fg["thimble_w"] / 2, fg["thimble_x"] + fg["thimble_w"] / 2
        parts_i = {}
        for tag, (xa, xb) in (("guide", (gxa, gxb)), ("anchor", (axa, axb))):
            t, l_, (ro, xm, we) = cclip(xa, xb, y, r, p["cuff_liner_t"], p["cuff_t"], True, False, (i == 0 and tag == "guide"))
            cuffs_t.append(t); cuffs_l.append(l_)
            tab_straws.append(_cyl_x(xm - we / 2 + 0.3, xm + we / 2 - 0.3, y, -(ro + d["clip_c"]), so))
            parts_i[tag] = t
        t, l_, (ro, xm, we) = cclip(txa, txb, y, r, p["cuff_liner_t"], p["thimble_t"], False, True, False)
        th_t.append(t); th_l.append(l_)
        parts_i["thimble"] = t
        d["finger_parts"].append(parts_i)
        hc = fg["hc"]
        ys = p["stop_y"][i]
        f = [(11.0, ys, zsp), (18.0, ys, zsp), (42.0, ys + (y - ys) * 0.35, -gz - pt - 1.1), (91.0, y * 0.98, -gz - tr_ - 1.0),
             (gxa - 2.0, y, -hc), (gxb, y, -hc), (axa - 1.0, y, -hc), (axb + 0.5, y, -hc)]
        tendons.append(_path(f, tr_))
    C["finger_cuffs"] = _fuse(cuffs_t)
    C["cuff_liners"] = _fuse(cuffs_l)
    C["thimbles"] = _fuse(th_t)
    C["thimble_liners"] = _fuse(th_l)
    C["tendons"] = _fuse(tendons)
    C["tab_straws"] = _fuse(tab_straws)
    # MPU6050 on the index proximal cuff platform
    fg0 = d["finger_geom"][0]
    ro0 = fg0["r"] + p["cuff_liner_t"] + p["cuff_t"]
    xm0 = fg0["guide_x"]
    C["mpu_index"] = _box(xm0 - mpu_l / 2, xm0 + mpu_l / 2, fg0["y"] - mpu_w / 2, fg0["y"] + mpu_w / 2, ro0 + 6.5, ro0 + 6.5 + mpu_t)
    # rubber bands from the thimble hooks to the dorsal plate hooks (stand-ins)
    bands = []
    for i, fg in enumerate(d["finger_geom"]):
        ht = fg["r"] + p["cuff_liner_t"] + p["thimble_t"] + 5.0
        bands.append(_path([(59.0, p["stop_y"][i], gz + pt + 5.5), (fg["guide_x"], fg["y"] * 0.9 + p["stop_y"][i] * 0.1, ht + 14.0), (fg["thimble_x"], fg["y"], ht + 1.0)], 0.5))
    C["rubber_bands"] = _fuse(bands)

    # thumb abduction spacer (FlexHand item 17, unchanged)
    s_ring = 40.0
    rc_ = tuple(to[i] + td[i] * s_ring for i in range(3))
    ring = Solid.make_cylinder(tr + 2.5, 12, Plane(origin=Vector(*rc_) - Vector(*td) * 6, z_dir=Vector(*td)))
    ring = ring - Solid.make_cylinder(tr, 14, Plane(origin=Vector(*rc_) - Vector(*td) * 7, z_dir=Vector(*td)))
    yb = PW / 2 + GT
    web = _box(44, 58, yb, yb + 9.5, -16, -2)
    for xs_ in (47.0, 55.0):
        for zs2 in (-12.0, -5.0):
            web = web - _cyl_y(yb - 1, yb + 3, xs_, zs2, 0.75)
    C["thumb_spacer"] = (ring + web) - (_tube(to, thumb_end, tr) + Pos(*thumb_end) * Sphere(tr))

    # ---------------- main cord (spool groove to the whiffletree) and cord stand-ins inside the nose ----------------
    xwb = d["xb"]
    cord_pts = [(xs, ycord, z_w), (xwb - 8.0, ycord * 0.4, z_w), (xwb, ymid, z_w)]
    C["cord_main"] = _path(cord_pts, tr_)
    C["inserts"] = _fuse(inserts)
    sub["cuff_shell"] = C["cuff_shell"]
    return {"c": C, "context": context, "d": d, "sub": sub}


# ---------------------------------------------------------------------------------------------
# printed parts and bought parts
PRINTED = {   # key -> (name, material, notes)
    "cuff_shell": ("Forearm cuff half shell", "PETG", "perforated 2.0 mm shell, print on its back (dorsal side down)"),
    "brain_base": ("Brain pod base", "PETG", "print floor down, no supports"),
    "brain_lid": ("Brain pod lid with Pi posts", "PETG", "print upside down (posts up), no supports"),
    "motor_base": ("Motor pod base with nose", "PETG", "print floor down, no supports (clip bosses bridge 4.8 mm)"),
    "motor_lid": ("Motor pod lid (e-stop hole)", "PETG", "print flat"),
    "nose_cover": ("Whiffletree nose cover", "PETG", "print flat"),
    "spool": ("Single-groove spool", "PETG", "print axis vertical, recess side up"),
    "whiffle_main": ("Whiffletree main bar", "PETG", "print flat"),
    "whiffle_small": ("Whiffletree small bars (2)", "PETG", "print flat"),
    "cable_channel": ("Cable channel", "PETG", "print on its back"),
    "dorsal_plate": ("Dorsal hand plate (MPU, band hooks)", "PETG", "print flat, posts up"),
    "palmar_plate": ("Palmar hand plate (straw clips)", "PETG", "print flat, clips up"),
    "finger_cuffs": ("Finger cuff C-clips (8)", "PETG", "print on the band side"),
    "thimbles": ("Fingertip thimble C-clips (4)", "PETG", "print on the band side"),
    "thumb_spacer": ("Thumb abduction spacer", "PETG", "print flat"),
}

GROUPS = {k: [k] for k in PRINTED}
GROUPS.update({"servo": ["servo", "horn"], "cells": ["cells"], "pi": ["raspberry_pi", "pi_heatsink"]})

_CACHE = {}


def build_parts(params=None):
    key = id(params) if params is not None else None
    if key in _CACHE:
        return _CACHE[key]
    m = components(params)
    C = m["c"]
    m["parts"] = {k: C[k] for k in PRINTED}
    _CACHE[key] = m
    return m


def build(params=None):
    from build123d import Compound
    return Compound(children=list(build_parts(params)["c"].values()))


# ------------------------------------------------------------------ constructability checks
CONTACTS = [
    ("cuff_shell", "cuff_liner", "liner glued inside the shell"),
    ("cuff_shell", "brain_base", "saddle ribs on the shell"),
    ("cuff_shell", "motor_base", "saddle ribs on the shell"),
    ("cuff_shell", "cuff_screws", "screw heads on the inside face of the shell"),
    ("cuff_screws", "inserts", "screws in the heat-set inserts"), ("inserts", "brain_base", "inserts in the bosses"),
    ("inserts", "motor_base", "inserts in the bosses"),
    ("lid_screws", "inserts", "lid and cover screws in inserts"),
    ("cuff_shell", "straps", "straps over the shell"),
    ("cuff_shell", "cable_channel", "channel on the shell"),
    ("cells", "brain_base", "cells in their saddles"),
    ("bucks", "brain_base", "boards on printed pads"), ("bms", "brain_base", ""), ("fuse_holder", "brain_base", ""),
    ("brain_lid", "brain_base", "lid on the walls"),
    ("raspberry_pi", "brain_lid", "Pi on the four lid posts"),
    ("pi_heatsink", "raspberry_pi", "heatsink on the SoC"),
    ("lid_screws", "brain_lid", "lid screw heads"),
    ("power_switch", "brain_base", "switch in the front wall"),
    ("status_led", "brain_lid", "LED in its window"),
    ("motor_lid", "motor_base", "lid on the walls"), ("nose_cover", "motor_base", "cover on the nose walls"),
    ("estop", "motor_lid", "stop button through the lid"),
    ("servo", "motor_base", "servo tabs on the mounting wall"),
    ("servo_screws", "motor_base", "screws through the wall"), ("servo_screws", "servo", "screws through the tabs"),
    ("horn", "servo", "horn on the spline"),
    ("spool", "horn", "spool on the horn"),
    ("ina219", "motor_base", "INA219 on pads"),
    ("cable", "cable_channel", "cable lies in the channel"),
    ("glove", "dorsal_plate", "plate stitched to the glove"),
    ("glove", "palmar_plate", "plate stitched to the glove"),
    ("glove", "thumb_spacer", "spacer stitched to the glove"),
    ("finger_cuffs", "cuff_liners", "liners glued in the saddles"),
    ("thimbles", "thimble_liners", "liners glued in the saddles"),
    ("mpu_hand", "dorsal_plate", "GY-521 on the two M3 posts"),
    ("mpu_index", "finger_cuffs", "GY-521 on the cuff platform posts"),
    ("rubber_bands", "dorsal_plate", "band on the plate hook"), ("rubber_bands", "thimbles", "band on the thimble hook"),
]
CLEARANCES = [
    ("spool", "motor_base", 0.3), ("spool", "servo", 0.2), ("spool", "estop", 1.0), ("spool", "motor_lid", 1.0),
    ("servo", "motor_lid", 1.0), ("servo", "estop", 1.0), ("servo", "ina219", 2.0),
    ("raspberry_pi", "brain_base", 0.5), ("raspberry_pi", "cells", 1.0), ("raspberry_pi", "bucks", 1.0),
    ("cells", "brain_lid", 1.0), ("pi_heatsink", "brain_lid", 5.0),
    ("straps", "brain_base", 1.0), ("straps", "motor_base", 1.0),
    ("straws", "glove", 0.3), ("straws", "cuff_shell", 0.3),
    ("motor_base", "brain_base", 2.0), ("cable_channel", "brain_base", 0.2), ("cable_channel", "motor_base", 0.2),
    ("whiffle_pins", "whiffle_main", 0.05), ("whiffle_pins", "whiffle_small", 0.05), ("whiffle_main", "whiffle_small", 0.3),
    ("whiffle_main", "motor_base", 0.3), ("whiffle_small", "motor_base", 0.3), ("whiffle_small", "nose_cover", 0.3),
    ("cord_main", "motor_base", 0.1),
]
# pairs that may overlap by construction: the cord lies inside the straws and the straws in the clips
IGNORE_OVERLAP = {("tendons", "tab_straws"), ("tendons", "straws"), ("cord_main", "whiffle_main"), ("cord_main", "spool"),
                  ("tab_straws", "finger_cuffs"), ("clip_straws", "motor_base"),
                  ("tendons", "palmar_plate"), ("straws", "palmar_plate"), ("straws", "clip_straws"),
                  ("tendons", "finger_cuffs"), ("rubber_bands", "dorsal_plate"), ("rubber_bands", "thimbles"),
                  ("straws", "motor_base"), ("straws", "tab_straws")}


def check(params=None, verbose=True):
    """Constructability checks: no two parts overlap, each joint touches, each clearance holds. Returns (passed, failed)."""
    import itertools
    m = build_parts(params)
    C = dict(m["c"])
    ctx = m["context"]
    keys = list(C)
    ok = bad = 0
    lines = []

    def vol(s_):
        try:
            return 0.0 if s_ is None else s_.volume
        except Exception:
            return 0.0

    def bbo(a, b_):
        A, B = a.bounding_box(), b_.bounding_box()
        return not (A.max.X < B.min.X - 0.1 or B.max.X < A.min.X - 0.1 or A.max.Y < B.min.Y - 0.1
                    or B.max.Y < A.min.Y - 0.1 or A.max.Z < B.min.Z - 0.1 or B.max.Z < A.min.Z - 0.1)
    for a, c in itertools.combinations(keys, 2):
        if (a, c) in IGNORE_OVERLAP or (c, a) in IGNORE_OVERLAP or not bbo(C[a], C[c]):
            continue
        v = vol(C[a] & C[c])
        if v > 0.5:
            bad += 1; lines.append(f"FAIL overlap {a} x {c}: {v:.1f} mm3")
        else:
            ok += 1
    soft = {"glove", "straps", "cuff_liner", "cuff_liners", "thimble_liners", "finger_cuffs", "thimbles",
            "thumb_spacer", "tendons", "tab_straws", "mpu_index", "rubber_bands"}
    for a in keys:
        if a in soft or not bbo(C[a], ctx):
            continue
        v = vol(C[a] & ctx)
        if v > 0.5:
            bad += 1; lines.append(f"FAIL {a} inside the forearm or hand: {v:.1f} mm3")
        else:
            ok += 1
    for a in soft:
        v = vol(C[a] & ctx)
        if v > 0.5:
            bad += 1; lines.append(f"FAIL {a} inside the forearm or hand: {v:.1f} mm3")
        else:
            ok += 1
    for a, c, why in CONTACTS:
        dd = C[a].distance_to(C[c])
        if dd < 0.05:
            ok += 1
        else:
            bad += 1; lines.append(f"FAIL {a} should touch {c} ({why}): gap {dd:.2f} mm")
    for a, c, gap in CLEARANCES:
        dd = C[a].distance_to(C[c])
        v = vol(C[a] & C[c])
        if dd >= gap - 1e-6 and v < 0.5:
            ok += 1
        else:
            bad += 1; lines.append(f"FAIL {a} to {c}: {dd:.2f} mm, needs {gap} mm")
    for k in keys:
        n = len(C[k].solids())
        lines.append(f"     {k:16s} {n:3d} solid(s), {C[k].volume / 1000:8.2f} cm3")
    if verbose:
        for ln in lines:
            print(ln)
        print(f"Constructability checks: {ok} passed, {bad} failed")
    return ok, bad



# ------------------------------------------------------------------ optional 1:2 gear stage (printed, not in the assembly)
def spur_gear(z, m=1.0, width=8.0, bore=6.4, backlash=0.1):
    """Spur gear, module m, z teeth, trapezoid teeth with a 20 deg flank angle (a printable approximation of the involute)."""
    b = _B()
    rp, rr, rt = z * m / 2.0, z * m / 2.0 - 1.25 * m, z * m / 2.0 + m
    half_p = (pi / (2.0 * z)) - backlash / (2.0 * rp)            # half tooth angle at the pitch circle
    flank = 0.364                                                 # tan(20 deg)
    pts = []
    for i in range(z):
        a0 = 2 * pi * i / z
        hr = half_p + (rp - rr) * flank / rr                      # half angle at the root
        ht = max(half_p - (rt - rp) * flank / rp, 0.05)           # half angle at the tip
        pts += [(rr * cos(a0 - hr), rr * sin(a0 - hr)), (rt * cos(a0 - ht), rt * sin(a0 - ht)),
                (rt * cos(a0 + ht), rt * sin(a0 + ht)), (rr * cos(a0 + hr), rr * sin(a0 + hr))]
    with b.BuildPart() as bp:
        with b.BuildSketch(b.Plane.XY):
            b.Polygon(*pts, align=None)
            b.Circle(bore / 2, mode=b.Mode.SUBTRACT)
        b.extrude(amount=width)
    return bp.part


def gear_stage():
    """20T servo gear (on the horn) and 40T spool gear (1:2 reduction), module 1, centre distance 30.2 mm"""
    return {"gear_servo_20t": spur_gear(20), "gear_spool_40t": spur_gear(40)}


def export(out=None):
    from build123d import Compound, export_step, export_stl
    import copy
    out = Path(out) if out else Path(__file__).resolve().parents[1]
    (out / "step").mkdir(parents=True, exist_ok=True); (out / "stl").mkdir(parents=True, exist_ok=True)
    m = build_parts()
    C = m["c"]
    asm = Compound(children=[copy.copy(C[k]) for k in C])
    export_step(asm, str(out / "step" / "rehab-glove-assembly.step"))
    export_step(Compound(children=[copy.copy(C[k]) for k in C] + [copy.copy(m["context"])]), str(out / "step" / "rehab-glove-on-forearm.step"))
    for k in PRINTED:
        export_step(C[k], str(out / "step" / f"glove-{k.replace('_', '-')}.step"))
        export_stl(C[k], str(out / "stl" / f"glove-{k.replace('_', '-')}.stl"), tolerance=0.05, angular_tolerance=0.3)
    export_stl(asm, str(out / "stl" / "rehab-glove-assembly.stl"), tolerance=0.1, angular_tolerance=0.4)
    for k, g in gear_stage().items():
        export_step(g, str(out / "step" / f"glove-{k.replace('_', '-')}-optional.step"))
        export_stl(g, str(out / "stl" / f"glove-{k.replace('_', '-')}-optional.stl"), tolerance=0.05, angular_tolerance=0.3)
    return m


if __name__ == "__main__":
    import sys
    if "--drive" in sys.argv:
        print_drive()
        sys.exit(0)
    if "--check" in sys.argv:
        print_drive()
        _, nbad = check()
        sys.exit(1 if nbad else 0)
    m = export()
    print_drive()
    for k in PRINTED:
        print(f"{k:16s} volume {m['c'][k].volume / 1000:8.2f} cm3")
    print("Wrote step/*.step and stl/*.stl")
