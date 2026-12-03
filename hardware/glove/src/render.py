"""PNG previews of the Reflex rehab glove (matplotlib, painter-sorted triangles).

Run from hardware/glove:  python src/render.py
Writes hardware/glove/renders/*.png: assembly iso, top, side, hand straight vs flexed, and every printed part alone.
"""
import sys
from math import radians
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import to_rgb
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

import model

OUT = HERE.parent / "renders"
OUT.mkdir(exist_ok=True)

# colour, alpha per component key
COL = {
    "context": ("#e8b9a0", 0.22), "cuff_shell": ("#3a74d6", 1.0), "cuff_liner": ("#8fa6c8", 0.5), "straps": ("#222222", 1.0),
    "cuff_screws": ("#aaaaaa", 1.0), "inserts": ("#c8a040", 1.0),
    "brain_base": ("#2f6fbf", 1.0), "brain_lid": ("#5fa0e8", 1.0), "motor_base": ("#1f9e8a", 1.0), "motor_lid": ("#52c7b3", 1.0),
    "nose_cover": ("#7fd8c8", 1.0), "spool": ("#e8892b", 1.0), "whiffle_main": ("#d9534f", 1.0), "whiffle_small": ("#f0a030", 1.0),
    "whiffle_pins": ("#bbbbbb", 1.0), "cable_channel": ("#8e5fbf", 1.0), "dorsal_plate": ("#2f6fbf", 1.0), "palmar_plate": ("#2f6fbf", 1.0),
    "finger_cuffs": ("#4fb050", 1.0), "thimbles": ("#7ac36a", 1.0), "thumb_spacer": ("#2f6fbf", 1.0),
    "cells": ("#555555", 1.0), "bucks": ("#1a5fb4", 1.0), "bms": ("#1c8a3c", 1.0), "fuse_holder": ("#d4b000", 1.0),
    "power_switch": ("#999999", 1.0), "status_led": ("#ff2020", 1.0), "raspberry_pi": ("#2d8a3a", 1.0), "pi_heatsink": ("#aaaaaa", 1.0),
    "lid_screws": ("#bbbbbb", 1.0), "estop": ("#e02020", 1.0), "servo": ("#222222", 1.0), "horn": ("#eeeeee", 1.0),
    "servo_screws": ("#bbbbbb", 1.0), "ina219": ("#1a3a8a", 1.0), "cable": ("#111111", 1.0), "glove": ("#c0c0c0", 0.35),
    "mpu_hand": ("#6a2c91", 1.0), "mpu_index": ("#6a2c91", 1.0), "straws": ("#9be0ff", 1.0), "clip_straws": ("#9be0ff", 1.0),
    "tab_straws": ("#9be0ff", 1.0), "tendons": ("#ff7f00", 1.0), "cord_main": ("#ff7f00", 1.0), "rubber_bands": ("#ee4455", 1.0),
    "cuff_liners": ("#8fa6c8", 0.6), "thimble_liners": ("#8fa6c8", 0.6), "digit": ("#e8b9a0", 0.5),
}


def tris(shape, tol=0.6, ang=0.5):
    try:
        v, t = shape.tessellate(tol, ang)
    except ValueError:
        return np.zeros((0, 3, 3))
    V = np.array([[p.X, p.Y, p.Z] for p in v], float)
    return V[np.array(t)] if len(t) else np.zeros((0, 3, 3))


def draw(items, views, fname, title="", lim=None, size=(11, 6), alpha_scale=1.0):
    """items: list of (triangles Nx3x3, hex colour, alpha); views: list of (elev, azim, subtitle)"""
    fig = plt.figure(figsize=size, dpi=190)
    allv = np.concatenate([t.reshape(-1, 3) for t, _, _ in items if len(t)])
    lo, hi = allv.min(0), allv.max(0)
    if lim:
        lo, hi = np.array(lim[0], float), np.array(lim[1], float)
    for k, (el, az, sub) in enumerate(views):
        ax = fig.add_subplot(1, len(views), k + 1, projection="3d")
        polys, cols = [], []
        L = np.array([0.4, -0.5, 0.75]); L /= np.linalg.norm(L)
        for T, c, a in items:
            if not len(T):
                continue
            n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
            nn = np.linalg.norm(n, axis=1, keepdims=True)
            n = n / np.where(nn == 0, 1, nn)
            sh = 0.45 + 0.55 * np.abs(n @ L)
            base = np.array(to_rgb(c))
            rgba = np.concatenate([np.clip(base[None, :] * sh[:, None], 0, 1), np.full((len(T), 1), min(1.0, a * alpha_scale))], axis=1)
            polys.append(T); cols.append(rgba)
        P = np.concatenate(polys); Cc = np.concatenate(cols)
        coll = Poly3DCollection(P, facecolors=Cc, edgecolors="none", linewidths=0)
        ax.add_collection3d(coll)
        ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(lo[2], hi[2])
        ax.set_box_aspect((hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]))
        ax.view_init(elev=el, azim=az)
        ax.set_axis_off()
        ax.set_title(sub, fontsize=9)
    fig.suptitle(title, fontsize=10)
    fig.tight_layout()
    fig.savefig(OUT / fname, bbox_inches="tight")
    plt.close(fig)
    print("wrote", fname)


def comp_items(m, keys=None, skip=(), ctx=True, tol=0.7):
    C = m["c"]
    items = []
    if ctx:
        items.append((tris(m["context"], 1.0, 0.6), *COL["context"]))
    for k in (keys or list(C)):
        if k in skip:
            continue
        col, a = COL.get(k, ("#888888", 1.0))
        items.append((tris(C[k], tol, 0.5), col, a))
    return items


# ---------------------------------------------------------------- flexed hand
def flexed(m, ang=(60.0, 85.0, 40.0)):
    """digits, finger cuffs, thimbles, tendon lines of the hand with the fingers flexed by (MCP, PIP, DIP) degrees"""
    from build123d import Pos, Rot, Sphere
    d = m["d"]
    p = d
    items = []
    th1, th2, th3 = ang
    gz = p["palm_t"] / 2 + p["glove_t"]
    zsp = -(gz + p["plate_t"] + p["clip_h"] / 2)

    def rot(pv, a):
        return Pos(*pv) * Rot(0, a, 0) * Pos(-pv[0], -pv[1], -pv[2])

    def rp(pv, a, pt):
        c, sn = np.cos(radians(a)), np.sin(radians(a))
        x, y_, z = pt[0] - pv[0], pt[1], pt[2] - pv[2]
        return (pv[0] + x * c + z * sn, y_, pv[2] - x * sn + z * c)

    lines = []
    for i, fg in enumerate(d["finger_geom"]):
        y, r = fg["y"], fg["r"]
        mcp, pip_, dip, tip = fg["mcp_x"], fg["pip_x"], fg["dip_x"], fg["mcp_x"] + fg["L"]
        T1 = rot((mcp, y, 0), th1)
        pip2 = rp((mcp, y, 0), th1, (pip_, y, 0))
        T2 = rot(pip2, th2) * T1
        dip3 = rp(pip2, th2, rp((mcp, y, 0), th1, (dip, y, 0)))
        T3 = rot(dip3, th3) * T2
        seg = [(mcp, pip_, T1), (pip_, dip, T2), (dip, tip, T3)]
        for (xa, xb_, T) in seg:
            s = model._cyl_x(xa, xb_, y, 0, r) + Pos(xb_, y, 0) * Sphere(r)
            items.append((tris(T * s, 0.7), "#e8b9a0", 0.5))
        parts = d["finger_parts"][i]
        items.append((tris(T1 * parts["guide"], 0.5), "#4fb050", 1.0))
        items.append((tris(T2 * parts["anchor"], 0.5), "#4fb050", 1.0))
        items.append((tris(T3 * parts["thimble"], 0.5), "#7ac36a", 1.0))
        # cord: palmar clip -> palm -> guide -> anchor cuff (straight pieces, flexed positions)
        ys = p["stop_y"][i]
        hc = fg["hc"]
        ax_ = fg["anchor_x"]
        gxx = fg["guide_x"]
        pts = [(18.0, ys, zsp), (mcp, y, -gz - 1.0), rp((mcp, y, 0), th1, (gxx, y, -hc)), rp(pip2, th2, rp((mcp, y, 0), th1, (ax_ - fg["anchor_w"] / 2, y, -hc)))]
        lines.append(pts)
    return items, lines


def render_all():
    m = model.build_parts()
    C = m["c"]
    d = m["d"]
    # --- assembly iso / top / side (everything on the arm) ---
    items = comp_items(m, skip=("inserts", "cuff_screws", "cuff_liner", "cuff_liners", "thimble_liners"))
    draw(items, [(24, -58, "isometric")], "assembly_iso.png", "Reflex rehab glove assembly on the forearm (right arm, palm down)", size=(12, 6))
    draw(items, [(90, -90, "top view (looking down at the back of the arm)")], "assembly_top.png", "top view", size=(13, 5.5))
    draw(items, [(0, -90, "side view from the ulnar side (X to the right, Z up)")], "assembly_side.png", "side view, fingers straight", size=(13, 5.5))
    draw(items, [(24, 120, "isometric from the thumb side")], "assembly_iso2.png", "isometric from the other side", size=(12, 6))
    # --- hand straight vs flexed ---
    lim = ([-70, -70, -50], [200, 70, 70])
    hand_keys = [k for k in ("glove", "dorsal_plate", "palmar_plate", "thumb_spacer", "mpu_hand", "rubber_bands", "straws",
                              "finger_cuffs", "thimbles", "tendons", "mpu_index", "tab_straws", "motor_base", "nose_cover", "cuff_shell",
                              "clip_straws")]
    straight = comp_items(m, keys=hand_keys)
    fl_items, lines = flexed(m)
    flexed_items = comp_items(m, keys=[k for k in hand_keys if k not in ("finger_cuffs", "thimbles", "tendons", "mpu_index", "tab_straws", "rubber_bands")], ctx=False)
    # forearm and palm without digits for the flexed view
    from build123d import Pos, Box
    forearm = model._cone_x(-d["arm_l"], 0, d["r_elbow"], d["r_wrist"])
    palm = Pos(d["palm_l"] / 2, 0, 0) * Box(d["palm_l"], d["palm_w"], d["palm_t"])
    flexed_items = [(tris(forearm + palm, 1.0), "#e8b9a0", 0.22)] + flexed_items + fl_items
    # straight view: strip the digit context (it is in 'context'); keep it
    fig = None
    # draw straight and flexed side by side by calling draw twice and stitching with matplotlib
    draw(straight, [(0, -90, "fingers straight")], "_hand_straight.png", "", lim=lim, size=(8, 4.2))
    draw_lines_items = flexed_items
    fig = plt.figure(figsize=(14, 4.6), dpi=190)
    for k, (its, ttl) in enumerate(((straight, "fingers straight"), (draw_lines_items, "fingers flexed (MCP 60, PIP 85, DIP 40 deg; cord sized for MCP 80 + PIP 100)"))):
        ax = fig.add_subplot(1, 2, k + 1, projection="3d")
        polys, cols = [], []
        L = np.array([0.4, -0.5, 0.75]); L /= np.linalg.norm(L)
        for T, c, a in its:
            if not len(T):
                continue
            n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
            nn = np.linalg.norm(n, axis=1, keepdims=True)
            n = n / np.where(nn == 0, 1, nn)
            sh = 0.45 + 0.55 * np.abs(n @ L)
            base = np.array(to_rgb(c))
            polys.append(T)
            cols.append(np.concatenate([np.clip(base[None, :] * sh[:, None], 0, 1), np.full((len(T), 1), a)], axis=1))
        ax.add_collection3d(Poly3DCollection(np.concatenate(polys), facecolors=np.concatenate(cols), edgecolors="none", linewidths=0))
        if k == 1:
            for pts in lines:
                P = np.array(pts)
                ax.plot(P[:, 0], P[:, 1], P[:, 2], color="#ff7f00", lw=1.6)
        ax.set_xlim(lim[0][0], lim[1][0]); ax.set_ylim(lim[0][1], lim[1][1]); ax.set_zlim(lim[0][2], lim[1][2])
        ax.set_box_aspect((lim[1][0] - lim[0][0], lim[1][1] - lim[0][1], lim[1][2] - lim[0][2]))
        ax.view_init(elev=0, azim=-90)
        ax.set_axis_off(); ax.set_title(ttl, fontsize=9)
    fig.tight_layout(); fig.savefig(OUT / "hand_straight_vs_flexed.png", bbox_inches="tight"); plt.close(fig)
    print("wrote hand_straight_vs_flexed.png")
    # --- internals: motor pod cut at y = 18 and brain pod without its lid ---
    from build123d import Box as _Box, Pos as _Pos
    clip = _Pos(0, -40, 60) * _Box(400, 116, 160)          # keeps y < 18
    its = []
    for k in ("cuff_shell", "motor_base", "servo", "horn", "spool", "servo_screws", "ina219", "whiffle_main", "whiffle_small", "whiffle_pins",
              "cord_main", "straws", "clip_straws", "estop", "motor_lid", "nose_cover"):
        shp = C[k]
        if k in ("motor_base", "motor_lid", "nose_cover", "estop"):
            shp = shp & clip
        col, a = COL.get(k, ("#888888", 1.0))
        its.append((tris(shp, 0.5, 0.5), col, a))
    lim_m = ([-125, -45, 30], [-5, 45, 110])
    draw(its, [(30, 125, "motor pod cut open (+Y wall removed): MG995R on its wall, spool on the horn, whiffletree in the nose")],
         "motor_pod_internals.png", "motor pod internals", lim=lim_m, size=(9, 6.5))
    its = []
    for k in ("cuff_shell", "brain_base", "cells", "bucks", "bms", "fuse_holder", "power_switch", "raspberry_pi", "pi_heatsink", "status_led", "cable_channel", "cable"):
        col, a = COL.get(k, ("#888888", 1.0))
        its.append((tris(C[k], 0.5, 0.5), col, a))
    its = [(tris(C["brain_base"] & (_Pos(0, -40, 60) * _Box(400, 80, 160)), 0.5, 0.5), "#2f6fbf", 1.0) if k == "brain_base" else x
           for k, x in zip(("cuff_shell", "brain_base", "cells", "bucks", "bms", "fuse_holder", "power_switch", "raspberry_pi", "pi_heatsink", "status_led", "cable_channel", "cable"), its)]
    lid = C["brain_lid"]
    its.append((tris(lid, 0.5, 0.5), "#5fa0e8", 0.12))
    lim_b = ([-240, -45, 30], [-125, 45, 110])
    draw(its, [(32, 125, "brain pod (half cut): Pi 4 hangs under the (translucent) lid; cells, bucks, BMS, fuse below")],
         "brain_pod_internals.png", "brain pod internals", lim=lim_b, size=(9, 6.5))
    # --- every printed part alone (iso) ---
    for k in model.PRINTED:
        col, a = COL.get(k, ("#888888", 1.0))
        views = [(25, -55, k)]
        if k in ("brain_lid", "motor_lid", "dorsal_plate", "palmar_plate", "nose_cover"):
            views = [(25, -55, k + " (as mounted)"), (-35, -55, "from below")]
        draw([(tris(C[k], 0.4, 0.4), col, a)], views, f"part_{k}.png", model.PRINTED[k][0], size=(5.5 * len(views), 4.5))


if __name__ == "__main__":
    render_all()
