"""Writes INTEGRITY.md and BOM.md from the model (volumes, bounding boxes, bed fit, mass and print-time estimates)."""
import sys
from math import pi
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import model

OUT = HERE.parent
m = model.build_parts()
C, d = m["c"], m["d"]
bed = model.MEAS["bed"]
q = model.drive_numbers()

WALL = {   # min printed wall / feature and overhang notes (from the parameters, checked by --check)
    "cuff_shell": ("2.0 (shell); webs between the 12 mm holes >= 5", "none: print dorsal side down, open side up (arch of a half cylinder, <= 45 deg at the lower edges)", "dorsal face down; layers wrap the arch (hoop load along layers)"),
    "brain_base": ("2.0 walls, 2.5 floor, 3.0 ribs, 2.0 pads", "SUPPORTS NEEDED under the floor between the saddle-rib legs (legs hang 5-30 mm below the floor); 45 deg rib fillets", "open side up; screw loads (ribs) act along the layers of the fins"),
    "brain_lid": ("2.0 plate, posts 6.4 OD with 2.3 pilot (2.05 wall)", "none: print upside down so the four Pi posts point up; vent slots 2.6 wide", "plate flat; post pull-out acts along the post axis (layers perpendicular: weakest direction, Pi is 46 g)"),
    "motor_base": ("2.0 walls, 2.5 floor, 4.0 servo wall, 3.0 ribs, 2.0 clip bosses", "SUPPORTS NEEDED under the floor between the rib legs; clip bores 4.8 and window 41x20 bridged by 4 mm wall only", "servo wall vertical: tab load acts in the plane of the wall (along layers)"),
    "motor_lid": ("2.0 plate", "none (e-stop hole 18.5 round, 4 mm bridges only)", "flat"),
    "nose_cover": ("2.0 plate", "none", "flat"),
    "spool": ("2.0 flanges, 4.0 core behind the recess, 3.2 bore, 0.9 pilots", "none: axis vertical, recess side up; cord anchor hole 1.6 (non-structural)", "axis vertical: torque and cord load act in the layer plane"),
    "whiffle_main": ("4.4 around the 3.2 pin holes (12 wide x 5 thick)", "none", "flat; cord pulls in plane"),
    "whiffle_small": ("3.4 around the pin hole; 4.0 end margin (10 wide x 4 thick)", "none", "flat; cord pulls in plane"),
    "cable_channel": ("2.0 floor, 2.1 side walls", "none: print on its back", "light load"),
    "dorsal_plate": ("2.5 plate, 6.4 OD posts (3.5 wall around the 2.5 M3 pilot)", "none: print flat, posts and band hooks up", "flat; hook pull is along the plate (band 3 N)"),
    "palmar_plate": ("2.5 plate, 2.0 around the 4.8 clip holes", "clip holes 4.8: bridge <= 4.8; print clips up", "flat; clip pull along X in plane"),
    "finger_cuffs": ("2.5 saddles, 2.0 band, 4.5 radial end walls, 2.0 around the 4.8 clip hole", "none when printed on the band side; strap slots 6.4 x 1.6", "arch loaded in hoop direction (along layers)"),
    "thimbles": ("2.0 saddles (thimble wall), 2.0 band", "none when printed on the band side", "hoop load along layers"),
    "thumb_spacer": ("2.0 (FlexHand part, unchanged)", "none", "as FlexHand"),
}
rows = []
for k, (name, mat, note) in model.PRINTED.items():
    s = C[k]
    bb = s.bounding_box()
    dims = (bb.max.X - bb.min.X, bb.max.Y - bb.min.Y, bb.max.Z - bb.min.Z)
    vol = s.volume / 1000.0
    fill = 0.55 if vol > 30 else (0.8 if vol > 8 else 1.0)
    g = vol * 1.27 * fill
    t = g / 12.0 + 0.25
    fits = sorted(dims)[2] <= max(bed) and sorted(dims)[1] <= min(bed) or (dims[0] <= bed[0] and dims[1] <= bed[1]) or (dims[0] <= bed[1] and dims[1] <= bed[0])
    # the part must fit the bed footprint in its print orientation; the cuff shell and pods are printed with the largest face down
    fits = sorted(dims)[2] <= max(bed) and sorted(dims)[1] <= min(bed)
    rows.append((k, name, mat, dims, vol, g, t, fits))

with open(OUT / "INTEGRITY.md", "w") as f:
    f.write("# Printed-part integrity table\n\n")
    f.write(f"Bed assumed {bed[0]:.0f} x {bed[1]:.0f} mm (ASSUMED, replace in `MEAS`). Material PETG (no TPU assumed). Rule: walls >= 2 mm, no supports where possible.\n\n")
    f.write("| part | material | min wall / key sections (mm) | overhangs / supports | fits bed | bbox X x Y x Z (mm) |\n|---|---|---|---|---|---|\n")
    for k, name, mat, dims, vol, g, t, fits in rows:
        w, o, ld = WALL[k]
        f.write(f"| {name} | {mat} | {w} | {o} | {'yes' if fits else 'NO'} | {dims[0]:.0f} x {dims[1]:.0f} x {dims[2]:.0f} |\n")
    f.write("\n## Print orientation versus load\n\n")
    for k, name, mat, dims, vol, g, t, fits in rows:
        f.write(f"- **{name}**: {WALL[k][2]}\n")
    f.write("\n## Known exceptions\n\n")
    f.write("- The two pod bases (`brain_base`, `motor_base`) need supports under the floor between the saddle-rib legs. The legs follow the FlexHand pack design. A later version should print the ribs as separate parts.\n")
    f.write("- Servo mount: the wall ligament between each tab hole and the window is 2.55 mm (>= 2.0 required).\n")
    f.write("- The wall around the spool cord anchor hole is thinner than 2 mm by design (it is a 1.6 mm hole through the groove, not a load path).\n")
    f.write("- Snap-on PETG C-clips (finger cuffs, thimbles) need the 2.0 mm band to flex: verify on your fingers; if they crack, print 0.2 mm thinner or switch to TPU.\n")
    f.write("\n## Hand calculations\n\n")
    T = model.SERVO["stall_5v"]
    r = d["r_eff"]
    F = T / (r / 1000)
    f.write(f"- Cord tension at stall 5 V: {T:.2f} N*m / {r:.2f} mm = {F:.0f} N. Spool torque path: 4 horn screws on a {model.SERVO['horn_pcd']:.0f} mm circle, "
            f"force per screw {T * 1000 / (4 * model.SERVO['horn_pcd'] / 2):.0f} N, bearing on a 1.8 mm pilot 7 mm deep: {T * 1000 / (4 * model.SERVO['horn_pcd'] / 2) / (1.8 * 7):.1f} MPa (PETG 40 MPa along layers: SF {40 / (T * 1000 / (4 * model.SERVO['horn_pcd'] / 2) / (1.8 * 7)):.0f}).\n")
    Fb = F / 2
    f.write(f"- Whiffletree main bar (12 x 5, pins 31.5 mm apart): bending moment {Fb / 2 * 15.75:.0f} N*mm, section modulus {5 * 12 * 12 / 6:.0f} mm3 -> {Fb / 2 * 15.75 / (5 * 12 * 12 / 6):.1f} MPa, SF {40 / (Fb / 2 * 15.75 / (5 * 12 * 12 / 6)):.1f} at stall.\n")
    mp = 1.0
    ft = (model.SERVO['stall_5v'] * 1000) / (20 * mp / 2)
    sig = ft / (8 * mp * 0.322)
    f.write(f"- Optional 20T servo gear (module 1, 8 mm wide): tooth force at stall {ft:.0f} N, Lewis bending stress {sig:.0f} MPa, SF {40 / sig:.1f} (PETG 40 MPa): it only passes if the stall torque is limited in software (INA219 current limit) or the gear is made wider.\n")
    f.write("- Servo wall tab ligament: stall reaction about 25 N on a 2.55 x 4 mm ligament: shear about 2.5 MPa, SF > 3.\n")
    f.write("- Pod lid screws and straps are lightly loaded (< 20 N): not calculated.\n")

with open(OUT / "BOM.md", "w") as f:
    f.write("# Bill of materials\n\nPrinted parts: PETG, 0.2 mm layers, 3 perimeters, 15% gyroid unless the table says otherwise. "
            "Mass and time are estimates from volume (no slicer): mass = volume x 1.27 g/cm3 x fill factor, time = mass / 12 g per hour + 15 min.\n\n")
    f.write("## Printed parts\n\n| part | qty | orientation | volume cm3 | mass g | time h |\n|---|---|---|---|---|---|\n")
    tm = tt = 0.0
    qty = {"finger_cuffs": "1 set of 8", "thimbles": "1 set of 4", "whiffle_small": "2"}
    for k, name, mat, dims, vol, g, t, fits in rows:
        f.write(f"| {name} | {qty.get(k, 1)} | {model.PRINTED[k][2]} | {vol:.1f} | {g:.0f} | {t:.1f} |\n")
        tm += g; tt += t
    f.write(f"| **total** | | | | **{tm:.0f}** | **{tt:.1f}** |\n")
    f.write("| optional gear stage (20T + 40T) | 1 + 1 | flat | 0.5 | 1 | 0.3 |\n\n")
    f.write("## Bought parts (confirm what you already have; sizes marked ASSUMED are not verified)\n\n| item | qty | note |\n|---|---|---|\n")
    for it in [
        ("TowerPro MG995R servo", 1, "40.7 x 19.7 x 42.9, tabs 54.5; tab hole pitch 49.5 x 10, shaft offset 10.3, tab height 26: UNCERTAIN, check the datasheet"),
        ("round servo horn + horn screws (M2 x 8 self-tapping x4) + servo retaining screw", 1, "horn size 22 mm and PCD 16 mm ASSUMED"),
        ("Raspberry Pi 4 (85 x 56, M2.5 holes 58 x 49) + heatsink", 1, "hangs upside down from the brain lid; M2.5 x 6 screws x4"),
        ("18650 cells (18.4 x 65)", 2, "2S in a printed saddle; protected cells with a fuse recommended"),
        ("2S USB-C BMS / charger board", 1, "40 x 17 x 4 ASSUMED"),
        ("LM2596 buck module (43 x 21 x 12)", 2, "5 V for the Pi, 6 V for the servo: confirm modules and set the outputs before connecting"),
        ("fuse + holder (22 x 7.5 x 9 ASSUMED)", 1, "fuse sized for the servo stall current"),
        ("mini slide switch (panel mount, 12 x 6 opening)", 1, ""), ("status LED 5 mm", 1, ""),
        ("16/18 mm e-stop button (18 mm hole as FlexHand)", 1, "wired to a Pi GPIO and in series with the servo supply"),
        ("INA219 module (26 x 21 x 5 ASSUMED)", 1, "on the servo 6 V line, I2C to the Pi"),
        ("GY-521 (MPU6050) 21 x 16, M3 holes", 2, "dorsal plate and index proximal cuff; 15.2 mm hole pitch ASSUMED"),
        ("M3 x 10 screws + M3 heat-set inserts (Ø4 hole)", "22 inserts, 12 screws", "lid, cover and rib screws"),
        ("M3 x 12 screws, nuts", "4 + 4", "servo tabs"), ("M3 x 12 pins / screws + nuts", 2, "whiffletree pins"),
        ("cocktail straws, 4.5 mm OD ASSUMED", "about 10", "glued into the straw clips (hole = OD + 0.3)"),
        ("braided line 0.8 mm (Dyneema / PE)", "about 4 m", ""),
        ("Velcro strap 25 mm (cuff) + 6 mm (finger cuffs, 12)", "", "cuff straps use the existing strap slots; finger C-clips use 6.4 x 1.6 slots"),
        ("EVA foam liner, glove, rubber bands, thread (stitching to the glove)", "", "as FlexHand"),
    ]:
        f.write(f"| {it[0]} | {it[1]} | {it[2]} |\n")
print("INTEGRITY.md and BOM.md written; total printed mass", round(tm), "g, time", round(tt, 1), "h")
for r_ in rows:
    print(r_[0], [round(x) for x in r_[3]], "fits" if r_[7] else "DOES NOT FIT")
