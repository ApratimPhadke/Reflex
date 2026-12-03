# Reflex rehab glove (hardware)

Mechanical design derived from FlexHand by Amish Chadha (CERN-OHL-S-2.0), modified for a single MG995R servo, whiffletree and QNX guardian.

Source: https://github.com/BoujeeEnjinia1701/flexhand (commit d15c326). Hardware licence: `LICENSE` (CERN-OHL-S-2.0). Software licence of the CAD script: `LICENSE-SOFTWARE` (MIT).
Because CERN-OHL-S-2.0 is strongly reciprocal, everything in this folder stays under CERN-OHL-S-2.0 and must keep this notice.

PRELIMINARY, NOT FOR FABRICATION. Nothing here has been printed or worn. Read "What is assumed" first.

## Files

| path | what |
|---|---|
| `src/model_original.py` | FlexHand `cad/src/model.py`, untouched (only file it needs; it imports nothing else) |
| `src/model.py` | the adapted parametric model (build123d) |
| `src/render.py`, `src/contact_sheet.py` | PNG previews |
| `src/report.py` | writes `INTEGRITY.md` and `BOM.md` from the model |
| `step/`, `stl/` | one file per printed part, the assembly, the assembly on the forearm, and the optional gears |
| `renders/` | previews (assembly, top, side, straight vs flexed, internals, every part) |
| `INTEGRITY.md`, `BOM.md` | integrity table; bill of materials with print time and mass estimates |
| `ORIGINAL_CHECK_RESULT.txt`, `ADAPTED_CHECK_RESULT.txt` | `--check` output for the original and the adapted model |

```
python3 -m venv ~/venvs/cad && ~/venvs/cad/bin/pip install build123d matplotlib
cd hardware/glove
~/venvs/cad/bin/python src/model.py --drive    # spool radius and servo tension numbers
~/venvs/cad/bin/python src/model.py --check    # constructability checks (about 80 s)
~/venvs/cad/bin/python src/model.py            # export step/ and stl/
~/venvs/cad/bin/python src/render.py           # renders/
```

Results: the original FlexHand model passed 203 checks, 0 failed, before any change. The adapted model passes 209 checks, 0 failed (zero overlaps, every joint touches, every clearance met).

## What changed from FlexHand

1. **Drive.** Both gearmotors (25D x 71L), both two-groove spools, the idler bearings (623ZZ), the release plate and the motor bulkhead are removed. One TowerPro MG995R drives one single-groove spool that sits on the round servo horn (horn recess, 4 M2 pilots, retaining-screw bore). The spool radius comes from the model's own finger geometry (see the numbers below).
2. **Flexion / extension.** Flexion only, by the servo. The extension (antagonist) tendon path is gone. Extension is by rubber bands: T-post hooks on the thimbles and on the dorsal plate (four, one per finger).
3. **Whiffletree.** The eight balance pulleys, bearings, couplings, slack springs, the anchor block with its pucks and cover are replaced by a printed two-level whiffletree: a main bar (the spool cord passes through its centre hole) and two small bars on 3 mm pins (index + middle, ring + little). Cord-through holes only, no bearings.
4. **Cord guides.** The PTFE sheaths are replaced by cocktail straws glued into printed straw clips: four clips on the motor pod nose, four on the palmar plate, and one clip under every finger cuff. Clip hole = straw OD + 0.3 mm. Four bendy straws run from the nose clips around the side of the wrist to the palmar plate clips (same route as the FlexHand flexor sheaths).
5. **Two pods, no bag.** The one motor pack is replaced by
   - a **brain pod** on the forearm cuff near the elbow: Raspberry Pi 4 (hung upside down from the lid on four M2.5 posts, vent slots over the SoC), 2 x 18650 saddle, 2S USB-C BMS (USB-C opening in the wall), two LM2596 buck modules, fuse holder, slide-switch opening, status LED window;
   - a **motor pod** near the wrist: MG995R on a 4 mm mounting wall with a window and four M3 holes, the spool, the INA219 on pads, a nose with the whiffletree and a nose cover;
   - a **cable channel** on the cuff between the pods.
6. **Sensors.** Two GY-521 (MPU6050) mounts: two M3 posts on the dorsal hand plate, and a platform with two posts on the index proximal finger cuff.
7. **Cuffs and thimbles for PETG (no TPU assumed).** The 1 mm TPU side bands are replaced by one 2 mm band on the thumb side and an open snap-on C-clip on the other side, with 6.4 x 1.6 mm Velcro strap slots through both saddles. Cuff tabs now carry the straw clips.
8. **Forearm cuff.** Kept (perforated shell, liner, straps) but made 186 mm long (x = -240 to -46) and measured on the assumed forearm; saddle ribs moved to the two new pods (3 + 2 ribs, 10 M3 screws and inserts).
9. **Dorsal / palmar plates.** Dorsal plate: extensor sheath block removed; MPU posts and band hooks added. Palmar plate: sheath stop block becomes the four straw clips.
10. **Removed (not in your hardware):** gearmotors, encoders, ESP32 controller and drivers, bearings, balance pulleys, couplings, release plate, original pack base and lid, the 8-sheath anchor block.
11. **Added: --drive**, spool/servo numbers, sensitivity table; render script; report script; optional 1:2 gears (exported only).
12. **E-stop.** FlexHand's 18 mm e-stop hole is kept but it moved to the motor pod lid: the Pi (85 x 56) fills the brain pod lid, which leaves only 8 mm either side. Say if you want it on the brain pod instead.

## Spool radius and servo margin (from `python src/model.py --drive`)

| quantity | value |
|---|---|
| cord travel needed per finger (MCP 80 deg + PIP 100 deg, cord height 17-19 mm) | 54.7 mm |
| travel with 3 mm slack | 57.7 mm |
| spool effective radius r = travel / pi | **18.35 mm** (core 17.95, flange 21.85) |
| MG995R stall torque, 5 V (class value 8.8 kg*cm) | 0.86 N*m |
| tension available at the spool, stall | **47 N** (24 N at 50% continuous) |
| tension needed to close a relaxed hand (assumed) | 26 N without friction; 47-83 N depending on straw friction |
| margin at stall | **0.56 to 1.34** (mu 0.2 to 0.05); 1.0 at mu 0.1 |

Honest reading: with these assumptions one MG995R at 5 V is marginal to insufficient for a relaxed hand, mostly because of cord friction on the bends. Fixes in order of effect: shorter, straighter straw routes (lower friction); 6 V supply (0.98 N*m, 53 N); anchor the cord on the proximal cuffs only (less travel); a stronger servo.

**Optional 1:2 gear stage** (20T servo gear, 40T spool gear, module 1): at the same spool radius it doubles the tension (94 N) but halves the travel (28.8 mm, not enough to close the hand). Restoring the travel needs a doubled radius (36.7 mm), which gives back 47 N. Servo work over 180 deg is fixed at about 2.7 J, so a gear cannot fix a marginal servo. The gears are exported (`glove-gear-*-optional.*`) but are not placed in the assembly (the motor pod would need 30 mm more length). At stall their teeth only reach SF about 1.2 (see `INTEGRITY.md`): limit the current in software.

## What is assumed (the measurement fields in the brief were blank)

Replace these in `MEAS` / `PARAMS` at the top of `src/model.py`, then re-run `--drive` and `--check`.

- Finger lengths 72 / 80 / 74 / 60 mm, palm width 83 mm, wrist circumference 176 mm, forearm circumference 5 cm below the elbow 250 mm.
- Straw OD 4.5 mm (clip hole 4.8 mm). Cord 0.8 mm braided line.
- Bed 220 x 220 mm. **No TPU**: everything is PETG.
- MG995R details: body 40.7 x 19.7 x 42.9 and 54.5 mm tabs are as given; **UNCERTAIN: tab hole pitch 49.5 x 10 mm, hole 4.5 mm, shaft offset 10.3 mm from the nearer end, tab height 26 mm, horn 22 mm with 4 holes on a 16 mm circle, stall torque (MG995R datasheet not verified; 8.5-10 kg*cm class value used).** Check against your part before printing.
- Buck modules: LM2596 43 x 21 x 12 mm (you asked me to confirm: please confirm). INA219 26 x 21 x 5 mm (confirm). BMS 40 x 17 x 4 mm, fuse holder 22 x 7.5 x 9 mm, GY-521 hole pitch 15.2 mm: assumed.
- Pi 4 height 17 mm, SoC at 30 x 28 mm from the corner: assumed from memory (official drawing not read).
- Passive joint torques 0.06 / 0.04 N*m, rubber band 3 N per finger, straw friction 0.2: assumed; they set the force margin.
- Not modelled: wiring, the Pi's USB / Ethernet access (the lid must come off for it), cord inside the straws, the thumb tendon.
