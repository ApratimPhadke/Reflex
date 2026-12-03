# Printed-part integrity table

Bed assumed 220 x 220 mm (ASSUMED, replace in `MEAS`). Material PETG (no TPU assumed). Rule: walls >= 2 mm, no supports where possible.

| part | material | min wall / key sections (mm) | overhangs / supports | fits bed | bbox X x Y x Z (mm) |
|---|---|---|---|---|---|
| Forearm cuff half shell | PETG | 2.0 (shell); webs between the 12 mm holes >= 5 | none: print dorsal side down, open side up (arch of a half cylinder, <= 45 deg at the lower edges) | yes | 194 x 95 x 55 |
| Brain pod base | PETG | 2.0 walls, 2.5 floor, 3.0 ribs, 2.0 pads | SUPPORTS NEEDED under the floor between the saddle-rib legs (legs hang 5-30 mm below the floor); 45 deg rib fillets | yes | 102 x 76 x 70 |
| Brain pod lid with Pi posts | PETG | 2.0 plate, posts 6.4 OD with 2.3 pilot (2.05 wall) | none: print upside down so the four Pi posts point up; vent slots 2.6 wide | yes | 102 x 76 x 19 |
| Motor pod base with nose | PETG | 2.0 walls, 2.5 floor, 4.0 servo wall, 3.0 ribs, 2.0 clip bosses | SUPPORTS NEEDED under the floor between the rib legs; clip bores 4.8 and window 41x20 bridged by 4 mm wall only | yes | 110 x 76 x 82 |
| Motor pod lid (e-stop hole) | PETG | 2.0 plate | none (e-stop hole 18.5 round, 4 mm bridges only) | yes | 65 x 76 x 2 |
| Whiffletree nose cover | PETG | 2.0 plate | none | yes | 37 x 62 x 2 |
| Single-groove spool | PETG | 2.0 flanges, 4.0 core behind the recess, 3.2 bore, 0.9 pilots | none: axis vertical, recess side up; cord anchor hole 1.6 (non-structural) | yes | 44 x 9 x 44 |
| Whiffletree main bar | PETG | 4.4 around the 3.2 pin holes (12 wide x 5 thick) | none | yes | 12 x 44 x 5 |
| Whiffletree small bars (2) | PETG | 3.4 around the pin hole; 4.0 end margin (10 wide x 4 thick) | none | yes | 10 x 55 x 4 |
| Cable channel | PETG | 2.0 floor, 2.1 side walls | none: print on its back | yes | 17 x 24 x 8 |
| Dorsal hand plate (MPU, band hooks) | PETG | 2.5 plate, 6.4 OD posts (3.5 wall around the 2.5 M3 pilot) | none: print flat, posts and band hooks up | yes | 50 x 60 x 8 |
| Palmar hand plate (straw clips) | PETG | 2.5 plate, 2.0 around the 4.8 clip holes | clip holes 4.8: bridge <= 4.8; print clips up | yes | 34 x 60 x 11 |
| Finger cuff C-clips (8) | PETG | 2.5 saddles, 2.0 band, 4.5 radial end walls, 2.0 around the 4.8 clip hole | none when printed on the band side; strap slots 6.4 x 1.6 | yes | 51 x 91 x 42 |
| Fingertip thimble C-clips (4) | PETG | 2.0 saddles (thimble wall), 2.0 band | none when printed on the band side | yes | 32 x 90 x 32 |
| Thumb abduction spacer | PETG | 2.0 (FlexHand part, unchanged) | none | yes | 24 x 29 x 28 |

## Print orientation versus load

- **Forearm cuff half shell**: dorsal face down; layers wrap the arch (hoop load along layers)
- **Brain pod base**: open side up; screw loads (ribs) act along the layers of the fins
- **Brain pod lid with Pi posts**: plate flat; post pull-out acts along the post axis (layers perpendicular: weakest direction, Pi is 46 g)
- **Motor pod base with nose**: servo wall vertical: tab load acts in the plane of the wall (along layers)
- **Motor pod lid (e-stop hole)**: flat
- **Whiffletree nose cover**: flat
- **Single-groove spool**: axis vertical: torque and cord load act in the layer plane
- **Whiffletree main bar**: flat; cord pulls in plane
- **Whiffletree small bars (2)**: flat; cord pulls in plane
- **Cable channel**: light load
- **Dorsal hand plate (MPU, band hooks)**: flat; hook pull is along the plate (band 3 N)
- **Palmar hand plate (straw clips)**: flat; clip pull along X in plane
- **Finger cuff C-clips (8)**: arch loaded in hoop direction (along layers)
- **Fingertip thimble C-clips (4)**: hoop load along layers
- **Thumb abduction spacer**: as FlexHand

## Known exceptions

- The two pod bases (`brain_base`, `motor_base`) need supports under the floor between the saddle-rib legs. The legs follow the FlexHand pack design. A later version should print the ribs as separate parts.
- Servo mount: the wall ligament between each tab hole and the window is 2.55 mm (>= 2.0 required).
- The wall around the spool cord anchor hole is thinner than 2 mm by design (it is a 1.6 mm hole through the groove, not a load path).
- Snap-on PETG C-clips (finger cuffs, thimbles) need the 2.0 mm band to flex: verify on your fingers; if they crack, print 0.2 mm thinner or switch to TPU.

## Hand calculations

- Cord tension at stall 5 V: 0.86 N*m / 18.35 mm = 47 N. Spool torque path: 4 horn screws on a 16 mm circle, force per screw 27 N, bearing on a 1.8 mm pilot 7 mm deep: 2.1 MPa (PETG 40 MPa along layers: SF 19).
- Whiffletree main bar (12 x 5, pins 31.5 mm apart): bending moment 185 N*mm, section modulus 120 mm3 -> 1.5 MPa, SF 25.9 at stall.
- Optional 20T servo gear (module 1, 8 mm wide): tooth force at stall 86 N, Lewis bending stress 34 MPa, SF 1.2 (PETG 40 MPa): it only passes if the stall torque is limited in software (INA219 current limit) or the gear is made wider.
- Servo wall tab ligament: stall reaction about 25 N on a 2.55 x 4 mm ligament: shear about 2.5 MPa, SF > 3.
- Pod lid screws and straps are lightly loaded (< 20 N): not calculated.
