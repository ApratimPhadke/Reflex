# Bill of materials

Printed parts: PETG, 0.2 mm layers, 3 perimeters, 15% gyroid unless the table says otherwise. Mass and time are estimates from volume (no slicer): mass = volume x 1.27 g/cm3 x fill factor, time = mass / 12 g per hour + 15 min.

## Printed parts

| part | qty | orientation | volume cm3 | mass g | time h |
|---|---|---|---|---|---|
| Forearm cuff half shell | 1 | perforated 2.0 mm shell, print on its back (dorsal side down) | 50.1 | 35 | 3.2 |
| Brain pod base | 1 | print floor down, no supports | 62.5 | 44 | 3.9 |
| Brain pod lid with Pi posts | 1 | print upside down (posts up), no supports | 16.6 | 17 | 1.7 |
| Motor pod base with nose | 1 | print floor down, no supports (clip bosses bridge 4.8 mm) | 71.6 | 50 | 4.4 |
| Motor pod lid (e-stop hole) | 1 | print flat | 9.2 | 9 | 1.0 |
| Whiffletree nose cover | 1 | print flat | 4.5 | 6 | 0.7 |
| Single-groove spool | 1 | print axis vertical, recess side up | 10.8 | 11 | 1.2 |
| Whiffletree main bar | 1 | print flat | 2.5 | 3 | 0.5 |
| Whiffletree small bars (2) | 2 | print flat | 1.8 | 2 | 0.4 |
| Cable channel | 1 | print on its back | 1.2 | 2 | 0.4 |
| Dorsal hand plate (MPU, band hooks) | 1 | print flat, posts up | 8.1 | 8 | 0.9 |
| Palmar hand plate (straw clips) | 1 | print flat, clips up | 9.2 | 9 | 1.0 |
| Finger cuff C-clips (8) | 1 set of 8 | print on the band side | 20.0 | 20 | 1.9 |
| Fingertip thimble C-clips (4) | 1 set of 4 | print on the band side | 6.9 | 9 | 1.0 |
| Thumb abduction spacer | 1 | print flat | 3.1 | 4 | 0.6 |
| **total** | | | | **229** | **22.9** |
| optional gear stage (20T + 40T) | 1 + 1 | flat | 0.5 | 1 | 0.3 |

## Bought parts (confirm what you already have; sizes marked ASSUMED are not verified)

| item | qty | note |
|---|---|---|
| TowerPro MG995R servo | 1 | 40.7 x 19.7 x 42.9, tabs 54.5; tab hole pitch 49.5 x 10, shaft offset 10.3, tab height 26: UNCERTAIN, check the datasheet |
| round servo horn + horn screws (M2 x 8 self-tapping x4) + servo retaining screw | 1 | horn size 22 mm and PCD 16 mm ASSUMED |
| Raspberry Pi 4 (85 x 56, M2.5 holes 58 x 49) + heatsink | 1 | hangs upside down from the brain lid; M2.5 x 6 screws x4 |
| 18650 cells (18.4 x 65) | 2 | 2S in a printed saddle; protected cells with a fuse recommended |
| 2S USB-C BMS / charger board | 1 | 40 x 17 x 4 ASSUMED |
| LM2596 buck module (43 x 21 x 12) | 2 | 5 V for the Pi, 6 V for the servo: confirm modules and set the outputs before connecting |
| fuse + holder (22 x 7.5 x 9 ASSUMED) | 1 | fuse sized for the servo stall current |
| mini slide switch (panel mount, 12 x 6 opening) | 1 |  |
| status LED 5 mm | 1 |  |
| 16/18 mm e-stop button (18 mm hole as FlexHand) | 1 | wired to a Pi GPIO and in series with the servo supply |
| INA219 module (26 x 21 x 5 ASSUMED) | 1 | on the servo 6 V line, I2C to the Pi |
| GY-521 (MPU6050) 21 x 16, M3 holes | 2 | dorsal plate and index proximal cuff; 15.2 mm hole pitch ASSUMED |
| M3 x 10 screws + M3 heat-set inserts (Ø4 hole) | 22 inserts, 12 screws | lid, cover and rib screws |
| M3 x 12 screws, nuts | 4 + 4 | servo tabs |
| M3 x 12 pins / screws + nuts | 2 | whiffletree pins |
| cocktail straws, 4.5 mm OD ASSUMED | about 10 | glued into the straw clips (hole = OD + 0.3) |
| braided line 0.8 mm (Dyneema / PE) | about 4 m |  |
| Velcro strap 25 mm (cuff) + 6 mm (finger cuffs, 12) |  | cuff straps use the existing strap slots; finger C-clips use 6.4 x 1.6 slots |
| EVA foam liner, glove, rubber bands, thread (stitching to the glove) |  | as FlexHand |
