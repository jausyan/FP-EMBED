# CHASSIS — "fin" frame for the JGA25 motors

Files: `cad/stl/*.stl` (print these) · `cad/generate_chassis.py` (parametric source) · `assets/chassis_*.png` (previews)

![assembly](assets/chassis_assembly_iso.png)

For: **2 × JGA25-370 motors with encoder** (Ø25 mm, lying along the axle), 65 mm wheels with a 4 mm D-bore, a **7 × 9 cm perfboard (not cut) with an M3 hole in each corner**, an L298N module, ESP32-WROOM, a **3S LiPo** (up to 78 × 41 × 25 mm). There is no sensor mount: the robot is remote-controlled only.

> **Not printed or test-fitted yet.** The JGA25 sizes below are typical values (suppliers differ by a few mm). Print the fit-test piece first (section 4) and measure your motor with calipers.

## 1. The idea

- **Two tall side fins** (52 mm front-to-back, narrower than the 65 mm wheel) stand beside the wheels.
- **The motors lie along the axle, end to end.** Each is bolted by its gearbox face to the inside of its fin; the shaft goes through the fin and the wheel sits outside. The two encoder tails meet in the middle (6 mm gap).
- **Layer 1, bottom plate:** two saddles cradle the motor cans (a zip tie around each) and the plate ties the fins together. This takes the weight of the motors off the two small screws in the gearbox faces.
- **Layer 2, perfboard (7 × 9 cm, uncut):** the fin pads stay as they were (screw holes 42 mm apart front-to-back, 82 mm across). A separate printed **adapter frame** lies on those four pads and carries four 4 mm **standoffs** out to the board's corner holes (62 × 82 mm), which are beyond the ends of the fins. The standoffs also lift the board above the screw heads under it. The 7 cm side runs front-to-back, the 9 cm side across.
- **Layer 3, top plate:** closes the fins at the top; the battery is strapped on it. A **high battery** puts the centre of mass up (about 38 mm above the axle), which makes the robot tip more slowly and easier to balance.

```
        fin                                   fin          z above the axle
     ┌───────┐   top plate (battery)       ┌───────┐
     │       │ ══[  battery  ]══════════   │       │   95   layer 3
     │       │                             │       │
     │       │  ───[ perfboard ]─────────  │       │   45   layer 2
      \      │                             │      /
       \  ┌──┴──[ motor L ]┐ ┌[ motor R ]──┴──┐   /      0   ← axle (motors lie along it)
        └─┘   saddle ▲     └─┘     saddle ▲   └─┘
          ═══════ bottom plate ═══════════════        -17   layer 1
        wheel                                  wheel
```

| Size (with wheels and battery) | Value | Limit |
|---|---|---|
| Length (front-back) | **74 mm** (the adapter frame; wheels are 65, fins 52) | none |
| Width (wheel to wheel) | **193 mm** | 200 mm |
| Height | **155 mm** | 300 mm |
| Printed parts | 90 cm³ ≈ **92–115 g** PETG | |
| **Whole robot** | ≈ **487 g**, centre of mass ≈ 38 mm above the axle | |

**The width is the price of the round motors:** 2 × 63 mm of motor + 6 mm gap + 2 fins + 2 wheels = 193 mm. That leaves only 7 mm margin to the 200 mm limit, so **check your wheel width** (26 mm assumed) and measure the finished robot. With narrower wheels (20 mm) it shrinks to 181 mm; change `WHEEL_W`.

## 2. Print list

| File | Qty | Part | Orientation |
|---|---|---|---|
| `00_fit_test_fin_bottom.stl` | 1 | Motor-mount area of a fin. **Print first** (about 10 min) | As exported (outer face down) |
| `01_fin_x2.stl` | **2** | The fin. **Print this same file twice**: the left fin is the right fin turned around | As exported: outer face down, pads up. No supports |
| `02_top_plate.stl` | 1 | Top plate 50 × 131 mm, screw holes, battery zip-tie slots, lightening windows | Flat |
| `03_bottom_plate_saddle.stl` | 1 | Bottom plate 34 × 131 mm with two saddles | Flat, saddles up. No supports |
| `04_board_adapter_frame.stl` | 1 | **Layer-2 adapter:** a 74 × 94 mm frame, 2.4 mm thick, four 8 mm standoffs for the perfboard | Flat, standoffs up. No supports |
| `assembly_preview.stl` | — | Everything in place (viewing only) | — |

Settings: PETG (PLA+ also OK), 0.2 mm layers, 4 perimeters, 20% infill, no supports. Holes can print slightly small: run a 3 mm drill through the countersunk motor holes.

## 3. Hardware and bolt guide

| Connection | Bolt | Qty | How it holds |
|---|---|---|---|
| **Motor to fin** (2 per motor) | **M3 × 6 countersunk (flat head)** | 4 | From the **outside** through the fin, into the **threaded M3 holes in the motor's gearbox face**. Head flush on the wheel side. 3 mm in the fin + 3 mm in the motor. If your motor's holes are deeper than 5 mm, M3 × 8 also works; never longer than the hole depth |
| **Adapter frame to fin pads** | **M3 × 6 pan head** | 4 | Through the frame (inner holes at 42 × 82 mm) into the 2.7 mm pilot holes in the pads, self-tapping. Heads end up under the board |
| **Perfboard to adapter standoffs** | **M3 × 6 pan head** | 4 | Through the board's corner holes into the standoffs (2.7 mm pilot), with an M3 washer on top of the board |
| **Top plate to fin pads** | **M3 × 6 pan head** | 4 | Same pads, higher up |
| **Bottom plate to fin pads** | **M3 × 6 pan head** | 4 | Screwed **from below** up into the low pads (only 3 mm of bite: do not over-tighten) |
| **Motor can to saddle** | **Zip tie 2.5 × 100 mm** | 2 | Around the motor can, through the slots either side of the saddle |
| **Battery to top plate** | **Zip tie 2.5 × 100 mm** | 2 | Through the four slots, around the battery |
| **Wheel to shaft** | the wheel's own set screw on the D-flat | 2 | Tighten on the flat; a drop of thread-locker keeps it from loosening |

Totals: **4 × M3 × 6 countersunk, 16 × M3 × 6 pan head, 4 × M3 washers, 4 zip ties for the motors and the battery** (buy a few spares of everything).

Rules:
- All bolts are **M3** (clearance holes 3.4 mm, pilot holes 2.7 mm). Everything is plastic: tighten until snug, then stop.
- The two motor holes in the face are **threaded in the motor**: use the right pitch (M3 × 0.5) and **never force them**. Check that your motor really has M3 holes (some JGA25 variants use M2.5; then use M2.5 × 6 countersunk, the fin holes take both).
- Put a drop of thread-locker or nail polish on the motor screws: balancing vibrates.
- The self-tapping holes in the pads are good for a few assemblies; do not take them in and out many times.
- Optional upgrade: **M3 heat-set inserts** in the pads (widen the pilot holes to about 4.0 mm in the script, use M3 × 8 pan heads).

**Perfboard (7 × 9 cm, no cutting):** use it as it is. The holes are assumed **4 mm in from each corner** (so 62 × 82 mm apart): measure yours with calipers and, if they differ, change `BOARD_HOLE` (and `BOARD_X/Y`) in the script; the adapter frame follows automatically and the fins do not change. The ESP32 (51 × 28) lies along the 9 cm direction, and the GY-521 and the buck converter go in the free area beside it. Plan the layout on paper first. Solder-side pins can reach 2 mm below the board: the 4 mm standoffs leave room. **The L298N module (about 43 × 43 mm, 27 mm tall with its heatsink) still does not fit next to the ESP32.** Put it on the top plate beside the battery (the plate is 131 mm long, the battery takes 78 mm, so a 43 mm module fits in the rest): fix it with double-sided foam tape or two M3 screws, heatsink up and uncovered, and run its wires to the board. Wiring: `wiring_scheme.svg`.

**Battery:** a **3S LiPo** (11.1 V, about 1000 mAh, about 90 g, typically 72 × 35 × 24 mm) lies across the top plate on two zip ties. The plate and the zip-tie slots take packs up to 41 × 78 × 25 mm: **check your pack's size**. It sits high, which makes the robot tip more slowly, so it is easier to balance.

**Motor wires:** orient each motor so that the **6-pin encoder connector points up** (it sits on the round encoder board at the rear); the wires then run straight up to the perfboard in the free space between motors and board. The two M3 holes are symmetric, so turn the motor by 180° if the connector ends up pointing down.

## 4. Fit test (about 10 min of printing)

Print `00_fit_test_fin_bottom`. Hold a motor against the flat inner side, shaft through the big hole. Check:
1. the shaft and the round boss on the gearbox face pass the **7.8 mm hole** (boss 7 mm),
2. the two countersunk holes line up with the two threaded holes in the motor (they are **17 mm apart, vertical**, 8.5 mm above and below the shaft),
3. an M3 × 6 countersunk screw goes through the fin and bites 3 mm in the motor,
4. the wheel pushes onto the shaft: the shaft sticks out 10 mm from the motor face, 7 mm beyond the fin; the wheel hub has about 5.5 mm to grip (1.5 mm air gap to the fin). If the hub is deeper, increase `WHEEL_GAP` or thin the fin.

If something is off, change the numbers at the top of `cad/generate_chassis.py` (`MOUNT_DZ`, `BOSS_D`, `SHAFT_OUT`, `MOTOR_LEN`, …) and run `python3 cad/generate_chassis.py`. The motor length matters most: **measure from the gearbox face to the end of the encoder board** and set `MOTOR_LEN` (and `GEAR_LEN` for the saddle position). A longer motor makes the robot wider.

## 5. Assembly

1. **Motors:** put a motor against the inner face of a fin, shaft through the hole, boss in the hole, connector up. Two M3 × 6 countersunk screws from the outside. Do both fins.
2. **Wheels** onto the shafts (set screw on the flat).
3. **Bottom plate:** push the two fins onto the plate (saddles under the motor cans) and fix with 4 × M3 × 6 from below. Zip-tie each motor can into its saddle: the two motors now sit on a rigid base.
4. **Adapter frame:** lower it between the fins onto the middle pads, 4 × M3 × 6 (screws at the inner holes). **Perfboard** (components facing up): lay it on the four standoffs, 4 × M3 × 6 with washers. Plug in the encoder and motor wires first if the connectors are hard to reach. 
5. **Top plate:** on the top pads, 4 × M3 × 6.
6. **Battery** on the top plate, lying across, with 2 zip ties. Put the power switch on the perfboard or on the battery lead.

Do `test/motor_test` with the wheels in the air before the first balance attempt.

## 6. Assumptions to check

| Assumption | If wrong |
|---|---|
| JGA25-370: Ø25 mm, **63 mm** from the face to the end of the encoder board, gearbox 19 mm | Measure; edit `MOTOR_LEN`, `GEAR_LEN`, `TAIL_LEN`. Width = 2 × `MOTOR_LEN` + 6 + 2 × (fin + wheel + gaps) |
| Two M3 holes in the face, **17 mm apart**, symmetric about the shaft | Fit test shows it. Edit `MOUNT_DZ` (half the spacing). If the motor has 3 or 4 holes, tell me |
| Boss around the shaft Ø7 mm, shaft Ø4 mm D, 10 mm long | `BOSS_D`, `SHAFT_D`, `SHAFT_OUT` |
| Encoder board Ø28 mm at most | `TAIL_D` (only used for the collision check) |
| Wheel Ø65 × 26 mm, 4 mm D-bore | `WHEEL_D`, `WHEEL_W` |
| Perfboard 70 × 90 mm, corner holes 4 mm in from the corners (so at (±31, ±41) from the centre) | `BOARD_X/Y`, `BOARD_HOLE` (the adapter frame follows) |
| Battery ≤ 41 × 78 × 20 mm, ESP32 on a header ≤ 20 mm tall | `BATT_X/Y/Z`, `ZT` |

## 7. Weight and balance (estimate)

| Part | Grams |
|---|---|
| Printed parts (2 fins, top plate, bottom plate with saddles, adapter frame) | 92–115 |
| 2 × JGA25-370 with encoder (about 85 g each) | 170 |
| 2 × 65 mm wheel (about 30 g each) | 60 |
| 3S LiPo ~1000 mAh | 90 |
| ESP32 + L298N + GY-521 + buck + perfboard + wires | 70 |
| Screws, zip ties | 10 |
| **Total** | **≈ 487–515 g** |

The motor, wheel, battery and board weights are typical values, not measured: weigh yours. The generator prints the centre of mass (about **38 mm** above the axle) and `test/sim/sim.cpp` uses it (`plant.mb`, `plant.l`). If your robot is much heavier or the centre of mass is much lower or higher, change those two numbers and run `test/sim/tune.py` again. A **taller** robot (raise `ZT` and `FIN_TOP`) tips more slowly and is easier to balance.

## 8. Regenerating

```bash
pip install --user manifold3d trimesh numpy pillow
python3 cad/generate_chassis.py
```

It rewrites all STL files and the preview images, and prints: parts watertight, no overlaps between parts or with the wheels, motors, board and battery (dummy blocks), clearances, the centre-of-mass estimate and the envelope.
