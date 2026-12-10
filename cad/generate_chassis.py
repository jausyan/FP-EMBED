#!/usr/bin/env python3
"""
"Fin" chassis v3 for the self-balancing robot (FP Sistem Tertanam) with JGA25-370 encoder motors.

  * The two JGA25 motors (round, 25 mm) lie ALONG the axle, end to end, each bolted by its gearbox face
    to the inside of a side FIN (shaft through the fin, wheel outside). Encoder tails meet in the middle.
  * layer 1 = BOTTOM PLATE with two saddles that cradle the motor cans (zip-tied) and tie the fins together
  * layer 2 = the 7x9 cm PERFBOARD (uncut, M3 hole in each corner) on a printed ADAPTER FRAME that screws onto the fin pads;
    the board holes lie 5 mm beyond the fin ends, so the frame carries four standoffs out to them
  * layer 3 = plain TOP PLATE (battery strapped on it, high = slow tipping = easier to balance)

Printed parts: fin (print 2x, same file), top plate, bottom plate (+ small fit-test piece).

Run:   python3 cad/generate_chassis.py
Makes: cad/stl/*.stl, cad/stl/assembly_preview.stl, assets/chassis_*.png

Assembled coordinates (mm): x forward, y left, z up, wheel axle at x = 0 / z = 0, y along the axle.
All sizes that depend on YOUR parts are in PARAMETERS. Needs: pip install --user manifold3d trimesh numpy pillow
"""
import os
import sys
import numpy as np
import trimesh
from manifold3d import Manifold, CrossSection, JoinType, OpType

HERE = os.path.dirname(os.path.abspath(__file__))
STL_DIR = os.path.join(HERE, "stl")
ASSET_DIR = os.path.join(HERE, "..", "assets")

# =============================== PARAMETERS ================================
# --- JGA25-370 gear motor with encoder (typical values, CHECK WITH CALIPERS) ---
MOTOR_D = 25.0          # gearbox / can diameter
MOTOR_LEN = 63.0        # from the mounting face to the end of the encoder tail
GEAR_LEN = 19.0         # gearbox length (depends on gear ratio)
TAIL_LEN = 8.7          # encoder PCB + cover behind the can
TAIL_D = 28.0           # encoder PCB diameter (a bit bigger than the can)
SHAFT_OUT = 10.0        # D-shaft length sticking out of the face
SHAFT_D = 4.0
BOSS_D = 7.0            # round boss around the shaft on the face (fits into the fin hole)
MOUNT_DZ = 8.5          # two M3 threaded holes in the face: this far above / below the shaft
MID_GAP = 6.0           # gap between the two encoder tails in the middle

# --- wheels (65 mm rubber wheel with a 4 mm D-bore hub) ---
WHEEL_D = 65.0
WHEEL_W = 26.0          # <- narrower wheel = narrower robot
WHEEL_GAP = 1.5         # air gap fin <-> wheel

# --- circuit board (7 x 9 cm perfboard, not cut) ---
BOARD_X, BOARD_Y, BOARD_T = 70.0, 90.0, 1.6      # 7 cm (front-back) x 9 cm (across the robot) perfboard
BOARD_HOLE = (31.0, 41.0)       # the board's four corner holes, 4 mm in from the corners (measure yours: edit here)
PAD_HOLE = (21.0, 41.0)         # the four screw holes of the fin pads (layer 2 and top plate)
TOP_X = 50.0                    # top plate length
ADAPT_T = 2.4                   # adapter frame thickness
ADAPT_W = 12.0                  # width of the frame bars
STANDOFF_H, STANDOFF_D = 4.0, 8.0   # lifts the board above the screw heads under it

# --- battery on the top plate, lying ACROSS the robot: fits a 2S LiPo or a 2x18650 holder (78 x 41 x 20) ---
BATT_X, BATT_Y, BATT_Z = 41.0, 78.0, 25.0

# --- structure ---
FIN_T = 3.0
FIN_IN = (2 * MOTOR_LEN + MID_GAP) / 2.0     # inner face of a fin, |y|   (= 66)
NECK = 15.0                     # fin half-width at the bottom (around the motor)
FIN_HALF = 26.0                 # fin half-width at the top: 52 mm front-to-back
FLARE_Z = (16.0, 40.0)
ZB = 45.0                       # top of the fin pads of layer 2 (the adapter frame lies on them)
BOARD_Z = ZB + ADAPT_T + STANDOFF_H   # underside of the perfboard (on the adapter standoffs)
ZT = 95.0                        # underside of the top plate (high battery = slow tipping)
PLATE_T = 2.4
FIN_BOTTOM = -24.0
FIN_TOP = ZT + PLATE_T + 3.0
PAD_H = 5.0
PAD_BOTTOM = -17.0              # top of the bottom plate = underside of the lower pads
TIE_T = 3.0                     # bottom plate thickness
PLATE_HALF_X = 17.0             # bottom plate half length (front-back)
LOW_PAD_X = (7.0, 14.5)         # lower pads x range (clear of the round motor)
LOW_PAD_Y = 10.0                # lower pads reach this far in from the fin
SADDLE_W = 12.0                 # saddle width along the axle
SADDLE_TOP = -2.0               # saddle top height (below the motor centre line so the motor drops in)
SCREW_D = 3.4                   # M3 clearance
PILOT_D = 2.7                   # M3 self-tapping pilot hole in a pad

SEG = 64
# ===========================================================================

FLOOR_Z = -WHEEL_D / 2.0
FIN_OUT = FIN_IN + FIN_T
SADDLE_Y = FIN_IN - (GEAR_LEN + (MOTOR_LEN - GEAR_LEN - TAIL_LEN) / 2.0)   # centre of the can along the axle


# ------------------------------ helpers -------------------------------------
def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def cyl(x, y, z0, z1, r, r2=None):
    return Manifold.cylinder(z1 - z0, r, r if r2 is None else r2, SEG).translate((x, y, z0))


def cyl_y(x, z, y0, y1, r, r2=None):
    """cylinder along +y from y0 to y1 (radius r at y0, r2 at y1)"""
    c = Manifold.cylinder(y1 - y0, r, r if r2 is None else r2, SEG)
    return c.rotate((-90, 0, 0)).translate((x, y0, z))


def stadium_z(x0, x1, y, z0, z1, r):
    return cyl(x0, y, z0, z1, r) + cyl(x1, y, z0, z1, r) + box(x0, x1, y - r, y + r, z0, z1)


def stadium_y(x, y0, y1, z0, z1, r):
    return cyl(x, y0, z0, z1, r) + cyl(x, y1, z0, z1, r) + box(x - r, x + r, y0, y1, z0, z1)


def rounded(points, r_out=3.0, r_in=0.0):
    cs = CrossSection([np.array(points, dtype=float)])
    if r_out:
        cs = cs.offset(-r_out, JoinType.Round, 2.0, 32).offset(r_out, JoinType.Round, 2.0, 32)
    if r_in:
        cs = cs.offset(r_in, JoinType.Round, 2.0, 32).offset(-r_in, JoinType.Round, 2.0, 32)
    return cs


def plate(points, z0, z1, r=3.0):
    return Manifold.extrude(rounded(points, r), z1 - z0).translate((0, 0, z0))


def rect(x0, x1, y0, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


# ------------------------------ parts ---------------------------------------
def wedge(xc, y0, zc):
    """pad: wedge sticking in from the fin, flat on top at height zc, gusseted underneath"""
    ya = FIN_IN + 0.3
    pts = []
    for x in (xc - 5, xc + 5):
        pts += [(x, ya, zc - 14), (x, ya, zc), (x, y0, zc), (x, y0, zc - PAD_H)]
    return Manifold.hull_points(pts)


def vslot(xc, y0, y1, z0, z1, r):
    """vertical stadium slot through the fin (axis along y), centres at z0 and z1"""
    return cyl_y(xc, z0, y0, y1, r) + cyl_y(xc, z1, y0, y1, r) + box(xc - r, xc + r, y0, y1, z0, z1)


def fin():
    """RIGHT fin (y > 0). The left fin is this part turned 180 degrees about the vertical axis."""
    prof = [(-NECK, FIN_BOTTOM), (NECK, FIN_BOTTOM), (NECK, FLARE_Z[0]), (FIN_HALF, FLARE_Z[1]),
            (FIN_HALF, FIN_TOP), (-FIN_HALF, FIN_TOP), (-FIN_HALF, FLARE_Z[1]), (-NECK, FLARE_Z[0])]
    cs = rounded(prof, 4.0, 6.0)
    f = Manifold.extrude(cs, FIN_T).rotate((90, 0, 0)).translate((0, FIN_OUT, 0))   # y in [FIN_IN, FIN_OUT]
    outline = Manifold.extrude(cs, FIN_OUT).rotate((90, 0, 0)).translate((0, FIN_OUT, 0))   # fin outline as a tall prism

    by = PAD_HOLE[1]
    y0 = by - 4.5
    for sx in (1, -1):
        for zc, bx in ((ZB, PAD_HOLE[0]), (ZT, PAD_HOLE[0])):   # pads UNDER the board / top plate, screws from above
            f = f + (wedge(sx * bx, y0, zc) ^ outline)      # pads never stick out past the fin edge
        xa, xb = LOW_PAD_X if sx > 0 else (-LOW_PAD_X[1], -LOW_PAD_X[0])
        f = f + box(xa, xb, FIN_IN - LOW_PAD_Y, FIN_IN + 0.3, PAD_BOTTOM, PAD_BOTTOM + PAD_H)

    y_in, y_out = FIN_IN - 1.0, FIN_OUT + 1.0
    holes = cyl_y(0, 0, y_in, y_out, BOSS_D / 2 + 0.4)       # shaft + boss: one round hole
    for sz in (1, -1):                                       # two M3 motor screws, countersunk on the outside
        z = sz * MOUNT_DZ
        holes += cyl_y(0, z, y_in, y_out, SCREW_D / 2)
        holes += cyl_y(0, z, FIN_OUT - 1.7, FIN_OUT, SCREW_D / 2, 3.2)
        holes += cyl_y(0, z, FIN_OUT, y_out, 3.2)
    holes += vslot(0, y_in, y_out, ZB + 12, ZT - 12, 9.0)    # light-weight window between the board and the top
    for sx in (1, -1):                                       # pilot holes in the pads
        for zc, bx in ((ZB, PAD_HOLE[0]), (ZT, PAD_HOLE[0])):
            holes += cyl(sx * bx, by, zc - 4.6, zc + 1, PILOT_D / 2)
        xm = sx * (LOW_PAD_X[0] + LOW_PAD_X[1]) / 2
        holes += cyl(xm, FIN_IN - LOW_PAD_Y / 2, PAD_BOTTOM - 1, PAD_BOTTOM + 4.0, PILOT_D / 2)
    return f - holes


def top_plate():
    z0, z1 = ZT, ZT + PLATE_T
    w = FIN_IN - 0.3
    p = plate(rect(-TOP_X / 2, TOP_X / 2, -w, w), z0, z1, 6.0)
    bx, by = PAD_HOLE
    for sx in (1, -1):
        for sy in (1, -1):
            p = p - cyl(sx * bx, sy * by, z0 - 1, z1 + 1, SCREW_D / 2)
    for y in (-15, 15):                                       # battery zip-tie slots (ties run along x)
        for x in (-(BATT_X / 2 + 2.5), BATT_X / 2 + 2.5):
            p = p - box(x - 1.2, x + 1.2, y - 2.2, y + 2.2, z0 - 1, z1 + 1)
    for sy in (1, -1):                                        # lightening windows
        p = p - plate(rect(-14, 14, min(sy * 46, sy * 62), max(sy * 46, sy * 62)), z0 - 1, z1 + 1, 3.0)
    return p


def adapter_frame():
    """Layer-2 adapter: a rectangular frame that lies on the four fin pads (screws at PAD_HOLE) and carries
    four standoffs under the corner holes of the 7x9 cm perfboard (BOARD_HOLE)."""
    z0, z1 = ZB, ZB + ADAPT_T
    px, py = PAD_HOLE
    bx, by = BOARD_HOLE
    xo, yo = bx + ADAPT_W / 2, by + ADAPT_W / 2
    ring = plate(rect(-xo, xo, -yo, yo), z0, z1, 3.0) - plate(rect(-(bx - ADAPT_W / 2), bx - ADAPT_W / 2,
                                                                  -(by - ADAPT_W / 2), by - ADAPT_W / 2), z0 - 1, z1 + 1, 2.0)
    for sx in (1, -1):
        for sy in (1, -1):
            ring = ring + cyl(sx * bx, sy * by, z1 - 0.1, z1 + STANDOFF_H, STANDOFF_D / 2)
    for sx in (1, -1):
        for sy in (1, -1):
            ring = ring - cyl(sx * px, sy * py, z0 - 1, z1 + 1, SCREW_D / 2)                          # screws into the fin pads
            ring = ring - cyl(sx * bx, sy * by, z0 + 0.6, z1 + STANDOFF_H + 1, PILOT_D / 2)           # screws of the board
    return ring


def bottom_plate():
    """plate under the motors: two saddles hold the motor cans (zip-tied), ties the two fins together"""
    z1 = PAD_BOTTOM
    z0 = z1 - TIE_T
    w = FIN_IN - 0.3
    p = plate(rect(-PLATE_HALF_X, PLATE_HALF_X, -w, w), z0, z1, 3.0)
    for sy in (1, -1):
        yc = sy * SADDLE_Y
        blk = box(-14, 14, yc - SADDLE_W / 2, yc + SADDLE_W / 2, z1 - 0.5, SADDLE_TOP)
        blk = blk - cyl_y(0, 0, yc - SADDLE_W / 2 - 1, yc + SADDLE_W / 2 + 1, MOTOR_D / 2 + 0.4)
        p = p + blk
        for x in (-15.6, 15.6):                               # zip-tie slots: tie goes round the motor can
            p = p - box(x - 1.3, x + 1.3, yc - 2.2, yc + 2.2, z0 - 1, z1 + 1)
    for sx in (1, -1):                                        # screws up into the lower fin pads
        for sy in (1, -1):
            xm = sx * (LOW_PAD_X[0] + LOW_PAD_X[1]) / 2
            p = p - cyl(xm, sy * (FIN_IN - LOW_PAD_Y / 2), z0 - 1, z1 + 1, SCREW_D / 2)
    return p


def fit_test_fin():
    """the lower part of a fin only (motor mount): print this first."""
    return fin() ^ box(-60, 60, 0, 80, FIN_BOTTOM - 1, 22.0)


# ------------------------------ dummies (collision checks only) -------------
def dummies():
    d = {}
    y_can_end = FIN_IN - (MOTOR_LEN - TAIL_LEN)
    for s, name in ((1, "R"), (-1, "L")):
        m = cyl_y(0, 0, y_can_end, FIN_IN, MOTOR_D / 2)
        m = m + cyl_y(0, 0, FIN_IN - MOTOR_LEN, y_can_end, TAIL_D / 2)
        m = m + cyl_y(0, 0, FIN_IN, FIN_IN + SHAFT_OUT, SHAFT_D / 2)
        w = cyl_y(0, 0, FIN_OUT + WHEEL_GAP, FIN_OUT + WHEEL_GAP + WHEEL_W, WHEEL_D / 2)
        if s < 0:
            m, w = m.mirror((0, 1, 0)), w.mirror((0, 1, 0))
        d["motor" + name] = m
        d["wheel" + name] = w
    d["perfboard"] = box(-BOARD_X / 2, BOARD_X / 2, -BOARD_Y / 2, BOARD_Y / 2, BOARD_Z, BOARD_Z + BOARD_T)
    d["esp32"] = box(-14, 14, -26, 26, BOARD_Z + BOARD_T, BOARD_Z + BOARD_T + 20)   # lies along the axle
    d["battery"] = box(-BATT_X / 2, BATT_X / 2, -BATT_Y / 2, BATT_Y / 2, ZT + PLATE_T, ZT + PLATE_T + BATT_Z)
    return d


# ------------------------------ output --------------------------------------
def to_trimesh(m):
    mesh = m.to_mesh()
    return trimesh.Trimesh(vertices=np.array(mesh.vert_properties)[:, :3],
                           faces=np.array(mesh.tri_verts), process=False)


def export(name, m, orient=None):
    mm = m.rotate(orient) if orient else m
    bb = mm.bounding_box()
    mf = mm.translate((0, 0, -bb[2]))
    tm = to_trimesh(mf)
    tm.export(os.path.join(STL_DIR, name + ".stl"))
    s = mf.bounding_box()
    print(f"  {name:26s} {s[3]-s[0]:6.1f} x {s[4]-s[1]:6.1f} x {s[5]-s[2]:6.1f} mm   {m.volume()/1000:5.1f} cm3"
          f"   watertight={tm.is_watertight}")
    return m.volume()


def centre_of_mass(parts, D):
    """rough mass / centre of mass (typical masses, grams). Returns (mass, z of CoM above the axle)."""
    rho = 1.27 * 0.85e-3          # g/mm3, PETG at a typical effective fill
    items = []
    for n, m in parts.items():
        items.append((m.volume() * rho, to_trimesh(m).center_mass[2]))
    items.append((85.0, 0.0)); items.append((85.0, 0.0))                 # 2 motors
    items.append((30.0, 0.0)); items.append((30.0, 0.0))                 # 2 wheels
    items.append((70.0, BOARD_Z + 10))                                        # perfboard + ESP32 + driver + IMU + buck + wires
    items.append((90.0, ZT + PLATE_T + BATT_Z / 2))                      # 3S LiPo ~1000 mAh
    mass = sum(i[0] for i in items)
    z = sum(i[0] * i[1] for i in items) / mass
    return mass, z


def main():
    os.makedirs(STL_DIR, exist_ok=True)
    os.makedirs(ASSET_DIR, exist_ok=True)
    for f in os.listdir(STL_DIR):                       # drop STLs from older designs
        if f.endswith(".stl"):
            os.remove(os.path.join(STL_DIR, f))

    F, TP, BP, AD = fin(), top_plate(), bottom_plate(), adapter_frame()
    TURN = (-90, 0, 0)                                  # lay a fin on its outer face (countersinks down)

    print("Printable parts:")
    export("00_fit_test_fin_bottom", fit_test_fin(), TURN)
    vol = 2 * export("01_fin_x2", F, TURN)
    vol += export("02_top_plate", TP)
    vol += export("03_bottom_plate_saddle", BP)
    vol += export("04_board_adapter_frame", AD)
    print(f"  total printed volume (solid): {vol/1000:.0f} cm3  ~ {vol/1000*1.27*0.8:.0f}-{vol/1000*1.27:.0f} g PETG")

    parts = {"finR": F, "finL": F.rotate((0, 0, 180)), "top": TP, "bottom": BP, "adapter": AD}
    asm = Manifold.batch_boolean(list(parts.values()), OpType.Add)
    to_trimesh(asm).export(os.path.join(STL_DIR, "assembly_preview.stl"))

    D = dummies()
    print("\nCollision check (printed part vs component or other part, overlap volume mm3):")
    bad = 0
    for pn, pm in parts.items():
        for dn, dm in D.items():
            v = (pm ^ dm).volume()
            if v > 0.5:
                bad += 1
                print(f"  OVERLAP  {pn:6s} x {dn:10s} {v:9.1f}")
    names = list(parts)
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            v = (parts[names[i]] ^ parts[names[j]]).volume()
            if v > 0.5:
                bad += 1
                print(f"  OVERLAP  {names[i]:6s} x {names[j]:6s} {v:9.1f}")
    print("  none" if bad == 0 else f"  {bad} overlaps")
    print("\nMinimum clearance (mm):")
    for pn in parts:
        g = min(parts[pn].min_gap(D["wheelR"], 20), parts[pn].min_gap(D["wheelL"], 20))
        print(f"  {pn:6s} to wheels {g:5.1f}")
    print("  bottom plate to motors: %.1f" % min(BP.min_gap(D["motorR"], 20), BP.min_gap(D["motorL"], 20)))
    print("  board to motors:        %.1f" % (BOARD_Z - MOTOR_D / 2))
    print("  ESP32 top to top plate: %.1f" % (ZT - (BOARD_Z + BOARD_T + 20)))
    print("  motor tails apart:      %.1f" % D["motorR"].min_gap(D["motorL"], 20))

    mass, zc = centre_of_mass(parts, D)
    print(f"\nEstimate: mass {mass:.0f} g, centre of mass {zc:.0f} mm above the axle (pendulum length l)")

    allm = Manifold.batch_boolean([D["wheelR"], D["wheelL"], asm, D["battery"]], OpType.Add).bounding_box()
    print("Robot envelope incl. wheels + battery:  length %.0f  width %.0f  height %.0f mm  (limit 200 wide, 300 tall)"
          % (allm[3] - allm[0], allm[4] - allm[1], allm[5] - allm[2]))
    try:
        sys.path.insert(0, HERE)
        import render
        for f in os.listdir(ASSET_DIR):
            if f.startswith("chassis_"):
                os.remove(os.path.join(ASSET_DIR, f))
        render.make_views(parts, D, os.path.join(ASSET_DIR, "chassis"))
    except Exception as e:
        print("render skipped:", e)


if __name__ == "__main__":
    main()
