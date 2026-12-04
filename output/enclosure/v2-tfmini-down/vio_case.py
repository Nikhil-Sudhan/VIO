"""
Grimlock VIO enclosure v2 - Pi 5 + Camera Module 2 + LSM6DSOX + TFmini-S (downward)
Parametric CadQuery model. All units mm.

Case frame:  X = forward (camera looks +X), Y = left, Z = up. Origin = rear-right-bottom outer corner
             (rear = Pi USB/Ethernet end, Y=0 side = Pi USB-C/HDMI side).

Run:  python3 vio_case.py   -> writes STL per part + STEP assembly into ./out
"""
import os
import cadquery as cq

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
os.makedirs(OUT, exist_ok=True)

# ------------------------------------------------------------------ PARAMETERS
# --- case shell
L = 146.0          # outer length (X)
W = 68.0           # outer width (Y)
H = 38.0           # base wall height (lid sits on top)
WALL = 2.5
FLOOR = 3.0
LID_T = 2.5
LID_LIP = 3.0      # lip depth inside walls
FIT = 0.3          # general sliding clearance per side

# --- fasteners
M3_INSERT_D = 4.0  # heat-set insert hole (check your insert supplier)
M3_INSERT_DEPTH = 5.5
M3_CLEAR = 3.4
M3_CSK_D = 6.4
M25_PILOT = 2.2    # M2.5 self-tap pilot (Pi + IMU)
M2_PILOT = 1.7     # M2 self-tap pilot (camera)

# --- Raspberry Pi 5 (manufacturer drawing: 85x56, holes 3.5 / 61.5 x 3.5 / 52.5, dia 2.7)
PI_L, PI_W, PI_T = 85.0, 56.0, 1.6
PI_HOLES = [(3.5, 3.5), (61.5, 3.5), (3.5, 52.5), (61.5, 52.5)]
PX0 = 3.0          # case X of the Pi USB/Ethernet board edge
PY0 = 3.5          # case Y of the Pi USB-C/HDMI board edge
PI_STANDOFF = 5.0
PI_BOT = FLOOR + PI_STANDOFF
PI_TOP = PI_BOT + PI_T
# port centres along the USB-C/HDMI edge (x from the non-USB end) - manufacturer drawing
PI_USBC_X, PI_HDMI0_X, PI_HDMI1_X = 11.2, 25.8, 39.2
PI_USB_STACK_H = 16.5   # tallest port stack above PCB (USB)  - unverified, generous
COOLER_H = 13.7         # official Active Cooler height above PCB (drawing value, unverified label)

def pi_xy(xp, yp):
    """Pi-drawing coordinates -> case coordinates (USB end toward rear)."""
    return PX0 + (PI_L - xp), PY0 + yp

# --- Camera Module 2 (25 x 23.86, 4x dia 2.2, 21 x 12.5 pattern) - VERIFY against your board
CAM_W, CAM_H, CAM_T = 25.0, 23.86, 1.0
CAM_HOLE_DX = 21.0              # horizontal hole spacing
CAM_HOLE_TOP = 2.0              # top hole row from top edge
CAM_HOLE_DZ = 12.5              # vertical hole spacing
CAM_LENS_FROM_TOP = 9.46        # lens centre from top edge
CAM_LENS_H = 5.5                # lens holder height above PCB front face
CAM_LENS_SQ = 8.5
CAM_CONN_W, CAM_CONN_H = 23.0, 8.0   # back-side FFC connector + ribbon window
CAM_STANDOFF = 4.0
CAM_Z0 = 11.0                   # camera PCB bottom edge height

# --- Adafruit LSM6DSOX #4438 (25.4 x 17.78, 2 holes 20.32 apart) - VERIFY hole row side
IMU_L, IMU_W, IMU_T = 25.4, 17.78, 1.6
IMU_HOLE_DX = 20.32
IMU_HOLE_EDGE = 2.54            # hole row distance from its long edge
IMU_BOSS_H = 2.0
IMU_SEP = 25.0                  # camera PCB front face -> IMU chip centre (X). Allowed 20-45.
IMU_HOLES_TOWARD = -1           # -1: hole row toward rear, +1: toward camera

# --- TFmini-S (42 x 15 x 16 datasheet envelope). Lens face DOWN.
LID_X, LID_Y, LID_Z = 42.0, 15.0, 16.0   # face footprint X x Y, depth Z (optical axis)
LIDAR_FIT = 0.3
LIDAR_LIP = 1.8                 # ledge the lens face rests on
LIDAR_LIP_T = 1.5               # ledge thickness (lens face height above case bottom)
LIDAR_WALL = 2.5

# --- sensor carrier
C_T = 4.0                       # carrier wall thickness
C_BOT = 6.0                     # carrier bottom plate (holds M3 inserts)
C_RECESS = 1.0                  # keyed seat depth in base floor
C_Y0 = 3.5                      # carrier Y start
PLAT_IN = 31.0                  # IMU platform inner size (between side walls)
PLAT_T = 4.0

# ------------------------------------------------------------------ DERIVED
CW = PLAT_IN + 2 * C_T                      # carrier width
CYc = C_Y0 + CW / 2                         # camera / IMU centre line Y
lens_front_x = L - WALL - 1.0
cam_pcb_front = lens_front_x - CAM_LENS_H
cam_pcb_back = cam_pcb_front - CAM_T
plate_front = cam_pcb_back - CAM_STANDOFF
plate_back = plate_front - C_T
cam_top = CAM_Z0 + CAM_H
lens_z = cam_top - CAM_LENS_FROM_TOP
imu_x = cam_pcb_front - IMU_SEP
imu_chip_z = lens_z                          # align IMU chip with optical axis height
plat_top = imu_chip_z - (IMU_BOSS_H + IMU_T + 0.4)
plat_bot = plat_top - PLAT_T
c_x0 = imu_x - PLAT_IN / 2 - 0.0             # carrier rear
c_x0 = min(c_x0, plate_back - PLAT_IN)
c_z0 = FLOOR - C_RECESS
plate_top = H - LID_LIP - 0.6

# lidar pocket (inner)
lp_x1 = L - WALL
lp_x0 = lp_x1 - (LID_X + 2 * LIDAR_FIT)
lp_y1 = W - WALL
lp_y0 = lp_y1 - (LID_Y + 2 * LIDAR_FIT)
lp_z0 = LIDAR_LIP_T
lp_z1 = lp_z0 + LID_Z
lidar_cx, lidar_cy = (lp_x0 + lp_x1) / 2, (lp_y0 + lp_y1) / 2

LUG_D = 9.0
LUG_OFF = 3.5
LUG_X = [18.0, L - 18.0]
LUG_Y = [-LUG_OFF, W + LUG_OFF]


# ------------------------------------------------------------------ HELPERS
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def cyl(x, y, z0, z1, d):
    return cq.Workplane("XY").circle(d / 2).extrude(z1 - z0).translate((x, y, z0))

def cylx(x0, x1, y, z, d):
    return cq.Workplane("YZ").circle(d / 2).extrude(x1 - x0).translate((x0, y, z))

def cyly(y0, y1, x, z, d):
    return cq.Workplane("XZ").circle(d / 2).extrude(-(y1 - y0)).translate((x, y0, z))


# ------------------------------------------------------------------ BASE
def make_base():
    b = box(0, L, 0, W, 0, H).cut(box(WALL, L - WALL, WALL, W - WALL, FLOOR, H + 1))

    # outside lugs: lid screws (top) + external mounting pattern (bottom)
    for x in LUG_X:
        for y in LUG_Y:
            yw = 0 if y < 0 else W
            lug = cyl(x, y, 0, H, LUG_D).union(box(x - LUG_D / 2, x + LUG_D / 2, min(y, yw), max(y, yw), 0, H))
            b = b.union(lug)
            b = b.cut(cyl(x, y, H - M3_INSERT_DEPTH, H + 1, M3_INSERT_D))
            b = b.cut(cyl(x, y, -1, M3_INSERT_DEPTH, M3_INSERT_D))

    # Pi standoffs
    for xp, yp in PI_HOLES:
        x, y = pi_xy(xp, yp)
        b = b.union(cyl(x, y, FLOOR - 0.1, PI_BOT, 6.0)).cut(cyl(x, y, FLOOR - 2, PI_BOT + 1, M25_PILOT))

    # rear wall: USB x2 + Ethernet opening
    b = b.cut(box(-1, WALL + 1, PY0 + 1.0, PY0 + PI_W - 1.0, PI_TOP - 0.8, PI_TOP + PI_USB_STACK_H + 0.5))
    # side wall: USB-C + 2x micro-HDMI plug bodies
    zc = PI_TOP + 1.6
    for xp, w, h in [(PI_USBC_X, 12.5, 7.5), (PI_HDMI0_X, 11.0, 7.0), (PI_HDMI1_X, 11.0, 7.0)]:
        x, _ = pi_xy(xp, 0)
        b = b.cut(box(x - w / 2, x + w / 2, -1, WALL + 1, zc - h / 2, zc + h / 2))
    # cooler exhaust / side vents, both long walls, above the ports
    for i in range(9):
        x0 = 22 + i * 6.0
        for y0, y1 in [(-1, WALL + 1), (W - WALL - 1, W + 1)]:
            b = b.cut(box(x0, x0 + 3.0, y0, y1, 20.0, H - 4.0))

    # camera aperture: flared, chamfered, no tunnel
    ap = (cq.Workplane("YZ", origin=(L - WALL - 0.01, 0, 0)).center(CYc, lens_z).rect(14.0, 13.0)
          .workplane(offset=WALL + 0.02).rect(21.0, 18.0).loft(combine=True))
    b = b.cut(ap)

    # sensor carrier keyed seat + countersunk screws from below
    b = b.cut(box(c_x0 - FIT, plate_front + FIT, C_Y0 - FIT, C_Y0 + CW + FIT, c_z0, FLOOR + 0.01))
    for x, y in carrier_screws():
        b = b.cut(cyl(x, y, -1, c_z0 + 0.01, M3_CLEAR))
        b = b.cut(cq.Workplane("XY").circle(M3_CSK_D / 2).workplane(offset=1.7).circle(M3_CLEAR / 2)
                  .loft().translate((x, y, -0.001)))

    # ---------------- TFmini-S downward pocket
    b = b.union(box(lp_x0 - LIDAR_WALL, lp_x1 + 0.01, lp_y0 - LIDAR_WALL, lp_y1 + 0.01, 0, lp_z1))
    b = b.cut(box(lp_x0, lp_x1, lp_y0, lp_y1, lp_z0, H + 1))                       # body cavity
    b = b.cut(box(lp_x0 + LIDAR_LIP, lp_x1 - LIDAR_LIP, lp_y0 + LIDAR_LIP, lp_y1 - LIDAR_LIP, -1, lp_z0 + 0.01))  # window
    # clamp bosses behind the pocket
    for y in clamp_boss_y():
        bx = lp_x0 - LIDAR_WALL - 3.5
        b = b.union(cyl(bx, y, FLOOR - 0.1, lp_z1, 7.5).union(box(bx, lp_x0 - LIDAR_WALL + 0.1, y - 3.75, y + 3.75, FLOOR - 0.1, lp_z1)))
        b = b.cut(cyl(bx, y, lp_z1 - M3_INSERT_DEPTH, lp_z1 + 1, M3_INSERT_D))
    # small finger notch to push the lidar out from below
    return b


def carrier_screws():
    xs = [c_x0 + 5.0, plate_front - 5.0]
    ys = [C_Y0 + 6.0 + C_T, C_Y0 + CW - 6.0 - C_T]
    return [(x, y) for x in xs for y in ys]


def clamp_boss_y():
    return [lp_y0 + 3.0, lp_y1 - 3.0]


# ------------------------------------------------------------------ SENSOR CARRIER (one rigid piece)
def make_carrier():
    y0, y1 = C_Y0, C_Y0 + CW
    c = box(c_x0, plate_front, y0, y1, c_z0, c_z0 + C_BOT)                    # bottom plate
    c = c.union(box(c_x0, plate_back, y0, y0 + C_T, c_z0, plat_top))         # side walls
    c = c.union(box(c_x0, plate_back, y1 - C_T, y1, c_z0, plat_top))
    c = c.union(box(c_x0, plate_back, y0, y1, plat_bot, plat_top))           # IMU platform
    c = c.union(box(plate_back, plate_front, y0, y1, c_z0, plate_top))       # camera plate
    c = c.union(box(c_x0, c_x0 + C_T, y0, y1, c_z0, plat_bot + 0.1))         # rear cross-wall (closes the box)
    # ribbon underpass through rear wall + camera plate connector window
    c = c.cut(box(c_x0 - 1, c_x0 + C_T + 1, CYc - 13.0, CYc + 13.0, c_z0 + C_BOT, plat_bot - 0.8))
    c = c.cut(box(plate_back - 1, plate_front + 1, CYc - CAM_CONN_W / 2, CYc + CAM_CONN_W / 2,
                  c_z0 + C_BOT, CAM_Z0 + CAM_CONN_H))
    # triangular gussets: camera plate <-> platform, on both side walls
    for ya, yb in [(y0, y0 + C_T), (y1 - C_T, y1)]:
        g = (cq.Workplane("XZ").polyline([(plate_back - 14, plat_top), (plate_back + 0.1, plat_top),
                                          (plate_back + 0.1, plate_top - 1)]).close()
             .extrude(-(yb - ya)).translate((0, ya, 0)))
        c = c.union(g)
    # camera standoffs (M2) on plate front
    hx = [CYc - CAM_HOLE_DX / 2, CYc + CAM_HOLE_DX / 2]
    hz = [cam_top - CAM_HOLE_TOP, cam_top - CAM_HOLE_TOP - CAM_HOLE_DZ]
    for y in hx:
        for z in hz:
            c = c.union(cylx(plate_front - 0.1, cam_pcb_back, y, z, 4.6))
            c = c.cut(cylx(plate_back + 0.8, cam_pcb_back + 1, y, z, M2_PILOT))
    # IMU bosses + edge registration rail + header relief slot
    hole_x = imu_x + IMU_HOLES_TOWARD * (IMU_W / 2 - IMU_HOLE_EDGE)
    for y in [CYc - IMU_HOLE_DX / 2, CYc + IMU_HOLE_DX / 2]:
        c = c.union(cyl(hole_x, y, plat_top - 0.1, plat_top + IMU_BOSS_H, 5.0))
        c = c.cut(cyl(hole_x, y, plat_bot + 0.8, plat_top + IMU_BOSS_H + 1, M25_PILOT))
    edge_x = imu_x + IMU_HOLES_TOWARD * (IMU_W / 2 + 0.15)
    rx0, rx1 = (edge_x - 1.6, edge_x) if IMU_HOLES_TOWARD < 0 else (edge_x, edge_x + 1.6)
    c = c.union(box(rx0, rx1, CYc - 7.0, CYc + 7.0, plat_top - 0.1, plat_top + IMU_BOSS_H + 1.2))
    hdr_x = imu_x - IMU_HOLES_TOWARD * (IMU_W / 2 - 2.54)
    c = c.cut(box(hdr_x - 2.2, hdr_x + 2.2, CYc - 11.5, CYc + 11.5, plat_bot - 1, plat_top + 1))
    # M3 heat-set inserts from below
    for x, y in carrier_screws():
        c = c.cut(cyl(x, y, c_z0 - 1, c_z0 + M3_INSERT_DEPTH, M3_INSERT_D))
    # markings: +X arrow on platform, UP on camera plate
    arrow = (cq.Workplane("XY").polyline([(0, -1.2), (6, -1.2), (6, -3), (10, 0), (6, 3), (6, 1.2), (0, 1.2)]).close()
             .extrude(0.6).translate((c_x0 + 2.0, y0 + C_T + 4.5, plat_top - 0.6)))
    c = c.cut(arrow)
    try:
        c = c.cut(cq.Workplane("XY").text("+X", 4.0, 0.6, kind="bold").translate((c_x0 + 15, y0 + C_T + 4.5, plat_top - 0.6)))
        up = (cq.Workplane("YZ").text("UP", 3.5, -0.6, kind="bold")
              .translate((plate_front, CYc, plate_top - 2.8)))
        c = c.cut(up)
    except Exception as e:  # font missing - keep geometry
        print("text skipped:", e)
    # chamfer outer vertical edges lightly
    return c


# ------------------------------------------------------------------ LIDAR CLAMP
def make_clamp():
    t = 3.0
    bx = lp_x0 - LIDAR_WALL - 3.5
    x0, x1 = bx - 4.5, lp_x1 - 0.5
    y0, y1 = lp_y0 - LIDAR_WALL, lp_y1 - 0.3
    c = box(x0, x1, y0, y1, lp_z1, lp_z1 + t)
    c = c.cut(box(lp_x0 + 5.0, lp_x1 - 5.0, lp_y0 + 1.5, lp_y1 - 1.5, lp_z1 - 1, lp_z1 + t + 1))   # cable/connector window
    for y in clamp_boss_y():
        c = c.cut(cyl(bx, y, lp_z1 - 1, lp_z1 + t + 1, M3_CLEAR))
    # stiffening rib on top along the clamp
    return c


# ------------------------------------------------------------------ LID
def make_lid():
    lid = box(0, L, 0, W, H, H + LID_T)
    for x in LUG_X:
        for y in LUG_Y:
            yw = 0 if y < 0 else W
            lid = lid.union(cyl(x, y, H, H + LID_T, LUG_D)).union(box(x - LUG_D / 2, x + LUG_D / 2, min(y, yw), max(y, yw), H, H + LID_T))
            lid = lid.cut(cyl(x, y, H - 1, H + LID_T + 1, M3_CLEAR))
    # locating lip (does NOT touch sensors)
    i0 = WALL + FIT
    lip = box(i0, L - i0, i0, W - i0, H - LID_LIP, H + 0.01).cut(
        box(i0 + 1.6, L - i0 - 1.6, i0 + 1.6, W - i0 - 1.6, H - LID_LIP - 1, H + 1))
    lid = lid.union(lip)
    # intake / vent slots over the Pi + cooler (ribs act as fan guard)
    for i in range(12):
        x0 = 12.0 + i * 6.0
        lid = lid.cut(box(x0, x0 + 3.2, PY0 + 6.0, PY0 + PI_W - 6.0, H - 1, H + LID_T + 1))
    try:
        lid = lid.cut(cq.Workplane("XY").text("GRIMLOCK", 7.0, -0.6, kind="bold")
                      .translate((L - 32.0, W / 2, H + LID_T)))
    except Exception as e:
        print("text skipped:", e)
    return lid


# ------------------------------------------------------------------ FIT TEST COUPON
def make_coupon():
    """Prints in ~25 min: lidar pocket corner+lip, one Pi standoff, IMU boss pair, camera hole pattern."""
    t = 3.0
    w = LID_Y + 2 * LIDAR_FIT + 2 * LIDAR_WALL
    lpk = box(0, LID_X + 2 * LIDAR_FIT + 2 * LIDAR_WALL, 0, w, 0, 8.0)
    lpk = lpk.cut(box(LIDAR_WALL, LIDAR_WALL + LID_X + 2 * LIDAR_FIT, LIDAR_WALL, LIDAR_WALL + LID_Y + 2 * LIDAR_FIT, LIDAR_LIP_T, 10))
    lpk = lpk.cut(box(LIDAR_WALL + LIDAR_LIP, LIDAR_WALL + LID_X + 2 * LIDAR_FIT - LIDAR_LIP,
                      LIDAR_WALL + LIDAR_LIP, LIDAR_WALL + LID_Y + 2 * LIDAR_FIT - LIDAR_LIP, -1, LIDAR_LIP_T + 0.1))
    plate = box(0, 50, w + 2, w + 2 + 32, 0, t)
    # IMU bosses
    for dy in (-IMU_HOLE_DX / 2, IMU_HOLE_DX / 2):
        plate = plate.union(cyl(14 + 0, w + 2 + 16 + dy, t - 0.1, t + IMU_BOSS_H, 5.0)).cut(cyl(14, w + 2 + 16 + dy, -1, t + 5, M25_PILOT))
    # camera hole pattern (M2 pilots in short standoffs)
    for dy in (-CAM_HOLE_DX / 2, CAM_HOLE_DX / 2):
        for dx in (0, CAM_HOLE_DZ):
            plate = plate.union(cyl(30 + dx, w + 2 + 16 + dy, t - 0.1, t + CAM_STANDOFF, 4.6)).cut(cyl(30 + dx, w + 2 + 16 + dy, -1, t + 6, M2_PILOT))
    # Pi standoff + M3 insert test hole
    plate = plate.union(cyl(5, w + 2 + 5, t - 0.1, t + PI_STANDOFF, 6.0)).cut(cyl(5, w + 2 + 5, -1, t + 6, M25_PILOT))
    plate = plate.union(cyl(5, w + 2 + 26, t - 0.1, t + 6, 8.0)).cut(cyl(5, w + 2 + 26, t + 0.5, t + 7, M3_INSERT_D))
    return lpk.union(plate)


# ------------------------------------------------------------------ COMPONENT DUMMIES (for checks / assembly only)
def dummies():
    d = {}
    pi = box(PX0, PX0 + PI_L, PY0, PY0 + PI_W, PI_BOT, PI_TOP)
    pi = pi.union(box(PX0 - 2.2, PX0 + 19.0, PY0 + 2.0, PY0 + PI_W - 2.0, PI_TOP, PI_TOP + 16.0))   # USB/ETH stack
    cx, cy = pi_xy(42.0, 28.0)
    pi = pi.union(box(cx - 30.0, cx + 30.0, cy - 20.0, cy + 20.0, PI_TOP, PI_TOP + COOLER_H))        # cooler envelope
    d["pi5_with_cooler"] = pi
    cam = box(cam_pcb_back, cam_pcb_front, CYc - CAM_W / 2, CYc + CAM_W / 2, CAM_Z0, cam_top)
    cam = cam.union(box(cam_pcb_front, lens_front_x, CYc - CAM_LENS_SQ / 2, CYc + CAM_LENS_SQ / 2,
                        lens_z - CAM_LENS_SQ / 2, lens_z + CAM_LENS_SQ / 2))
    cam = cam.union(box(cam_pcb_back - 2.5, cam_pcb_back, CYc - 10.5, CYc + 10.5, CAM_Z0 + 0.3, CAM_Z0 + 5.8))  # FFC connector
    d["camera_module2"] = cam
    imu_bot = plat_top + IMU_BOSS_H
    d["lsm6dsox"] = box(imu_x - IMU_W / 2, imu_x + IMU_W / 2, CYc - IMU_L / 2, CYc + IMU_L / 2, imu_bot, imu_bot + IMU_T).union(
        box(imu_x - 1.5, imu_x + 1.5, CYc - 1.25, CYc + 1.25, imu_bot + IMU_T, imu_bot + IMU_T + 0.86))
    d["tfmini_s"] = box(lp_x0 + LIDAR_FIT, lp_x1 - LIDAR_FIT, lp_y0 + LIDAR_FIT, lp_y1 - LIDAR_FIT, lp_z0, lp_z1)
    return d


def report():
    lines = [
        f"outer envelope (base + lid): {L:.1f} x {W:.1f} x {H + LID_T:.1f} mm (+ 4 lugs to {W + 2 * (LUG_OFF + LUG_D / 2):.1f} wide)",
        f"external mounting / lid screw pattern (lug centres): {LUG_X[1] - LUG_X[0]:.1f} x {LUG_Y[1] - LUG_Y[0]:.1f} mm, M3",
        f"camera lens axis: X fwd, Y={CYc:.2f}, Z={lens_z:.2f} (from case bottom)",
        f"IMU chip centre (nominal): X={imu_x:.2f}, Y={CYc:.2f}, Z={imu_chip_z:.2f}",
        f"camera PCB front -> IMU chip, along X: {IMU_SEP:.1f} mm (height/side offset 0 by design)",
        f"TFmini-S optical centre (box centre): X={lidar_cx:.2f}, Y={lidar_cy:.2f}; lens face {LIDAR_LIP_T:.1f} mm above case bottom, looking -Z",
        f"TFmini-S relative to IMU chip (body frame X fwd, Y left, Z up): "
        f"dX={lidar_cx - imu_x:+.1f}, dY={lidar_cy - CYc:+.1f}, dZ={LIDAR_LIP_T - imu_chip_z:+.1f} mm",
    ]
    return "\n".join(lines)


if __name__ == "__main__":
    parts = {
        "base": make_base(),
        "sensor_carrier": make_carrier(),
        "lid": make_lid(),
        "lidar_clamp": make_clamp(),
        "fit_test_coupon": make_coupon(),
    }
    for name, p in parts.items():
        cq.exporters.export(p, os.path.join(OUT, f"{name}.stl"), tolerance=0.02, angularTolerance=0.15)
        cq.exporters.export(p, os.path.join(OUT, f"{name}.step"))
    assy = cq.Assembly(name="grimlock_vio_case")
    colors = {"base": (0.25, 0.25, 0.28), "sensor_carrier": (0.9, 0.45, 0.1), "lid": (0.3, 0.3, 0.35),
              "lidar_clamp": (0.9, 0.45, 0.1)}
    for name in ["base", "sensor_carrier", "lid", "lidar_clamp"]:
        assy.add(parts[name], name=name, color=cq.Color(*colors[name]))
    for name, dmy in dummies().items():
        assy.add(dmy, name="REF_" + name, color=cq.Color(0.2, 0.6, 0.2, 0.6))
    assy.save(os.path.join(OUT, "grimlock_vio_case_assembly.step"))
    print(report())
