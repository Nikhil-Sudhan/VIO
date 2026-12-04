"""
Grimlock VIO case v6 - flight version. Camera + TFmini-S look DOWN.
2 printed parts: BASE + snap-fit LID. No lid screws, no lugs.
Strap loops for under-drone mounting, cable clips + ribbon gate, lightened floor/lid.

Frame: X forward, Y left, Z up. Origin = rear-right-bottom outer corner.
"""
import os
import cadquery as cq

# ============================================================ PARAMETERS
WALL, FLOOR, LID_T, FIT = 1.6, 2.0, 1.6, 0.3
M2_PILOT, M25_PILOT = 1.7, 2.2
PETG = 1.27  # g/cm3

# --- Raspberry Pi 5 (official mechanical drawing)
PI_L, PI_W, PI_T = 85.0, 56.0, 1.6
PI_HOLES = [(3.5, 3.5), (61.5, 3.5), (3.5, 52.5), (61.5, 52.5)]
PI_USBC_X, PI_HDMI0_X, PI_HDMI1_X = 11.2, 25.8, 39.2
PI_STANDOFF = 3.5
PX0, PY0 = 2.0, WALL + 0.6
PI_BOT = FLOOR + PI_STANDOFF
PI_TOP = PI_BOT + PI_T
PI_PORT_H = 16.5          # USB/Ethernet stack above PCB
GPIO_JUMPER_H = 16.5      # straight female jumper on the header, above PCB
COOLER_H = 13.7

H = round(PI_TOP + max(PI_PORT_H, GPIO_JUMPER_H) + 2.9, 1)   # base wall height (lid sits on top)

# --- Camera Module 2.1 (official drawing), lens DOWN, FFC edge to the rear
CAM_W, CAM_H, CAM_T = 25.0, 23.862, 1.0
CAM_HOLE_DY = 21.0
CAM_HOLES_FROM_CONN = (23.862 - 2.0, 23.862 - 14.5)
CAM_LENS_FROM_CONN, CAM_LENS_SQ = 9.462, 8.5
CAM_LENS_H = 6.0           # NOT PUBLISHED - measure (module is 9 mm overall)
LENS_RECESS = FLOOR        # lens tips sit at the floor top = 2 mm above the table

# --- Adafruit LSM6DSOX #4438 (25.4 x 17.78; holes 20.32 apart, 2.54 from a long edge - verify side)
IMU_L, IMU_W, IMU_T, IMU_H = 25.4, 17.78, 1.6, 4.6
IMU_HOLE_SP, IMU_HOLE_EDGE, IMU_BOSS_H = 20.32, 2.54, 2.0
IMU_HOLES_SIDE = +1

# --- TFmini-S (Benewake PD-TFmini-S-Datasheet-A01 drawing)
LDR_X, LDR_BODY_X, LDR_Y = 42.0, 33.0, 15.0
LDR_BODY_Z, LDR_Z, LDR_EAR_T = 11.0, 16.0, 5.0
LDR_HOLE_SP, LDR_HOLE_D = 36.0, 2.35
LDR_BARREL_D, LDR_BARREL_SP = (9.4, 10.4), 10.0
LDR_SEAT_Z = LENS_RECESS + (LDR_Z - LDR_BODY_Z)
LDR_WALL_H, LDR_WALL_T = 4.0, 1.2

# --- snap lid
SNAP_ARM_L, SNAP_ARM_T, SNAP_ARM_W = 8.0, 1.5, 7.0
SNAP_BARB, SNAP_BARB_H = 0.8, 2.0
LIP_D, LIP_T = 2.5, 1.2

# --- strap loops (standard 20 mm battery strap)
STRAP_W, STRAP_T = 20.0, 2.2
LOOP_BAR, LOOP_Z = 1.8, (13.0, H - 2.5)

# ============================================================ LAYOUT
in_y0 = WALL
cam_y0 = in_y0 + 0.6
cam_y1 = cam_y0 + CAM_W
cam_cy = (cam_y0 + cam_y1) / 2
imu_y0 = cam_y1 + 1.8
imu_y1 = imu_y0 + IMU_W
imu_cy = (imu_y0 + imu_y1) / 2
ldr_y0 = imu_y1 + 1.0 + LDR_WALL_T + FIT
ldr_y1 = ldr_y0 + LDR_Y
W = round(ldr_y1 + FIT + WALL + 0.45, 0)
assert W >= PY0 + PI_W + 0.5 + WALL

GAP_PI = 3.0
SECTION = LDR_X + 0.6 + 1.0
L = round(PX0 + PI_L + GAP_PI + SECTION + WALL + 0.45, 0)
ldr_x1 = L - WALL - 0.6
ldr_x0 = ldr_x1 - LDR_X
ldr_cx, ldr_cy = (ldr_x0 + ldr_x1) / 2, (ldr_y0 + ldr_y1) / 2

lens_x = ldr_cx
cam_x0 = lens_x - CAM_LENS_FROM_CONN
cam_x1 = cam_x0 + CAM_H
cam_pcb_bot = LENS_RECESS + CAM_LENS_H
cam_pcb_top = cam_pcb_bot + CAM_T
imu_x = lens_x
imu_x0, imu_x1 = imu_x - IMU_L / 2, imu_x + IMU_L / 2
imu_bot = FLOOR + IMU_BOSS_H
imu_chip_z = imu_bot + IMU_T + 0.4

snap_zc = H - SNAP_ARM_L + SNAP_BARB_H + 0.2
SNAP_SIDE_X = [35.0, 62.0]
SNAP_FRONT_Y = [cam_cy]
STRAP_X = [18.0, 92.0]                 # rear, and between USB-C plug and the lidar bore


def pi_xy(xp, yp):
    return PX0 + (PI_L - xp), PY0 + yp

GPIO_X = (pi_xy(57.9, 0)[0], pi_xy(7.1, 0)[0])
GPIO_Y = PY0 + 52.5 - 2.54 - 1.3, PY0 + 52.5 + 1.3


# ============================================================ HELPERS
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def cyl(x, y, z0, z1, d):
    return cq.Workplane("XY").circle(d / 2).extrude(z1 - z0).translate((x, y, z0))

def cylx(x0, x1, y, z, d):
    return cq.Workplane("YZ").circle(d / 2).extrude(x1 - x0).translate((x0, y, z))

def slot(cx, cy, z0, z1, length, width):
    return cq.Workplane("XY").slot2D(length + width, width, 0).extrude(z1 - z0).translate((cx, cy, z0))


def c_clip(x, y, zc, length=5.0, od=7.4, idia=4.6, gap=3.0, open_up=True):
    """Snap-in cable clip: ring along X, slot on top. Wires press in and stay."""
    ring = cylx(x - length / 2, x + length / 2, y, zc, od).cut(cylx(x - length / 2 - 1, x + length / 2 + 1, y, zc, idia))
    ring = ring.cut(box(x - length / 2 - 1, x + length / 2 + 1, y - gap / 2, y + gap / 2, zc, zc + od))
    return ring


# ============================================================ BASE
def make_base():
    b = box(0, L, 0, W, 0, H).edges("|Z").fillet(3.0).cut(box(WALL, L - WALL, WALL, W - WALL, FLOOR, H + 1))

    # Pi standoffs + ports
    for xp, yp in PI_HOLES:
        x, y = pi_xy(xp, yp)
        b = b.union(cyl(x, y, FLOOR - 0.1, PI_BOT, 5.5)).cut(cyl(x, y, 0.6, PI_BOT + 1, M25_PILOT))
    b = b.cut(box(-1, WALL + 1, PY0 + 1.0, PY0 + PI_W - 1.0, PI_TOP - 0.8, PI_TOP + PI_PORT_H + 0.5))
    zc = PI_TOP + 1.6
    for xp, w, h in [(PI_USBC_X, 12.5, 7.5), (PI_HDMI0_X, 11.0, 7.0), (PI_HDMI1_X, 11.0, 7.0)]:
        x, _ = pi_xy(xp, 0)
        b = b.cut(box(x - w / 2, x + w / 2, -1, WALL + 1, zc - h / 2, zc + h / 2))

    # floor lightening + cooling slots under the Pi (between the strap paths)
    for i in range(6):
        y0 = 9.0 + i * 7.0
        b = b.cut(box(32.0, 76.0, y0, y0 + 4.0, -1, FLOOR + 1))
    # side vents (+Y wall, by the cooler)
    for i in range(5):
        x0 = 40.0 + i * 5.0
        if any(abs(x0 + 1.5 - sx) < SNAP_ARM_W / 2 + 2.5 for sx in SNAP_SIDE_X):
            continue
        b = b.cut(box(x0, x0 + 2.5, W - WALL - 1, W + 1, PI_TOP + 2, snap_zc - 4))

    # ---------- camera + IMU frame (rigid ribs, no solid block)
    fx0 = min(cam_x0, imu_x0) - 0.6 - 1.2
    fx1 = max(cam_x1, imu_x1) + 0.6 + 1.2
    rib_h = FLOOR + 4.0
    frame = box(fx0, fx1, WALL - 0.1, imu_y1 + 0.6 + 1.2, FLOOR - 0.1, rib_h).cut(
        box(fx0 + 1.2, fx1 - 1.2, WALL, imu_y1 + 0.6, FLOOR - 1, rib_h + 1))
    frame = frame.union(box(fx0, fx1, cam_y1 + 0.3, cam_y1 + 1.5, FLOOR - 0.1, rib_h))        # cam | IMU rib
    b = b.union(frame)
    b = b.cut(box(fx0 - 1, fx0 + 2, cam_cy - 12, cam_cy + 12, FLOOR + 1.0, rib_h + 1))         # ribbon side
    b = b.cut(box(imu_x - 5, imu_x + 5, imu_y1, imu_y1 + 3, FLOOR + 1.5, rib_h + 1))            # IMU wires
    # camera: lens bore + FOV flare through the floor, M2 pads (lens tip = floor top)
    b = b.cut(box(lens_x - 5.2, lens_x + 5.2, cam_cy - 5.2, cam_cy + 5.2, 0.5, rib_h))
    b = b.cut(cq.Workplane("XY", origin=(0, 0, -0.01)).center(lens_x, cam_cy).rect(14.5, 14.5)
              .workplane(offset=LENS_RECESS + 0.02).rect(10.4, 10.4).loft(combine=True))
    for x in [cam_x0 + h for h in CAM_HOLES_FROM_CONN]:
        for y in [cam_cy - CAM_HOLE_DY / 2, cam_cy + CAM_HOLE_DY / 2]:
            b = b.union(cyl(x, y, FLOOR - 0.1, cam_pcb_bot, 5.0)).cut(cyl(x, y, 0.6, cam_pcb_bot + 1, M2_PILOT))
    # IMU bosses + header pin relief
    hole_y = imu_cy + IMU_HOLES_SIDE * (IMU_W / 2 - IMU_HOLE_EDGE)
    for x in [imu_x - IMU_HOLE_SP / 2, imu_x + IMU_HOLE_SP / 2]:
        b = b.union(cyl(x, hole_y, FLOOR - 0.1, imu_bot, 5.0)).cut(cyl(x, hole_y, 0.6, imu_bot + 1, M25_PILOT))
    hdr_y = imu_cy - IMU_HOLES_SIDE * (IMU_W / 2 - 2.54)
    b = b.cut(box(imu_x - 11.5, imu_x + 11.5, hdr_y - 1.8, hdr_y + 1.8, -1, FLOOR + 1))

    # ---------- TFmini-S cradle (lens down, hollow seat ring, M2 down through the ears)
    bx0, bx1 = ldr_cx - LDR_BODY_X / 2, ldr_cx + LDR_BODY_X / 2
    seat = box(bx0 - FIT - LDR_WALL_T, bx1 + FIT + LDR_WALL_T, ldr_y0 - FIT - LDR_WALL_T, ldr_y1 + FIT, FLOOR - 0.1, LDR_SEAT_Z)
    seat = seat.cut(box(bx0 + 2.5, bx1 - 2.5, ldr_y0 + 1.6, ldr_y1 - 1.6, FLOOR, LDR_SEAT_Z + 1))   # hollow
    b = b.union(seat)
    span = LDR_BARREL_SP + max(LDR_BARREL_D) + 1.2
    b = b.cut(slot(ldr_cx, ldr_cy, -1, FLOOR + 0.1, span - (max(LDR_BARREL_D) + 1.2), max(LDR_BARREL_D) + 1.2))
    walls = box(bx0 - FIT - LDR_WALL_T, bx1 + FIT + LDR_WALL_T, ldr_y0 - FIT, ldr_y1 + FIT, LDR_SEAT_Z - 0.1, LDR_SEAT_Z + LDR_WALL_H).cut(
        box(bx0 - FIT, bx1 + FIT, ldr_y0 - FIT, ldr_y1 + FIT + 1, LDR_SEAT_Z - 1, LDR_SEAT_Z + LDR_WALL_H + 1))
    b = b.union(walls)
    ear_bot = LDR_SEAT_Z + LDR_BODY_Z - LDR_EAR_T
    for sx in (-1, 1):
        x = ldr_cx + sx * LDR_HOLE_SP / 2
        post = cyl(x, ldr_cy, FLOOR - 0.1, ear_bot, 6.0)
        body_end = ldr_cx + sx * (LDR_BODY_X / 2 + FIT)
        post = post.cut(box(min(body_end, ldr_cx), max(body_end, ldr_cx), ldr_y0 - 5, ldr_y1 + 5, LDR_SEAT_Z - 0.01, ear_bot + 1))
        b = b.union(post).cut(cyl(x, ldr_cy, 0.6, ear_bot + 1, M2_PILOT))

    # ---------- cable management
    # 1) ribbon gate: camera FFC passes through a 22 x 1.4 slot just behind the camera -> can't flap or pull
    gx = (PX0 + PI_L + fx0) / 2
    gate_z0 = PI_TOP + 0.6
    gate = box(gx - 1.0, gx + 1.0, cam_cy - 13.5, cam_cy + 13.5, FLOOR - 0.1, gate_z0 + 1.4 + 1.6).cut(
        box(gx - 2, gx + 2, cam_cy - 11.0, cam_cy + 11.0, gate_z0, gate_z0 + 1.4))
    gate = gate.cut(box(gx - 2, gx + 2, cam_cy - 11.0, cam_cy + 11.0, FLOOR, gate_z0 - 1.6))   # open below the lower bar
    b = b.union(gate)
    # 2) sensor clip: collects TFmini-S + IMU leads between IMU and lidar
    cz = 11.0
    b = b.union(box(gx - 2.5, gx + 2.5, ldr_y0 - 3.5, ldr_y0 + 0.5, FLOOR - 0.1, cz - 2.0)).union(c_clip(gx, ldr_y0 - 1.5, cz))
    # 3) wall clip on the +Y wall just before the GPIO header
    wx, wz = GPIO_X[1] + 6.0, PI_TOP + 8.0
    wy = W - WALL - 3.4
    b = b.union(box(wx - 2.5, wx + 2.5, wy, W - WALL + 0.1, wz - 4.5, wz - 2.0)).union(c_clip(wx, wy, wz))
    # 4) external USB-C power lead hook (rear of the USB-C port, on the -Y wall)
    hx = pi_xy(PI_HDMI1_X, 0)[0] - 9.0
    hook = box(hx - 3, hx + 3, -4.6, 0.1, zc - 4.5, zc - 2.5).union(box(hx - 3, hx + 3, -4.6, -3.0, zc - 4.5, zc + 2.5))
    b = b.union(hook)

    # ---------- strap loops (both long sides, 2 positions)
    for sx in STRAP_X:
        x0, x1 = sx - STRAP_W / 2 - 0.3, sx + STRAP_W / 2 + 0.3
        for side in (-1, 1):
            if side < 0:
                yo0, yo1 = -(STRAP_T + LOOP_BAR), 0.1
                bar = box(x0 - 2, x1 + 2, yo0, yo0 + LOOP_BAR, *LOOP_Z)
                posts = box(x0 - 2, x0, yo0, yo1, *LOOP_Z).union(box(x1, x1 + 2, yo0, yo1, *LOOP_Z))
            else:
                yo0, yo1 = W - 0.1, W + STRAP_T + LOOP_BAR
                bar = box(x0 - 2, x1 + 2, yo1 - LOOP_BAR, yo1, *LOOP_Z)
                posts = box(x0 - 2, x0, yo0, yo1, *LOOP_Z).union(box(x1, x1 + 2, yo0, yo1, *LOOP_Z))
            b = b.union(bar).union(posts)
        # shallow strap groove across the bottom keeps the strap from sliding
        b = b.cut(box(x0, x1, -5, W + 5, -1, 0.6))

    # ---------- snap windows
    win_h = SNAP_BARB_H + 0.6
    for x in SNAP_SIDE_X:
        for y0, y1 in [(-1, WALL + 1), (W - WALL - 1, W + 1)]:
            b = b.cut(box(x - SNAP_ARM_W / 2 - 0.4, x + SNAP_ARM_W / 2 + 0.4, y0, y1, snap_zc - win_h, snap_zc))
    for y in SNAP_FRONT_Y:
        b = b.cut(box(L - WALL - 1, L + 1, y - SNAP_ARM_W / 2 - 0.4, y + SNAP_ARM_W / 2 + 0.4, snap_zc - win_h, snap_zc))
    return b


# ============================================================ LID
def _barb_y(x, y_face, outward):
    t = SNAP_BARB
    pts = [(y_face, snap_zc), (y_face + outward * t, snap_zc), (y_face + outward * t, snap_zc - SNAP_BARB_H + 0.8), (y_face, snap_zc - SNAP_BARB_H)]
    return cq.Workplane("YZ").polyline(pts).close().extrude(SNAP_ARM_W).translate((x - SNAP_ARM_W / 2, 0, 0))


def make_lid():
    lid = box(0, L, 0, W, H, H + LID_T).edges("|Z").fillet(3.0)
    i0 = WALL + FIT
    lip = box(i0, L - i0, i0, W - i0, H - LIP_D, H + 0.01).cut(box(i0 + LIP_T, L - i0 - LIP_T, i0 + LIP_T, W - i0 - LIP_T, H - LIP_D - 1, H + 1))
    for x in SNAP_SIDE_X:
        lip = lip.cut(box(x - SNAP_ARM_W / 2 - 1.5, x + SNAP_ARM_W / 2 + 1.5, -1, W + 1, H - LIP_D - 1, H + 1))
    for y in SNAP_FRONT_Y:
        lip = lip.cut(box(L - 8, L + 1, y - SNAP_ARM_W / 2 - 1.5, y + SNAP_ARM_W / 2 + 1.5, H - LIP_D - 1, H + 1))
    lid = lid.union(lip)
    w2 = SNAP_ARM_W / 2
    for x in SNAP_SIDE_X:
        ya = WALL + 0.2
        lid = lid.union(box(x - w2, x + w2, ya, ya + SNAP_ARM_T, H - SNAP_ARM_L, H + 0.01)).union(_barb_y(x, ya, -1))
        yb = W - WALL - 0.2
        lid = lid.union(box(x - w2, x + w2, yb - SNAP_ARM_T, yb, H - SNAP_ARM_L, H + 0.01)).union(_barb_y(x, yb, +1))
    for y in SNAP_FRONT_Y:
        xb = L - WALL - 0.2
        lid = lid.union(box(xb - SNAP_ARM_T, xb, y - w2, y + w2, H - SNAP_ARM_L, H + 0.01))
        barb = (cq.Workplane("XZ").polyline([(xb, snap_zc), (xb + SNAP_BARB, snap_zc), (xb + SNAP_BARB, snap_zc - SNAP_BARB_H + 0.8), (xb, snap_zc - SNAP_BARB_H)]).close()
                .extrude(-SNAP_ARM_W).translate((0, y - w2, 0)))
        lid = lid.union(barb)
    # vents over Pi / cooler (ribs double as fan guard)
    for i in range(13):
        x0 = 8.0 + i * 6.0
        lid = lid.cut(box(x0, x0 + 3.2, PY0 + 5.0, PY0 + PI_W - 5.0, H - 1, H + LID_T + 1))
    # lightening slots over the sensor bay
    for i in range(3):
        x0 = L - 40.0 + i * 9.0
        lid = lid.cut(box(x0, x0 + 4.0, 12.0, W - 12.0, H - 1, H + LID_T + 1))
    return lid


# ============================================================ REFERENCE BLOCKS
def dummies():
    d = {}
    pi = box(PX0, PX0 + PI_L, PY0, PY0 + PI_W, PI_BOT, PI_TOP)
    pi = pi.union(box(PX0 - 2.2, PX0 + 19.0, PY0 + 2.0, PY0 + PI_W - 2.0, PI_TOP, PI_TOP + 16.0))
    cx, cy = pi_xy(42.0, 28.0)
    pi = pi.union(box(cx - 30.0, cx + 30.0, cy - 20.0, cy + 20.0, PI_TOP, PI_TOP + COOLER_H))
    pi = pi.union(box(GPIO_X[0], GPIO_X[1], GPIO_Y[0], GPIO_Y[1], PI_TOP, PI_TOP + GPIO_JUMPER_H))   # jumpers on the header
    d["pi5_with_cooler"] = pi
    cam = box(cam_x0, cam_x1, cam_y0, cam_y1, cam_pcb_bot, cam_pcb_top)
    cam = cam.union(box(lens_x - CAM_LENS_SQ / 2, lens_x + CAM_LENS_SQ / 2, cam_cy - CAM_LENS_SQ / 2, cam_cy + CAM_LENS_SQ / 2, LENS_RECESS, cam_pcb_bot))
    cam = cam.union(box(cam_x0 + 0.3, cam_x0 + 5.8, cam_cy - 10.5, cam_cy + 10.5, cam_pcb_top, cam_pcb_top + 2.5))
    d["camera_module2"] = cam
    d["lsm6dsox"] = box(imu_x0, imu_x1, imu_y0, imu_y1, imu_bot, imu_bot + IMU_T).union(
        box(imu_x - 1.25, imu_x + 1.25, imu_cy - 1.5, imu_cy + 1.5, imu_bot + IMU_T, imu_bot + IMU_T + 0.86))
    s = LDR_SEAT_Z
    bx0, bx1 = ldr_cx - LDR_BODY_X / 2, ldr_cx + LDR_BODY_X / 2
    t = box(bx0, bx1, ldr_y0, ldr_y1, s, s + LDR_BODY_Z)
    t = t.union(box(ldr_x0, ldr_x1, ldr_y0 + 2, ldr_y1 - 2, s + LDR_BODY_Z - LDR_EAR_T, s + LDR_BODY_Z))
    for sx in (-1, 1):
        t = t.cut(cyl(ldr_cx + sx * LDR_HOLE_SP / 2, ldr_cy, 0, 40, LDR_HOLE_D))
    for sx, dd in zip((-1, 1), LDR_BARREL_D):
        t = t.union(cyl(ldr_cx + sx * LDR_BARREL_SP / 2, ldr_cy, s - (LDR_Z - LDR_BODY_Z), s + 0.1, dd))
    t = t.union(box(ldr_cx - 3.5, ldr_cx + 3.5, ldr_y0 - 4.0, ldr_y0 + 0.1, s + LDR_BODY_Z - 4.5, s + LDR_BODY_Z))
    d["tfmini_s"] = t
    return d


def report():
    return "\n".join([
        f"outer: {L:.0f} x {W:.0f} x {H + LID_T:.1f} mm  (strap loops add {STRAP_T + LOOP_BAR:.1f} mm per side at 2 spots)",
        f"IMU chip: X={imu_x:.2f} Y={imu_cy:.2f} Z={imu_chip_z:.2f}",
        f"camera lens: X={lens_x:.2f} Y={cam_cy:.2f}, tip Z={LENS_RECESS:.2f}",
        f"TFmini-S: X={ldr_cx:.2f} Y={ldr_cy:.2f}, lens tips Z={LENS_RECESS:.2f}",
        f"camera rel IMU: dX={lens_x - imu_x:+.1f} dY={cam_cy - imu_cy:+.1f} dZ={LENS_RECESS - imu_chip_z:+.1f}",
        f"lidar  rel IMU: dX={ldr_cx - imu_x:+.1f} dY={ldr_cy - imu_cy:+.1f} dZ={LENS_RECESS - imu_chip_z:+.1f}",
    ])
