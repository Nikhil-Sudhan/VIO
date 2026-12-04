"""
Grimlock VIO case v4 - camera + TFmini-S both looking DOWN.
Two printed parts only: BASE (everything mounts to it) + snap-fit LID.
No heat-set inserts: every screw hole is a self-tap pilot.

Frame: X forward, Y left, Z up. Origin = rear-right-bottom outer corner.
Run: python3 vio_case_v4.py  -> ./out/*.stl, *.step
"""
import os
import cadquery as cq

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
os.makedirs(OUT, exist_ok=True)

# ============================================================ PARAMETERS
WALL, FLOOR, LID_T = 2.5, 3.0, 2.5
H = 34.0                 # base wall height
FIT = 0.3

# self-tap pilots (no inserts needed)
M2_PILOT, M25_PILOT, M3_PILOT, M3_CLEAR = 1.7, 2.2, 2.6, 3.4

# --- Raspberry Pi 5 (official drawing)
PI_L, PI_W, PI_T = 85.0, 56.0, 1.6
PI_HOLES = [(3.5, 3.5), (61.5, 3.5), (3.5, 52.5), (61.5, 52.5)]
PI_USBC_X, PI_HDMI0_X, PI_HDMI1_X = 11.2, 25.8, 39.2
PI_STANDOFF = 5.0
PX0, PY0 = 3.0, 3.5
PI_BOT = FLOOR + PI_STANDOFF
PI_TOP = PI_BOT + PI_T
PI_PORT_H = 16.5
COOLER_H = 13.7

# --- sensor island (thickened floor: camera + IMU on one rigid block)
ISLAND_T = 3.0           # extra thickness over FLOOR
ISLAND_RIB = 3.0         # perimeter rib height above island

# --- Camera Module 2, lens DOWN, image top -> +X, FFC at rear
CAM_W, CAM_H, CAM_T = 25.0, 23.86, 1.0      # W along Y, H along X
CAM_HOLE_DY, CAM_HOLE_TOP, CAM_HOLE_DX = 21.0, 2.0, 12.5
CAM_LENS_FROM_TOP, CAM_LENS_H, CAM_LENS_SQ = 9.46, 5.5, 8.5
CAM_PAD = 2.0

# --- LSM6DSOX #4438, long axis along X, beside the camera
IMU_L, IMU_W, IMU_T = 25.4, 17.78, 1.6      # L along X, W along Y
IMU_HOLE_SP, IMU_HOLE_EDGE, IMU_BOSS_H = 20.32, 2.54, 2.0
IMU_HOLES_SIDE = +1      # +1: hole row on the +Y (lidar) side, -1: camera side

# --- TFmini-S, lens DOWN, screwed from below through its two end-ear holes
LDR_X, LDR_Y, LDR_Z = 42.0, 15.0, 16.0
LDR_HOLE_SP = 37.0       # nominal ear-hole spacing  (UNVERIFIED - slots cover 33..41)
LDR_SLOT = 4.0           # +/- slot travel along X
LDR_SCREW_CLEAR = 3.3    # passes ST2.9 / M3 self-tapper
LDR_HEAD_D, LDR_HEAD_CB = 6.2, 1.6
LDR_WIN_X, LDR_WIN_Y = 30.0, 11.5    # lens window (between the ears)
LDR_RIM_H, LDR_RIM_T = 5.0, 1.4

# --- snap-fit lid
SNAP_ARM_L, SNAP_ARM_T, SNAP_ARM_W = 10.0, 1.8, 8.0
SNAP_BARB, SNAP_BARB_H = 0.9, 2.0
LIP_D, LIP_T = 3.0, 1.6

# --- outer lugs: OPTIONAL lid screws (top) + drone mounting (bottom), self-tap M3
LUG_D, LUG_OFF = 9.0, 3.5

# ============================================================ LAYOUT
W = 70.0
in_y0, in_y1 = WALL, W - WALL

# lidar against the +Y wall and front wall
ldr_x1 = None  # set after L
ldr_y1 = in_y1 - FIT
ldr_y0 = ldr_y1 - LDR_Y
# camera against the -Y wall, IMU between camera and lidar
cam_y0 = in_y0 + 2.2
cam_y1 = cam_y0 + CAM_W
cam_cy = (cam_y0 + cam_y1) / 2
imu_y0 = cam_y1 + 1.5
imu_y1 = imu_y0 + IMU_W
imu_cy = (imu_y0 + imu_y1) / 2
assert imu_y1 + 1.0 < ldr_y0 - LDR_RIM_T - FIT, "IMU collides with lidar rim - widen W"

SECTION = LDR_X + 2 * FIT + LDR_RIM_T + 1.0       # front section depth (lidar is the longest part)
GAP_PI = 5.0
L = WALL + PX0 - WALL + PI_L + GAP_PI + SECTION + WALL
L = round(L + 0.49)

ldr_x1 = L - WALL - FIT
ldr_x0 = ldr_x1 - LDR_X
ldr_cx, ldr_cy = (ldr_x0 + ldr_x1) / 2, (ldr_y0 + ldr_y1) / 2

sec_x0 = L - WALL - SECTION
# camera: lens centred on the lidar centre X (keeps the two optical axes side by side)
lens_x = ldr_cx
cam_x1 = lens_x + CAM_LENS_FROM_TOP
cam_x0 = cam_x1 - CAM_H
imu_x = lens_x                                   # IMU chip beside the lens, same X
imu_x0, imu_x1 = imu_x - IMU_L / 2, imu_x + IMU_L / 2

isl_x0, isl_x1 = min(cam_x0, imu_x0) - 2.5, max(cam_x1, imu_x1) + 2.5
isl_y0, isl_y1 = in_y0, imu_y1 + 2.5
isl_top = FLOOR + ISLAND_T

cam_pcb_bot = isl_top + CAM_PAD
cam_pcb_top = cam_pcb_bot + CAM_T
lens_tip_z = cam_pcb_bot - CAM_LENS_H
imu_bot = isl_top + IMU_BOSS_H
imu_chip_z = imu_bot + IMU_T + 0.4

LUG_X = [16.0, L - 16.0]
LUG_Y = [-LUG_OFF, W + LUG_OFF]
SNAP_X = [34.0, L - 40.0]                         # hooks on both long walls
SNAP_FRONT_Y = [cam_cy]                           # one hook on the front wall
snap_zc = H - SNAP_ARM_L + SNAP_BARB_H + 0.2      # catch face height


# ============================================================ HELPERS
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def cyl(x, y, z0, z1, d):
    return cq.Workplane("XY").circle(d / 2).extrude(z1 - z0).translate((x, y, z0))

def slot(cx, cy, z0, z1, length, width):
    return cq.Workplane("XY").slot2D(length + width, width, 0).extrude(z1 - z0).translate((cx, cy, z0))

def pi_xy(xp, yp):
    return PX0 + (PI_L - xp), PY0 + yp


# ============================================================ BASE
def make_base():
    b = box(0, L, 0, W, 0, H).edges("|Z").fillet(2.0).cut(box(WALL, L - WALL, WALL, W - WALL, FLOOR, H + 1))

    # lugs: optional lid screw (top) + mounting (bottom), self-tap pilots
    for x in LUG_X:
        for y in LUG_Y:
            yw = 0 if y < 0 else W
            b = b.union(cyl(x, y, 0, H, LUG_D)).union(box(x - LUG_D / 2, x + LUG_D / 2, min(y, yw), max(y, yw), 0, H))
            b = b.cut(cyl(x, y, H - 8, H + 1, M3_PILOT)).cut(cyl(x, y, -1, 8, M3_PILOT))

    # Pi standoffs + ports
    for xp, yp in PI_HOLES:
        x, y = pi_xy(xp, yp)
        b = b.union(cyl(x, y, FLOOR - 0.1, PI_BOT, 6.0)).cut(cyl(x, y, FLOOR - 2, PI_BOT + 1, M25_PILOT))
    b = b.cut(box(-1, WALL + 1, PY0 + 1.0, PY0 + PI_W - 1.0, PI_TOP - 0.8, PI_TOP + PI_PORT_H + 0.5))
    zc = PI_TOP + 1.6
    for xp, w, h in [(PI_USBC_X, 12.5, 7.5), (PI_HDMI0_X, 11.0, 7.0), (PI_HDMI1_X, 11.0, 7.0)]:
        x, _ = pi_xy(xp, 0)
        b = b.cut(box(x - w / 2, x + w / 2, -1, WALL + 1, zc - h / 2, zc + h / 2))
    # side vents (both long walls), between port height and snap windows
    for i in range(8):
        x0 = 44 + i * 5.5 if False else 20 + i * 6.0
        for y0, y1 in [(-1, WALL + 1), (W - WALL - 1, W + 1)]:
            if any(abs(x0 + 1.5 - sx) < SNAP_ARM_W / 2 + 3 for sx in SNAP_X):
                continue
            b = b.cut(box(x0, x0 + 3.0, y0, y1, 17.0, snap_zc - 3.5))

    # ---------- sensor island (camera + IMU on one thick block)
    b = b.union(box(isl_x0, isl_x1, isl_y0 - 0.01, isl_y1, FLOOR - 0.1, isl_top))
    rib = box(isl_x0, isl_x1, isl_y0, isl_y1, isl_top - 0.1, isl_top + ISLAND_RIB).cut(
        box(isl_x0 + 1.6, isl_x1 - 1.6, isl_y0 + 1.6, isl_y1 - 1.6, isl_top - 1, isl_top + ISLAND_RIB + 1))
    b = b.union(rib)
    # ribbon exit (camera FFC at rear edge) + IMU wire exits
    b = b.cut(box(isl_x0 - 1, isl_x0 + 2, cam_cy - 12, cam_cy + 12, isl_top, isl_top + ISLAND_RIB + 1))
    b = b.cut(box(imu_x - 6, imu_x + 6, isl_y1 - 2, isl_y1 + 1, isl_top, isl_top + ISLAND_RIB + 1))
    b = b.cut(box(imu_x1 - 1, isl_x1 + 1, imu_cy - 4, imu_cy + 4, isl_top, isl_top + ISLAND_RIB + 1))
    b = b.cut(box(isl_x0 - 1, imu_x0 + 1, imu_cy - 4, imu_cy + 4, isl_top, isl_top + ISLAND_RIB + 1))

    # camera: lens bore + FOV flare through island + floor, M2 pads, front locating stop
    b = b.cut(box(lens_x - 5.2, lens_x + 5.2, cam_cy - 5.2, cam_cy + 5.2, lens_tip_z - 0.2, isl_top + 0.5))
    b = b.cut(cq.Workplane("XY", origin=(0, 0, -0.01)).center(lens_x, cam_cy).rect(19.0, 20.0)
              .workplane(offset=lens_tip_z + 0.01).rect(10.4, 10.4).loft(combine=True))
    for x in [cam_x1 - CAM_HOLE_TOP, cam_x1 - CAM_HOLE_TOP - CAM_HOLE_DX]:
        for y in [cam_cy - CAM_HOLE_DY / 2, cam_cy + CAM_HOLE_DY / 2]:
            b = b.union(cyl(x, y, isl_top - 0.1, cam_pcb_bot, 4.4)).cut(cyl(x, y, FLOOR, cam_pcb_bot + 1, M2_PILOT))

    # IMU bosses + header relief slot
    hole_y = imu_cy + IMU_HOLES_SIDE * (IMU_W / 2 - IMU_HOLE_EDGE)
    for x in [imu_x - IMU_HOLE_SP / 2, imu_x + IMU_HOLE_SP / 2]:
        b = b.union(cyl(x, hole_y, isl_top - 0.1, imu_bot, 5.0)).cut(cyl(x, hole_y, FLOOR, imu_bot + 1, M25_PILOT))
    hdr_y = imu_cy - IMU_HOLES_SIDE * (IMU_W / 2 - 2.54)
    b = b.cut(box(imu_x - 11.5, imu_x + 11.5, hdr_y - 2.2, hdr_y + 2.2, FLOOR + 0.8, isl_top + 1))

    # ---------- TFmini-S seat: lens face on floor, window, locating rim, screw slots from below
    b = b.cut(box(ldr_cx - LDR_WIN_X / 2, ldr_cx + LDR_WIN_X / 2, ldr_cy - LDR_WIN_Y / 2, ldr_cy + LDR_WIN_Y / 2, -1, FLOOR + 1))
    rim = box(ldr_x0 - FIT - LDR_RIM_T, ldr_x1 + FIT, ldr_y0 - FIT - LDR_RIM_T, ldr_y1 + FIT, FLOOR - 0.1, FLOOR + LDR_RIM_H).cut(
        box(ldr_x0 - FIT, ldr_x1 + FIT + 1, ldr_y0 - FIT, ldr_y1 + FIT + 1, FLOOR - 1, FLOOR + LDR_RIM_H + 1))
    rim = rim.cut(box(ldr_cx - 8, ldr_cx + 8, ldr_y0 - 5, ldr_y0, FLOOR + 1.5, FLOOR + LDR_RIM_H + 1))   # finger gap
    b = b.union(rim)
    for s in (-1, 1):
        sx = ldr_cx + s * LDR_HOLE_SP / 2
        b = b.cut(slot(sx, ldr_cy, -1, FLOOR + 1, 2 * LDR_SLOT, LDR_SCREW_CLEAR))
        b = b.cut(slot(sx, ldr_cy, -1, LDR_HEAD_CB, 2 * LDR_SLOT, LDR_HEAD_D))

    # ---------- snap windows (through the wall, barb catches the top edge)
    win_h = SNAP_BARB_H + 0.6
    for x in SNAP_X:
        for y0, y1 in [(-1, WALL + 1), (W - WALL - 1, W + 1)]:
            b = b.cut(box(x - SNAP_ARM_W / 2 - 0.4, x + SNAP_ARM_W / 2 + 0.4, y0, y1, snap_zc - win_h, snap_zc))
    for y in SNAP_FRONT_Y:
        b = b.cut(box(L - WALL - 1, L + 1, y - SNAP_ARM_W / 2 - 0.4, y + SNAP_ARM_W / 2 + 0.4, snap_zc - win_h, snap_zc))
    return b


# ============================================================ LID (snap-fit)
def snap_hook(x, y_wall_inner, inward):
    """Cantilever hanging from the lid, barb pointing out toward the wall. inward = +1 if wall is at low Y."""
    t, w = SNAP_ARM_T, SNAP_ARM_W
    if inward > 0:   # wall on the -Y side
        ya, yb = y_wall_inner + 0.2, y_wall_inner + 0.2 + t
        arm = box(x - w / 2, x + w / 2, ya, yb, H - SNAP_ARM_L, H + 0.01)
        barb = (cq.Workplane("YZ").polyline([(ya, snap_zc), (ya - SNAP_BARB, snap_zc),
                                             (ya - SNAP_BARB, snap_zc - SNAP_BARB_H + 0.9), (ya, snap_zc - SNAP_BARB_H)]).close()
                .extrude(w).translate((x - w / 2, 0, 0)))
    else:            # wall on the +Y side
        yb, ya = y_wall_inner - 0.2, y_wall_inner - 0.2 - t
        arm = box(x - w / 2, x + w / 2, ya, yb, H - SNAP_ARM_L, H + 0.01)
        barb = (cq.Workplane("YZ").polyline([(yb, snap_zc), (yb + SNAP_BARB, snap_zc),
                                             (yb + SNAP_BARB, snap_zc - SNAP_BARB_H + 0.9), (yb, snap_zc - SNAP_BARB_H)]).close()
                .extrude(w).translate((x - w / 2, 0, 0)))
    return arm.union(barb)


def snap_hook_front(y):
    t, w = SNAP_ARM_T, SNAP_ARM_W
    xb = L - WALL - 0.2
    xa = xb - t
    arm = box(xa, xb, y - w / 2, y + w / 2, H - SNAP_ARM_L, H + 0.01)
    barb = (cq.Workplane("XZ").polyline([(xb, snap_zc), (xb + SNAP_BARB, snap_zc),
                                         (xb + SNAP_BARB, snap_zc - SNAP_BARB_H + 0.9), (xb, snap_zc - SNAP_BARB_H)]).close()
            .extrude(-w).translate((0, y - w / 2, 0)))
    return arm.union(barb)


def make_lid():
    lid = box(0, L, 0, W, H, H + LID_T).edges("|Z").fillet(2.0)
    for x in LUG_X:
        for y in LUG_Y:
            yw = 0 if y < 0 else W
            lid = lid.union(cyl(x, y, H, H + LID_T, LUG_D)).union(box(x - LUG_D / 2, x + LUG_D / 2, min(y, yw), max(y, yw), H, H + LID_T))
            lid = lid.cut(cyl(x, y, H - 1, H + LID_T + 1, M3_CLEAR))
    # locating lip, interrupted at the hooks
    i0 = WALL + FIT
    lip = box(i0, L - i0, i0, W - i0, H - LIP_D, H + 0.01).cut(box(i0 + LIP_T, L - i0 - LIP_T, i0 + LIP_T, W - i0 - LIP_T, H - LIP_D - 1, H + 1))
    for x in SNAP_X:
        lip = lip.cut(box(x - SNAP_ARM_W / 2 - 1.5, x + SNAP_ARM_W / 2 + 1.5, -1, W + 1, H - LIP_D - 1, H + 1))
    for y in SNAP_FRONT_Y:
        lip = lip.cut(box(L - 10, L + 1, y - SNAP_ARM_W / 2 - 1.5, y + SNAP_ARM_W / 2 + 1.5, H - LIP_D - 1, H + 1))
    lid = lid.union(lip)
    for x in SNAP_X:
        lid = lid.union(snap_hook(x, WALL, +1)).union(snap_hook(x, W - WALL, -1))
    for y in SNAP_FRONT_Y:
        lid = lid.union(snap_hook_front(y))
    # vent slots over Pi / cooler (ribs = fan guard)
    for i in range(12):
        x0 = 10.0 + i * 6.0
        lid = lid.cut(box(x0, x0 + 3.2, PY0 + 6.0, PY0 + PI_W - 6.0, H - 1, H + LID_T + 1))
    try:
        lid = lid.cut(cq.Workplane("XY").text("GRIMLOCK", 6.5, -0.6, kind="bold").translate((L - 28.0, W / 2, H + LID_T)))
    except Exception as e:
        print("text skipped:", e)
    return lid


# ============================================================ FIT COUPON
def make_coupon():
    """~30 min print: TFmini-S seat (window + slots + rim) and one snap hook/window pair."""
    cx0, cy0 = 4.0, 4.0
    w_x = LDR_X + 2 * FIT + 2 * LDR_RIM_T + 8
    w_y = LDR_Y + 2 * FIT + 2 * LDR_RIM_T + 8
    c = box(0, w_x, 0, w_y, 0, FLOOR)
    lx0, ly0 = cx0 + LDR_RIM_T + FIT, cy0 + LDR_RIM_T + FIT
    lcx, lcy = lx0 + LDR_X / 2, ly0 + LDR_Y / 2
    rim = box(lx0 - FIT - LDR_RIM_T, lx0 + LDR_X + FIT + LDR_RIM_T, ly0 - FIT - LDR_RIM_T, ly0 + LDR_Y + FIT + LDR_RIM_T, FLOOR - 0.1, FLOOR + LDR_RIM_H).cut(
        box(lx0 - FIT, lx0 + LDR_X + FIT, ly0 - FIT, ly0 + LDR_Y + FIT, 0, FLOOR + LDR_RIM_H + 1))
    c = c.union(rim)
    c = c.cut(box(lcx - LDR_WIN_X / 2, lcx + LDR_WIN_X / 2, lcy - LDR_WIN_Y / 2, lcy + LDR_WIN_Y / 2, -1, FLOOR + 1))
    for s in (-1, 1):
        sx = lcx + s * LDR_HOLE_SP / 2
        c = c.cut(slot(sx, lcy, -1, FLOOR + 1, 2 * LDR_SLOT, LDR_SCREW_CLEAR)).cut(slot(sx, lcy, -1, LDR_HEAD_CB, 2 * LDR_SLOT, LDR_HEAD_D))
    # snap test: short wall with window + matching hook on a tab
    wall = box(0, 16, w_y + 4, w_y + 4 + WALL, 0, SNAP_ARM_L + 2)
    zc = SNAP_ARM_L - SNAP_ARM_L + SNAP_BARB_H + 0.2 + 2      # relative
    wall = wall.cut(box(8 - SNAP_ARM_W / 2 - 0.4, 8 + SNAP_ARM_W / 2 + 0.4, w_y + 3, w_y + 5 + WALL, zc - SNAP_BARB_H - 0.6, zc))
    base_tab = box(0, 16, w_y + 4 + WALL, w_y + 4 + WALL + 10, 0, 2)
    return c.union(wall).union(base_tab)


def make_coupon_hook():
    """Separate small part: a lid corner with one snap hook (print flat, hook up)."""
    global H
    t = box(0, 16, 0, 14, 0, LID_T)
    arm = box(8 - SNAP_ARM_W / 2, 8 + SNAP_ARM_W / 2, 0.2, 0.2 + SNAP_ARM_T, -SNAP_ARM_L, 0.01)
    zc = -SNAP_ARM_L + SNAP_BARB_H + 0.2
    barb = (cq.Workplane("YZ").polyline([(0.2, zc), (0.2 - SNAP_BARB, zc), (0.2 - SNAP_BARB, zc - SNAP_BARB_H + 0.9), (0.2, zc - SNAP_BARB_H)]).close()
            .extrude(SNAP_ARM_W).translate((8 - SNAP_ARM_W / 2, 0, 0)))
    return t.union(arm).union(barb)


# ============================================================ REFERENCE BLOCKS
def dummies():
    d = {}
    pi = box(PX0, PX0 + PI_L, PY0, PY0 + PI_W, PI_BOT, PI_TOP)
    pi = pi.union(box(PX0 - 2.2, PX0 + 19.0, PY0 + 2.0, PY0 + PI_W - 2.0, PI_TOP, PI_TOP + 16.0))
    cx, cy = pi_xy(42.0, 28.0)
    pi = pi.union(box(cx - 30.0, cx + 30.0, cy - 20.0, cy + 20.0, PI_TOP, PI_TOP + COOLER_H))
    d["pi5_with_cooler"] = pi
    cam = box(cam_x0, cam_x1, cam_y0, cam_y1, cam_pcb_bot, cam_pcb_top)
    cam = cam.union(box(lens_x - CAM_LENS_SQ / 2, lens_x + CAM_LENS_SQ / 2, cam_cy - CAM_LENS_SQ / 2, cam_cy + CAM_LENS_SQ / 2, lens_tip_z, cam_pcb_bot))
    cam = cam.union(box(cam_x0 + 0.3, cam_x0 + 5.8, cam_cy - 10.5, cam_cy + 10.5, cam_pcb_top, cam_pcb_top + 2.5))
    d["camera_module2"] = cam
    d["lsm6dsox"] = box(imu_x0, imu_x1, imu_y0, imu_y1, imu_bot, imu_bot + IMU_T).union(
        box(imu_x - 1.25, imu_x + 1.25, imu_cy - 1.5, imu_cy + 1.5, imu_bot + IMU_T, imu_bot + IMU_T + 0.86))
    d["tfmini_s"] = box(ldr_x0, ldr_x1, ldr_y0, ldr_y1, FLOOR, FLOOR + LDR_Z)
    return d


def report():
    return "\n".join([
        f"outer: {L:.0f} x {W:.0f} x {H + LID_T:.1f} mm (lugs: {W + 2 * (LUG_OFF + LUG_D / 2):.0f} wide)",
        f"mount pattern (lug centres, M3 self-tap from below): {LUG_X[1] - LUG_X[0]:.0f} x {LUG_Y[1] - LUG_Y[0]:.0f} mm",
        f"IMU chip: X={imu_x:.2f} Y={imu_cy:.2f} Z={imu_chip_z:.2f}",
        f"camera lens: X={lens_x:.2f} Y={cam_cy:.2f}, tip Z={lens_tip_z:.2f} (looks -Z)",
        f"TFmini-S: X={ldr_cx:.2f} Y={ldr_cy:.2f}, lens face Z={FLOOR:.2f} (looks -Z)",
        f"camera rel IMU: dX={lens_x - imu_x:+.1f} dY={cam_cy - imu_cy:+.1f} dZ={lens_tip_z - imu_chip_z:+.1f}",
        f"lidar  rel IMU: dX={ldr_cx - imu_x:+.1f} dY={ldr_cy - imu_cy:+.1f} dZ={FLOOR - imu_chip_z:+.1f}",
        f"lidar  rel camera axis: dX={ldr_cx - lens_x:+.1f} dY={ldr_cy - cam_cy:+.1f}",
    ])


if __name__ == "__main__":
    parts = {"base": make_base(), "lid": make_lid(), "fit_coupon_seat": make_coupon(), "fit_coupon_hook": make_coupon_hook()}
    for n, p in parts.items():
        cq.exporters.export(p, os.path.join(OUT, f"{n}.stl"), tolerance=0.02, angularTolerance=0.15)
    for n in ["base", "lid"]:
        cq.exporters.export(parts[n], os.path.join(OUT, f"{n}.step"))
    a = cq.Assembly(name="grimlock_vio_v4")
    a.add(parts["base"], name="base", color=cq.Color(0.3, 0.32, 0.36))
    a.add(parts["lid"], name="lid", color=cq.Color(0.38, 0.4, 0.45))
    for k, v in dummies().items():
        a.add(v, name="REF_" + k, color=cq.Color(0.2, 0.6, 0.2))
    a.export(os.path.join(OUT, "grimlock_vio_v4_assembly.step"))
    print(report())
