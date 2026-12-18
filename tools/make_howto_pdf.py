#!/usr/bin/env python3
"""Build the how-to-use PDF and the Mission Planner .param file.

usage: python3 tools/make_howto_pdf.py OUTPUT_DIR
Parameter facts come from data/pixhawk-config-20261208.json (audited changes) and
data/pixhawk-ttyAMA2-20261208-before/inspection.json (full FC backup, ArduPilot 4.7.2).
"""
import json, os, sys
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (KeepTogether, PageBreak, Paragraph, SimpleDocTemplate, Spacer,
                                Table, TableStyle, Preformatted)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
out = sys.argv[1]
os.makedirs(out, exist_ok=True)
F = "/usr/share/fonts/truetype/dejavu/"
pdfmetrics.registerFont(TTFont("S", F + "DejaVuSans.ttf"))
pdfmetrics.registerFont(TTFont("SB", F + "DejaVuSans-Bold.ttf"))
pdfmetrics.registerFont(TTFont("M", F + "DejaVuSansMono.ttf"))
pdfmetrics.registerFontFamily("S", normal="S", bold="SB", italic="S", boldItalic="SB")

NAVY, TEAL, GREY, LIGHT = colors.HexColor("#0b2a43"), colors.HexColor("#0a7e8c"), colors.HexColor("#5b6b7a"), colors.HexColor("#eef3f7")
ss = getSampleStyleSheet()
B = ParagraphStyle("B", parent=ss["BodyText"], fontName="S", fontSize=9.5, leading=13.5)
SM = ParagraphStyle("SM", parent=B, fontSize=8.2, leading=10.8)
H1 = ParagraphStyle("H1", parent=B, fontName="SB", fontSize=15, leading=19, textColor=NAVY, spaceBefore=10, spaceAfter=6, keepWithNext=1)
H2 = ParagraphStyle("H2", parent=B, fontName="SB", fontSize=11, leading=14, textColor=TEAL, spaceBefore=8, spaceAfter=3, keepWithNext=1)
TT = ParagraphStyle("TT", parent=B, fontName="SB", fontSize=22, leading=27, textColor=NAVY)
CODE = ParagraphStyle("C", fontName="M", fontSize=8, leading=10.5, backColor=LIGHT, borderPadding=5, leftIndent=4, spaceBefore=3, spaceAfter=7)
WARN = ParagraphStyle("W", parent=B, backColor=colors.HexColor("#fff4e0"), borderColor=colors.HexColor("#e0a030"), borderWidth=0.8, borderPadding=6, spaceBefore=4, spaceAfter=8)
P = lambda t, s=B: Paragraph(t, s)
C = lambda t: Preformatted(t, CODE)


def table(rows, widths, head=True, mono_cols=(0,)):
    data = []
    for i, r in enumerate(rows):
        data.append([Paragraph(f'<font name="{"M" if (j in mono_cols and i) else ("SB" if i == 0 and head else "S")}">{c}</font>', SM if i else ParagraphStyle("h", parent=SM, textColor=colors.white))
                     for j, c in enumerate(r)])
    t = Table(data, colWidths=[w * mm for w in widths], repeatRows=1)
    st = [("VALIGN", (0, 0), (-1, -1), "TOP"), ("GRID", (0, 0), (-1, -1), 0.3, colors.HexColor("#c5d0da")),
          ("TOPPADDING", (0, 0), (-1, -1), 3), ("BOTTOMPADDING", (0, 0), (-1, -1), 3)]
    if head:
        st += [("BACKGROUND", (0, 0), (-1, 0), NAVY)]
    st += [("BACKGROUND", (0, i), (-1, i), LIGHT) for i in range(2, len(rows), 2)]
    t.setStyle(TableStyle(st))
    return t


# ---- facts from the audit + backup ---------------------------------------------------
audit = json.load(open(os.path.join(ROOT, "data/pixhawk-config-20261208.json")))
before = json.load(open(os.path.join(ROOT, "data/pixhawk-ttyAMA2-20261208-before/inspection.json")))["parameters"]
final = {}
for step in audit:
    for c in step["changes"]:
        final[c["name"]] = c["new"]
fmt = lambda v: ("%g" % v)
# SERIAL2_BAUD audit "921" is the ArduPilot code for 921600 baud.
APPLIED = [
    ("SERIAL2_BAUD", "57", "921", "Baud code: 57 = 57600, 921 = 921600. 30 Hz odometry does not fit in 57600. TELEM2 port."),
    ("BRD_SER2_RTSCTS", "2", "0", "CTS/RTS pins are not wired (only TX, RX, GND)."),
    ("VISO_TYPE", "0", "1", "Accept MAVLink external odometry (visual odometry library on). Reboot needed; VISO_* parameters appear after it."),
    ("RNGFND1_TYPE", "0", "10", "Rangefinder data comes from Grimlock over MAVLink (DISTANCE_SENSOR)."),
    ("RNGFND1_MIN", "0.2", "0.2", "metres. Minimum useful range (unchanged value, written for the record)."),
    ("RNGFND1_MAX", "7", "8", "metres. Matches Grimlock's configured maximum range."),
    ("RNGFND1_ORIENT", "25", "25", "25 = pitch 270, looking down. Unchanged."),
    ("VISO_ORIENT", "0", "0", "0 = no rotation. Final value depends on how Grimlock is mounted (see section 5)."),
    ("EK3_SRC2_POSXY", "0", "6", "Source set 2: horizontal position from ExtNav (6)."),
    ("EK3_SRC2_VELXY", "0", "6", "Source set 2: horizontal velocity from ExtNav."),
    ("EK3_SRC2_POSZ", "1", "1", "Source set 2: height from baro (1). Unchanged."),
    ("EK3_SRC2_VELZ", "0", "6", "Source set 2: vertical velocity from ExtNav."),
    ("EK3_SRC2_YAW", "0", "6", "Source set 2: yaw from ExtNav."),
]
for n, _, new, _ in APPLIED:  # keep the table honest against the audit file
    if n in final and n != "SERIAL2_BAUD":
        assert abs(float(new) - final[n]) < 1e-6, (n, new, final[n])

with open(os.path.join(out, "grimlock-applied.param"), "w") as f:
    f.write("# Grimlock - parameters ALREADY applied on the flight controller (2026-12-08).\n"
            "# Mission Planner: CONFIG > Full Parameter List > Load from file > Write Params, then reboot.\n")
    for n, _, new, _ in APPLIED:
        f.write(f"{n},{new}\n")

BASE = ["AHRS_EKF_TYPE", "EK3_ENABLE", "EK3_SRC1_POSXY", "EK3_SRC1_VELXY", "EK3_SRC1_POSZ", "EK3_SRC1_VELZ",
        "EK3_SRC1_YAW", "EK3_SRC_OPTIONS", "EK3_RNG_USE_HGT", "EK3_GPS_CHECK", "SERIAL2_PROTOCOL", "SERIAL3_PROTOCOL",
        "SERIAL3_BAUD", "SERIAL4_PROTOCOL", "GPS_AUTO_SWITCH", "FS_EKF_ACTION", "FS_EKF_THRESH", "FLOW_TYPE"]
MEANING = {"AHRS_EKF_TYPE": "3 = EKF3 in use", "EK3_ENABLE": "EKF3 enabled",
           "EK3_SRC1_POSXY": "3 = GPS", "EK3_SRC1_VELXY": "3 = GPS", "EK3_SRC1_POSZ": "1 = baro",
           "EK3_SRC1_VELZ": "3 = GPS", "EK3_SRC1_YAW": "1 = compass", "EK3_SRC_OPTIONS": "0 = default",
           "EK3_RNG_USE_HGT": "-1 = rangefinder not used for height", "EK3_GPS_CHECK": "31 = default arming checks",
           "SERIAL2_PROTOCOL": "2 = MAVLink 2 (TELEM2)", "SERIAL3_PROTOCOL": "5 = GPS (GPS1 port)",
           "SERIAL3_BAUD": "230 = 230400", "SERIAL4_PROTOCOL": "5 = GPS (GPS2 port)", "GPS_AUTO_SWITCH": "1 = use best",
           "FS_EKF_ACTION": "1 = Land on EKF failsafe", "FS_EKF_THRESH": "variance threshold", "FLOW_TYPE": "0 = no optical flow"}

# ---- document ----------------------------------------------------------------------------
def foot(c, d):
    c.saveState(); c.setFont("S", 7.5); c.setFillColor(GREY)
    c.drawString(18 * mm, 10 * mm, "GRIMLOCK - how to use")
    c.drawRightString(A4[0] - 18 * mm, 10 * mm, f"page {d.page}")
    c.restoreState()

doc = SimpleDocTemplate(os.path.join(out, "Grimlock-How-To-Use.pdf"), pagesize=A4, leftMargin=18 * mm, rightMargin=18 * mm,
                        topMargin=16 * mm, bottomMargin=18 * mm, title="Grimlock - how to use",
                        author="vio-project")
S = []
S += [Spacer(1, 18), P("GRIMLOCK", TT), P("How to use it, and every Mission Planner parameter it needs", ParagraphStyle("st", parent=B, fontSize=12, textColor=TEAL, leading=16)),
      Spacer(1, 8),
      P("This guide covers day-to-day use of Grimlock and the flight-controller parameters to set in Mission Planner.", B),
      Spacer(1, 6),
      P("<b>Status you must know before using this:</b> the link to the flight controller and the parameters in section 3 are set and verified on the bench (2026-12-08, disarmed). "
        "<b>Grimlock does not yet send position/velocity to the flight controller</b>: that sender is not built yet, and EKF source set 1 (GPS) is untouched, so the vehicle behaves exactly as before. "
        "Tracking accuracy was checked on recorded data only, with no independent reference and no flight.", WARN)]

S += [P("1. Connection", H1),
      table([["Item", "Detail"],
             ["FC port", "TELEM2 (SERIAL2), MAVLink 2, 921600 baud, no flow control"],
             ["Power", "<b>Never power Grimlock from the flight controller.</b> Only the serial signal lines and ground connect. Give Grimlock its own supply."]],
            [32, 138], mono_cols=()),
      P("2. Setting parameters in Mission Planner", H1),
      P("1. Connect Mission Planner to the FC (USB, or a telemetry radio). Keep the vehicle <b>disarmed, props off</b>.<br/>"
        "2. <b>CONFIG, Full Parameter List</b>. Type a name in the search box, edit the Value, click <b>Write Params</b>.<br/>"
        "3. Or load all of section 3 at once: <b>Load from file</b> and pick <font name='M'>grimlock-applied.param</font> (delivered with this PDF), then <b>Write Params</b>.<br/>"
        "4. <b>Reboot the FC</b> after SERIAL2_BAUD, VISO_TYPE or RNGFND1_TYPE change: VISO_*, RNGFND1_* parameters only appear after the reboot.<br/>"
        "5. Press <b>Refresh Params</b> and confirm each value. Save the full list first: <b>Save to file</b> (your rollback).", B),
      P("Changing SERIAL2_BAUD drops the Grimlock link until it reconnects at 921600. Mission Planner's own USB connection is unaffected.", SM),
      P("3. Parameters already applied (verified, audited 2026-12-08)", H1),
      P("Old and new values are from the bench audit log, read back from the FC after each write. Rows where old = new were checked, not changed.", B),
      Spacer(1, 4),
      table([["Parameter", "Old", "New", "Why"]] + [[n, o, w, y] for n, o, w, y in APPLIED], [38, 12, 12, 108], mono_cols=(0, 1, 2))]

S += [P("4. Parameters the vehicle already had (do not change)", H1),
      P("From the full 973-parameter backup taken before any change. "
        "EKF source set 1 is still GPS + baro + compass, so GPS flight behaves as before.", B), Spacer(1, 4),
      table([["Parameter", "Value", "Meaning"]] + [[n, fmt(before[n]["value"]), MEANING[n]] for n in BASE if n in before], [48, 22, 100], mono_cols=(0, 1))]

S += [PageBreak(), P("5. Still to set before Grimlock sends position data (not done, not verified)", H1),
      P("These are <b>recommendations from the flight-controller documentation, not yet applied or tested on this FC</b>. "
        "Defaults below are what that documentation lists; confirm each in the Full Parameter List after the reboot (VISO_* only exist once VISO_TYPE = 1).", B), Spacer(1, 4),
      table([["Parameter", "Suggested", "Notes"],
             ["VISO_POS_X / Y / Z", "measure", "Sensor position relative to the FC, metres, body frame (X fwd, Y right, Z down). Currently 0. Measure on the final build."],
             ["VISO_ORIENT", "TBD", "Rotation of the sensor relative to the FC. Depends on how Grimlock is mounted. Must match Grimlock's frame conversion; a wrong value gives a wrong heading/direction."],
             ["VISO_DELAY_MS", "measure", "Delay from measurement to arrival at the FC (default 10). Not measured yet."],
             ["VISO_POS_M_NSE / VISO_VEL_M_NSE", "default", "Position / velocity noise in metres, m/s. Only used if Grimlock does not send covariance."],
             ["VISO_YAW_M_NSE", "default", "Yaw noise (rad)."],
             ["VISO_QUAL_MIN", "0 to start", "Minimum quality (0-100) accepted from Grimlock."],
             ["RNGFND1_POS_X / Y / Z", "measure", "Rangefinder offset from the FC in metres (currently 0). Measure on the final build."],
             ["RCx_OPTION", "90", "Assign an RC switch to <b>EKF Source Set</b>, to switch between set 1 (GPS) and set 2 (ExtNav) in flight. Alternative: MAV_CMD_SET_EKF_SOURCE_SET."],
             ["EK3_SRC_OPTIONS", "0 or 1", "Bit 0 = fuse all velocity sources. Decide when testing ExtNav together with other sources."],
             ["EK3_SRC2_POSZ", "1 or 2", "1 = baro (set). 2 = rangefinder. Rangefinder only works as a height source over flat ground; also check EK3_RNG_USE_HGT."],
             ["EK3_SRC1_*", "unchanged", "Leave on GPS until ExtNav has been verified in a bench log."]],
            [44, 22, 104], mono_cols=(0, 1)),
      Spacer(1, 6),
      P("Source numbers used above: 0 none, 1 baro / compass (POSZ / YAW), 2 rangefinder (POSZ) or GPS (YAW), 3 GPS, 4 optical flow, 5 beacon, 6 <b>ExtNav</b>. Check the tooltip in Mission Planner for your firmware.", SM)]

S += [P("6. Day-to-day use", H1),
      P("A. Check the link to the flight controller (bench, disarmed)", H2),
      C("cd <project folder>\nbench-env/bin/python tools/fc_link_check.py --seconds 10"),
      P("Passes when it reports zero lost frames and the FC echoes the range. Keep at least 20 cm of clear space below the unit. This script sends only heartbeat and distance, never position data, and never arms.", SM),
      P("B. Run the live demo", H2),
      C("cd <project folder>\ntools/start_native_demo.sh        # or the demo icon on the desktop"),
      P("Hold Grimlock still for 8-10 s with the floor in view (status <i>ready</i>), then lift and move slowly. It needs a textured floor and at least 0.2 m of clear space below. "
        "If tracking is lost it restarts automatically and opens a new coordinate frame.", B),
      P("C. Replay a recorded run and render the 3D video", H2),
      P("Recorded runs are replayed and rendered with <font name='M'>tools/demo_video_3d.py</font> from the project folder. Rendering the 1 min 43 s demo takes about 7 minutes. Output goes to <font name='M'>output/demo/</font>.", B),
      P("D. Copy files to your workstation", H2),
      C("scp pluto@<grimlock-address>:<project folder>/output/docs/* ~/Downloads/"),
      P("7. Safety rules", H1),
      P("- Disarmed, props off for every bench step. The scripts refuse to run if the FC is armed.<br/>"
        "- Do not select EKF source set 2 (RC switch or command) until Grimlock really sends odometry and Mission Planner shows the EKF accepting it; otherwise the FC loses its position source.<br/>"
        "- Grimlock has its own power supply. Only the serial signal lines and ground go to TELEM2.<br/>"
        "- Pre-arm messages seen on the bench and not addressed: <i>RC not found</i>, <i>Hardware safety switch</i>, <i>Compass 1 not healthy</i>.<br/>"
        "- Tracking has no independent accuracy measurement yet. Do not rely on it for flight without a tape-measured or reference check.", B),
      ]

doc.build(S, onFirstPage=foot, onLaterPages=foot)
print("wrote", out)
