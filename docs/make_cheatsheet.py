#!/usr/bin/env python3
"""Build the Scout Mini command cheat sheet (A4 PDF).

Needs reportlab once:      pip install reportlab
Then:                      python docs/make_cheatsheet.py
Writes docs/miniscout_cheatsheet.pdf (or the path given as first argument).

To change the sheet, edit the section(...) calls below: every row is
(what, where, command[, note]). `where` is one of PS, WSL, Robot, RViz or "".
"""
import os
import sys
from xml.sax.saxutils import escape

from reportlab.lib import colors
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.units import mm
from reportlab.platypus import (KeepTogether, Paragraph, SimpleDocTemplate, Spacer, Table,
                                TableStyle)

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "miniscout_cheatsheet.pdf")

ROBOT = "ccps@192.168.2.90"
REPO_WIN = r"C:\Users\User\Documents\git_repositories\Flowmatching_Implementation"
REPO_WSL = "/mnt/c/Users/User/Documents/git_repositories/Flowmatching_Implementation"
REPO_ROBOT = "~/fm_ws/src/Flowmatching_Implementation"
SLAM_CFG = "$HOME/fm_ws/src/Flowmatching_Implementation/config/slam_fast.yaml"

# --------------------------------------------------------------------------- style
INK = colors.HexColor("#1f2933")
MUTED = colors.HexColor("#52606d")
RULE = colors.HexColor("#d9e2ec")
HEAD_BG = colors.HexColor("#243b53")
ZEBRA = colors.HexColor("#f5f7fa")
WHERE = {
    "PS": colors.HexColor("#2f6fb3"),
    "WSL": colors.HexColor("#c2410c"),
    "Robot": colors.HexColor("#2f855a"),
    "RViz": colors.HexColor("#9d174d"),
}

title = ParagraphStyle("t", fontName="Helvetica-Bold", fontSize=17, leading=20, textColor=INK)
sub = ParagraphStyle("s", fontName="Helvetica", fontSize=8.3, leading=11, textColor=MUTED)
h2 = ParagraphStyle("h2", fontName="Helvetica-Bold", fontSize=10.5, leading=13,
                    textColor=colors.white)
what = ParagraphStyle("w", fontName="Helvetica", fontSize=8, leading=10, textColor=INK)
note = ParagraphStyle("n", fontName="Helvetica-Oblique", fontSize=7.3, leading=9, textColor=MUTED)
cmd = ParagraphStyle("c", fontName="Courier", fontSize=7.6, leading=9.4, textColor=INK,
                     wordWrap="CJK")
badge = ParagraphStyle("b", fontName="Helvetica-Bold", fontSize=7, leading=9,
                       textColor=colors.white, alignment=1)

MARGIN = 14 * mm
W = A4[0] - 2 * MARGIN
COLS = [52 * mm, 15 * mm, W - 67 * mm]
PAD = [("TOPPADDING", (0, 0), (-1, -1), 2.6), ("BOTTOMPADDING", (0, 0), (-1, -1), 2.6),
       ("LEFTPADDING", (0, 0), (-1, -1), 4), ("RIGHTPADDING", (0, 0), (-1, -1), 4),
       ("VALIGN", (0, 0), (-1, -1), "MIDDLE")]


def section(name, rows, intro=None):
    """One titled table. rows: (what, where, command[, note])."""
    data = [[Paragraph(escape(name), h2), "", ""]]
    style = PAD + [("SPAN", (0, 0), (-1, 0)), ("BACKGROUND", (0, 0), (-1, 0), HEAD_BG),
                   ("LINEBELOW", (0, 1), (-1, -1), 0.4, RULE)]
    if intro:
        data.append([Paragraph(escape(intro), note), "", ""])
        style.append(("SPAN", (0, 1), (-1, 1)))
    for r in rows:
        left = [Paragraph(escape(r[0]), what)]
        if len(r) > 3:
            left.append(Paragraph(escape(r[3]), note))
        i = len(data)
        data.append([left, Paragraph(r[1], badge) if r[1] else "",
                     Paragraph(escape(r[2]).replace("\n", "<br/>"), cmd)])
        if r[1]:
            style.append(("BACKGROUND", (1, i), (1, i), WHERE[r[1]]))
        if i % 2 == 0:
            style += [("BACKGROUND", (0, i), (0, i), ZEBRA), ("BACKGROUND", (2, i), (2, i), ZEBRA)]
    t = Table(data, colWidths=COLS, repeatRows=1)
    t.setStyle(TableStyle(style))
    return [KeepTogether([t]), Spacer(1, 5 * mm)]  # never split a section across pages


# --------------------------------------------------------------------------- content
story = [
    Paragraph("Scout Mini - Command Cheat Sheet", title),
    Spacer(1, 1.5 * mm),
    Paragraph(f"Robot <b>{ROBOT}</b> &nbsp;|&nbsp; ROS 2 Lyrical &nbsp;|&nbsp; "
              "repo <b>Flowmatching_Implementation</b> (GitHub NobbisCode) &nbsp;|&nbsp; "
              "PC: " + escape(REPO_WIN) + " &nbsp;|&nbsp; robot: " + escape(REPO_ROBOT), sub),
    Spacer(1, 3 * mm),
]

where = [
    [Paragraph("<b>Prompt looks like</b>", what), Paragraph("<b>Tag</b>", what),
     Paragraph("<b>You are on</b>", what)],
    [Paragraph(escape("PS C:\\Users\\User>"), cmd), Paragraph("PS", badge),
     Paragraph("Windows PowerShell on your PC: git, scp from Windows", what)],
    [Paragraph(escape("max_miniscout@DESKTOP-...:~$"), cmd), Paragraph("WSL", badge),
     Paragraph("Ubuntu-26.04 in WSL on your PC: ROS 2, RViz, run the scripts directly over Wi-Fi",
               what)],
    [Paragraph(escape("ccps@scoutmini:~$"), cmd), Paragraph("Robot", badge),
     Paragraph("The robot via SSH: fmlaunch, git pull, long runs. Never run scp here.", what)],
]
wt = Table(where, colWidths=COLS)
wt.setStyle(TableStyle(PAD + [
    ("BACKGROUND", (1, 1), (1, 1), WHERE["PS"]), ("BACKGROUND", (1, 2), (1, 2), WHERE["WSL"]),
    ("BACKGROUND", (1, 3), (1, 3), WHERE["Robot"]),
    ("BOX", (0, 0), (-1, -1), 0.6, RULE), ("LINEBELOW", (0, 0), (-1, -1), 0.4, RULE)]))
story += [wt, Spacer(1, 5 * mm)]

story += section("1  Connect and start", [
    ("Open the ROS Ubuntu", "PS", "wsl -d Ubuntu-26.04", "Not the default Ubuntu-24.04 (no ROS there)"),
    ("Go to the repo on the PC", "WSL", f"cd {REPO_WSL}"),
    ("Log in to the robot", "WSL", f"ssh {ROBOT}", "Also works from PowerShell"),
    ("Update the robot's code", "Robot", f"cd {REPO_ROBOT} && git pull"),
    ("Start robot software (fast SLAM)", "Robot", "fmlaunch",
     "Our alias: scoutlaunch + config/slam_fast.yaml. Keep the terminal open, Ctrl+C stops."),
    ("Start with the lab's default SLAM", "Robot", "scoutlaunch"),
    ("What does an alias run?", "Robot", "type fmlaunch",
     "Prints the full command (defined in ~/.bashrc)"),
    ("Check robot topics reach the PC", "WSL", "ros2 topic list --no-daemon --spin-time 5",
     "Must show /scan, /odom, /map, /tf"),
])

story += section("2  Drive the robot", [
    ("Keyboard control", "WSL", "python3 scripts/scout_control.py",
     "w/s faster/slower, a/d left/right, space stop, q quit"),
    ("Fixed speed for some time", "WSL",
     "python3 scripts/scout_control.py --linear 0.2 --angular 0.3 --duration 3"),
    ("Drive a test path", "WSL",
     "python3 scripts/pure_pursuit.py --test scurve --path-frame map --log logs/scurve.csv",
     "Tests: line, circle, scurve, sharp_right. --path-frame map = SLAM-corrected"),
    ("Wait for paths on /fm_path", "WSL", "python3 scripts/pure_pursuit.py",
     "For flow matching: nav_msgs/Path with frame_id 'map'"),
    ("Tuning options", "", "--v-max 0.2  --lookahead 0.5  --r-min 1.0  --goal-tol 0.1",
     "slower / smoother / slow down earlier in curves / goal tolerance"),
    ("Same on the robot", "Robot",
     f"cd {REPO_ROBOT}\npython3 scripts/pure_pursuit.py --test scurve --path-frame map",
     "Safer for long runs: no Wi-Fi delay"),
    ("Manual command", "WSL",
     'ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.3}}"'),
    ("STOP (send zero velocity)", "WSL", 'ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"'),
], intro="Run from the repo folder in WSL while fmlaunch runs on the robot. Start slowly or "
         "with the wheels lifted. Ctrl+C always stops the robot.")

story += section("3  RViz and FM paths", [
    ("RViz + goal window", "WSL", "telemetry/open_rviz.sh",
     "From the repo folder, not from telemetry/"),
    ("Also the speed plot", "WSL", "telemetry/open_rviz.sh --plot",
     "Keys: r reset, s save to logs/"),
    ("FM paths (model 08), no driving", "Robot", f"cd {REPO_ROBOT} && ./fm_paths.sh",
     "Needs fmlaunch. Options: --k 16, --goal 1.5 0.0, --model FMModell/<dir>"),
    ("Set a goal", "RViz", "Publish Point (key p), click on the map",
     "Popup: Enter = set goal. Click the blue point = delete"),
    ("RViz by hand", "WSL", "QT_QPA_PLATFORM=xcb rviz2 -d telemetry/scout.rviz"),
    ("Lidar points", "RViz", "LaserScan on /scan",
     "Reliability Policy = Best Effort (not /slam_toolbox/scan_visualization)"),
    ("Map empty", "RViz", "Map > Durability Policy = Transient Local"),
    ("Followed path", "RViz", "Add > By topic > /pp_path > Path"),
], intro="Fixed Frame = map. RViz logs go to /tmp/rviz_scout.log.")

story += section("4  Look at ROS data", [
    ("List nodes", "WSL", "ros2 node list"),
    ("Measured speed [m/s]", "WSL", "ros2 topic echo /odom --field twist.twist.linear.x"),
    ("Measured turn rate [rad/s]", "WSL", "ros2 topic echo /odom --field twist.twist.angular.z"),
    ("Commanded speed", "WSL", "ros2 topic echo /cmd_vel"),
    ("Odometry rate (Wi-Fi check)", "WSL", "ros2 topic hz /odom", "~50 Hz, steady = good Wi-Fi"),
    ("Lidar rate", "WSL", "ros2 topic hz /scan --qos-reliability best_effort", "~9 Hz"),
    ("SLAM correction (drift)", "WSL", "ros2 run tf2_ros tf2_echo map odom",
     "Grows while driving = odometry drift"),
    ("Restart the ROS helper", "WSL", "ros2 daemon stop",
     "Lists empty for ~5 s afterwards, that is normal"),
], intro="All of these also work on the robot.")

story += section("5  SLAM settings (config/slam_fast.yaml)", [
    ("Is my config active?", "WSL", "ros2 param get /slam_toolbox minimum_travel_heading",
     "0.05 = fast config, 0.2 = default"),
    ("Min. time between updates", "", "minimum_time_interval: 0.1", "Always required (AND)"),
    ("Min. distance / heading", "", "minimum_travel_distance: 0.05\nminimum_travel_heading: 0.05",
     "0.05 rad = 3 deg"),
    ("Heading counts too", "", "check_min_dist_and_heading_precisely: true",
     "false = only distance counts, turning on the spot triggers nothing"),
    ("Update every 0.1 s, even standing", "", "minimum_travel_distance: 0.0",
     "Only for short tests: SLAM graph grows while standing"),
], intro="Edit on the PC, commit + push, git pull on the robot, restart fmlaunch. "
         "Never edit ~/scout_ws.")

story += section("6  Git workflow: edit on PC, pull on robot", [
    ("What changed?", "PS", "git status"),
    ("Commit and push", "PS", 'git add <files>\ngit commit -m "Describe the change"\ngit push'),
    ("Get changes on the robot", "Robot", "git pull"),
    ("Is something new on GitHub?", "Robot", "git fetch && git log --oneline HEAD..origin/main",
     "git status alone only knows the state of the last fetch"),
    ("Lost a commit (e.g. reset --hard)?", "Robot", "git reflog -5\ngit show --stat HEAD@{1}",
     "Restore one file: git show HEAD@{1}:<file> > ~/<file>"),
], intro="Do not commit on the robot: it has no GitHub login, so the commit cannot be pushed.")

story += section("7  Copy files", [
    ("Recording from robot to PC", "WSL", f"scp -r {ROBOT}:bags/<name> data/", "From the repo folder"),
    ("Log from robot to PC", "WSL", f"scp {ROBOT}:{REPO_ROBOT}/logs/<file>.csv logs/"),
    ("File from robot (Windows)", "PS", f"scp {ROBOT}:~/<file> {REPO_WIN}\\config\\"),
], intro="scp always runs on the PC, never inside the SSH session. Pattern: scp <from> <to>, "
         "robot side written as ccps@192.168.2.90:<path>. Code goes via git, not scp.")

story += section("8  When something goes wrong", [
    ("No module named 'rclpy'", "", "wsl -d Ubuntu-26.04   (or: source /opt/ros/lyrical/setup.bash)",
     "You are on Windows or in Ubuntu-24.04"),
    ("'nobody is subscribed to /cmd_vel'", "", "fmlaunch running? ros2 topic list shows /cmd_vel?"),
    ("Speeds change but robot does not move", "", "Remote control in command/CAN mode, E-stop released"),
    ("scp: Could not resolve hostname c:", "", "You ran scp on the robot. Run it in PowerShell/WSL."),
    ("RViz: Invalid parentWindowHandle", "", "QT_QPA_PLATFORM=xcb rviz2  (open_rviz.sh does this)"),
    ("RViz: extrapolation into the future", "", "Occasional = harmless. Constant = sync PC/robot clocks"),
    ("Waiting for the map -> odom transform", "", "slam_toolbox not running / not reached the PC yet"),
    ("No fresh odometry - holding still", "", "Wi-Fi too slow: run the controller on the robot"),
    ("Lidar and map rotated after turning", "", "Fast SLAM config active? (section 5)"),
])

units = [[Paragraph("<b>Units</b> (ROS uses SI)", what),
          Paragraph("position m &nbsp;|&nbsp; speed m/s &nbsp;|&nbsp; angle rad &nbsp;|&nbsp; "
                    "turn rate rad/s &nbsp;&nbsp;-&nbsp;&nbsp; km/h = m/s &#215; 3.6 &nbsp;|&nbsp; "
                    "degrees = rad &#215; 57.3 &nbsp;|&nbsp; positive angular.z = turn left", what)]]
ut = Table(units, colWidths=[COLS[0], W - COLS[0]])
ut.setStyle(TableStyle(PAD + [("BOX", (0, 0), (-1, -1), 0.6, RULE),
                              ("BACKGROUND", (0, 0), (0, 0), ZEBRA)]))
story.append(ut)


def footer(c, doc):
    c.saveState()
    c.setFont("Helvetica", 7)
    c.setFillColor(MUTED)
    c.drawString(MARGIN, 8 * mm, "Scout Mini cheat sheet - rebuild with: python docs/make_cheatsheet.py")
    c.drawRightString(A4[0] - MARGIN, 8 * mm, f"page {doc.page}")
    c.restoreState()


SimpleDocTemplate(OUT, pagesize=A4, leftMargin=MARGIN, rightMargin=MARGIN, topMargin=12 * mm,
                  bottomMargin=14 * mm, title="Scout Mini - Command Cheat Sheet",
                  author="").build(story, onFirstPage=footer, onLaterPages=footer)
print("wrote", OUT)
