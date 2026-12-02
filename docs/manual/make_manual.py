#!/usr/bin/env python3
"""Builds docs/TEAM_MANUAL.pdf (repo root): how to test, record, plot and tune, for every team member.
Edit the text here, then:   python3 docs/manual/make_manual.py        (needs python3-reportlab)"""
import os

from reportlab.lib import colors
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.units import mm
from reportlab.platypus import Flowable, KeepTogether, PageBreak, Paragraph, Preformatted, SimpleDocTemplate, Spacer, Table, TableStyle

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
OUT = os.path.join(ROOT, "docs/TEAM_MANUAL.pdf")
WIDTH = A4[0] - 30 * mm

INK, GREY, LINE = colors.HexColor("#1b1f24"), colors.HexColor("#5b6570"), colors.HexColor("#c4ccd4")
BLUE, GREEN, ORANGE, PURPLE, RED, SLATE = [colors.HexColor(c) for c in ("#dbeafe", "#dcfce7", "#ffedd5", "#f3e8ff", "#fee2e2", "#eef2f6")]

H1 = ParagraphStyle("h1", fontName="Helvetica-Bold", fontSize=15, leading=19, textColor=INK, spaceAfter=5)
H2 = ParagraphStyle("h2", fontName="Helvetica-Bold", fontSize=11, leading=14, textColor=INK, spaceBefore=7, spaceAfter=3)
P = ParagraphStyle("p", fontName="Helvetica", fontSize=9, leading=12.2, textColor=INK, spaceAfter=3)
SMALL = ParagraphStyle("s", parent=P, fontSize=8, leading=10.2, spaceAfter=0)
SMALLB = ParagraphStyle("sb", parent=SMALL, fontName="Helvetica-Bold")
CODE = ParagraphStyle("c", fontName="Courier", fontSize=7.8, leading=10, textColor=INK)


def p(text, style=P):
    return Paragraph(text, style)


def code(text):
    t = Table([[Preformatted(text.strip("\n"), CODE)]], colWidths=[WIDTH])
    t.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), SLATE), ("BOX", (0, 0), (-1, -1), 0.5, LINE),
                           ("LEFTPADDING", (0, 0), (-1, -1), 6), ("TOPPADDING", (0, 0), (-1, -1), 4), ("BOTTOMPADDING", (0, 0), (-1, -1), 5)]))
    return KeepTogether([t, Spacer(1, 4)])


def table(rows, widths, head=True):
    data = [[p(str(c), SMALLB if head and r == 0 else SMALL) for c in row] for r, row in enumerate(rows)]
    t = Table(data, colWidths=[w * WIDTH for w in widths], repeatRows=1 if head else 0)
    style = [("GRID", (0, 0), (-1, -1), 0.4, LINE), ("VALIGN", (0, 0), (-1, -1), "TOP"), ("TOPPADDING", (0, 0), (-1, -1), 2.5),
             ("BOTTOMPADDING", (0, 0), (-1, -1), 3.5)]
    if head:
        style.append(("BACKGROUND", (0, 0), (-1, 0), SLATE))
    t.setStyle(TableStyle(style))
    return KeepTogether([t, Spacer(1, 5)]) if len(rows) < 14 else t


class Diagram(Flowable):
    """Boxes and arrows. nodes: {id: (x, y, w, h, title, [lines], colour)} with x, w as fractions of the page width and y, h in points
    from the TOP of the diagram. edges: (from, to, label) drawn between the nearest sides."""

    def __init__(self, height, nodes, edges):
        Flowable.__init__(self)
        self.height, self.width, self.nodes, self.edges = height, WIDTH, nodes, edges

    def _box(self, k):
        x, y, w, h = self.nodes[k][:4]
        return x * WIDTH, self.height - y - h, w * WIDTH, h

    def draw(self):
        c = self.canv
        for a, b, label in self.edges:
            ax, ay, aw, ah = self._box(a)
            bx, by, bw, bh = self._box(b)
            if by + bh <= ay:                       # b below a
                start, end = (ax + aw / 2, ay), (bx + bw / 2, by + bh)
                if abs(start[0] - end[0]) < max(aw, bw) / 2:
                    mid = max(ax, bx) + (min(ax + aw, bx + bw) - max(ax, bx)) / 2
                    start, end = (mid, ay), (mid, by + bh)
            elif ay + ah <= by:                     # b above a
                start, end = (ax + aw / 2, ay + ah), (bx + bw / 2, by)
            elif bx >= ax + aw:                     # b to the right
                start, end = (ax + aw, ay + ah / 2), (bx, by + bh / 2)
            else:
                start, end = (ax, ay + ah / 2), (bx + bw, by + bh / 2)
            c.setStrokeColor(GREY)
            c.setFillColor(GREY)
            c.setLineWidth(0.9)
            c.line(start[0], start[1], end[0], end[1])
            dx, dy = end[0] - start[0], end[1] - start[1]
            n = max((dx * dx + dy * dy) ** 0.5, 1e-6)
            ux, uy = dx / n, dy / n
            path = c.beginPath()
            path.moveTo(end[0], end[1])
            path.lineTo(end[0] - 6 * ux + 2.6 * uy, end[1] - 6 * uy - 2.6 * ux)
            path.lineTo(end[0] - 6 * ux - 2.6 * uy, end[1] - 6 * uy + 2.6 * ux)
            path.close()
            c.drawPath(path, stroke=0, fill=1)
            if label:
                mx, my = (start[0] + end[0]) / 2, (start[1] + end[1]) / 2
                c.setFont("Courier", 6.4)
                lw = c.stringWidth(label, "Courier", 6.4)
                if abs(dx) < 2:                     # vertical arrow: label beside it
                    tx, ty = mx + 5, my - 2
                    if tx + lw > WIDTH:
                        tx = mx - 5 - lw
                else:
                    tx, ty = mx - lw / 2, my + 3.5
                c.setFillColor(colors.white)
                c.rect(tx - 1, ty - 1.8, lw + 2, 8, stroke=0, fill=1)
                c.setFillColor(colors.HexColor("#1d4ed8"))
                c.drawString(tx, ty, label)
        for k, node in self.nodes.items():
            x, y, w, h = self._box(k)
            title, lines, fill = node[4], node[5], node[6]
            c.setFillColor(fill)
            c.setStrokeColor(GREY)
            c.setLineWidth(0.6)
            c.roundRect(x, y, w, h, 4, stroke=1, fill=1)
            total = 10 + 8.6 * len(lines)
            top = y + h / 2 + total / 2 - 8
            c.setFillColor(INK)
            c.setFont("Helvetica-Bold", 8.4)
            c.drawCentredString(x + w / 2, top, title)
            c.setFont("Helvetica", 7.1)
            for i, line in enumerate(lines):
                c.drawCentredString(x + w / 2, top - 10 - 8.6 * i, line)


def chain(steps, labels=None, box=0.5, h=34, gap=17):
    """A vertical flow with the explanation (why) beside each box. steps: (title, [lines], colour, why)."""
    nodes, edges, y = {}, [], 0
    for i, (title, lines, colour, why) in enumerate(steps):
        reason = wrap(why, int(112 * (1.0 - box - 0.04))) if why else []
        height = max(h, 20 + 8.8 * len(lines), 20 + 8.8 * len(reason))
        nodes["n%d" % i] = (0.0, y, box, height, title, lines, colour)
        if why:
            nodes["w%d" % i] = (box + 0.04, y, 1.0 - box - 0.04, height, "why", reason, colors.white)
        if i:
            edges.append(("n%d" % (i - 1), "n%d" % i, (labels or [""] * len(steps))[i - 1]))
        y += height + gap
    return Diagram(y - gap + 2, nodes, edges)


def wrap(text, n):
    out, line = [], ""
    for word in text.split():
        if len(line) + len(word) + 1 > n and line:
            out.append(line)
            line = word
        else:
            line = (line + " " + word).strip()
    return out + [line]


def footer(canvas, doc):
    canvas.saveState()
    canvas.setFont("Helvetica", 7.5)
    canvas.setFillColor(GREY)
    canvas.drawString(15 * mm, 9 * mm, "ARIITK Drona Aviation - team manual")
    canvas.drawRightString(A4[0] - 15 * mm, 9 * mm, "page %d" % doc.page)
    canvas.restoreState()


def story():
    s = []
    add = s.append
    # ------------------------------------------------------------------ 1
    add(p("Team manual: test, record, plot, tune", H1))
    add(p("We fly up to 4 small Pluto drones indoors. Each drone must know <b>where it is</b>; a controller on our laptop then steers it. "
          "This manual says what to type, what happens and why. Everything runs from the repository folder and inside Docker."))
    add(p("The big picture", H2))
    add(Diagram(168, {
        "pos": (0.00, 0, 0.30, 46, "Where is the drone?", ["mocap (lab), or", "roof camera + ArUco + EKF"], BLUE),
        "odom": (0.37, 0, 0.26, 46, "/droneK/odom", ["position, velocity,", "orientation"], SLATE),
        "high": (0.70, 0, 0.30, 46, "High level controller", ["where it should be:", "take-off, formation, wave"], GREEN),
        "low": (0.70, 72, 0.30, 46, "Low level controller", ["position error ->", "stick commands, 50 Hz"], GREEN),
        "mag": (0.37, 72, 0.26, 46, "magisros", ["one per drone,", "WiFi link (MSP)"], ORANGE),
        "fc": (0.00, 72, 0.30, 46, "Drone flight controller", ["holds tilt and height,", "drives the motors"], ORANGE),
        "rec": (0.20, 132, 0.60, 34, "Every test is recorded by itself", ["afterwards: ./docker/scripts/analyze.sh draws the graphs"], PURPLE),
    }, [("pos", "odom", ""), ("odom", "high", ""), ("high", "low", "set point"), ("low", "mag", "rpty"), ("mag", "fc", "sticks")]))
    add(p("The experiments", H2))
    add(table([["Experiment", "Position from", "Flies?", "Use it to"],
               ["<b>gazebo_camera</b>", "simulated camera + EKF", "simulation", "try code safely, with no hardware"],
               ["<b>real_mocap</b>", "lab mocap (QTM)", "yes", "tune the controller: the position is trustworthy"],
               ["<b>real_camera</b>", "roof camera + EKF", "yes", "the competition setup (one camera)"],
               ["<b>vision_test</b>", "camera + EKF, compared with mocap", "<b>no</b>", "measure and tune how accurate the camera position is"],
               ["<b>real_mocap_camera</b>", "camera + EKF (mocap only watches)", "yes", "check a camera flight against the mocap (section 8)"]],
              [0.19, 0.27, 0.11, 0.43]))
    add(p("<b>Drone number K</b> is the same everywhere: ArUco marker K on the drone = <font face='Courier'>aruco_id: K</font> in drones.yaml = "
          "QTM body <font face='Courier'>droneK</font> = ROS name <font face='Courier'>/droneK</font>. If one of these differs, a drone gets "
          "another drone's data."))
    add(p("Good order to learn: gazebo_camera, then vision_test, then real_mocap, then real_camera."))
    add(PageBreak())
    # ------------------------------------------------------------------ 2
    add(p("1. Set up and the way every test starts", H1))
    add(p("Once per laptop (and <font face='Courier'>make build</font> again after every git pull):"))
    add(code("""
sudo apt install tmux          # the scripts use tmux windows
make docker                    # build the Docker image (once)
make build                     # build the code
"""))
    add(p("Every experiment uses the same three terminals", H2))
    add(chain([
        ("Terminal 1:  ./docker/scripts/swarm_up.sh <experiment> <drones>", ["starts each step in its own pane;", "bottom bar goes green: READY"], BLUE,
         "A step starts only when the one before really delivers its topics, so you see at once which part fails. The recording starts here too."),
        ("Terminal 2:  ./docker/scripts/swarm_controller.sh", ["controller + status screen", "(vision_test: ./docker/scripts/vision_compare.sh)"], GREEN,
         "Started separately, so you can restart the controller after changing a value without restarting the camera or the drones."),
        ("Terminal 3:  ./docker/scripts/swarm_commands.sh", ["one pane per command:", "type the value, press Enter"], ORANGE,
         "No long ROS commands to type while flying. Enter sends immediately, also to real drones."),
        ("Stop, then analyse", ["./docker/scripts/swarm_controller.sh stop", "./docker/scripts/swarm_up.sh stop    ./docker/scripts/analyze.sh ..."], PURPLE,
         "swarm_up.sh stop closes the recording cleanly. Closing a terminal window stops nothing."),
    ], box=0.52, h=40))
    add(p("Choosing drones and options", H2))
    add(table([["You type", "Meaning"],
               ["<font face='Courier'>1,3</font>  or  <font face='Courier'>1 3</font>", "the drones of THIS test (1 to 4). Their IP comes from drones.yaml; the others are left alone"],
               ["<font face='Courier'>RUN_NAME=hover_1</font>", "name of the test folder, so you find it later"],
               ["<font face='Courier'>ROS_DOMAIN_ID=37</font>", "your own ROS network number (default 21). Use one number per person"],
               ["<font face='Courier'>BAG_IMAGES=debug</font>", "also record the picture with the markers (<font face='Courier'>all</font> = every picture; default none)"],
               ["<font face='Courier'>GUI=false</font>", "Gazebo without a window. Gazebo takes any drone numbers, like the real tests (4, or 1,3)"]], [0.30, 0.70]))
    add(p("<b>Why the domain number matters:</b> two computers on the same WiFi with the same number see each other. Two simulations then break "
          "each other, and on real drones one person's ARM or KILL can reach the other's controller. swarm_up.sh refuses to start if the number is "
          "already in use, but it only checks at start."))
    add(PageBreak())
    # ------------------------------------------------------------------ checks of single parts
    add(p("2. Check each part alone, before a test", H1))
    add(p("Test one part at a time, so that when something fails you already know where. None of these needs <font face='Courier'>make use</font> "
          "or an experiment. Run them from the repository folder in a normal terminal (not inside make dev). <b>Propellers off.</b> "
          "<font face='Courier'>Ctrl-C</font> ends a live check."))
    add(p("Order on a lab day", H2))
    add(Diagram(42, {
        "a": (0.000, 0, 0.215, 38, "1. Drones", ["make drones_check"], ORANGE),
        "b": (0.262, 0, 0.215, 38, "2. Mocap", ["make mocap_check"], ORANGE),
        "c": (0.524, 0, 0.215, 38, "3. Camera", ["make cam_check"], BLUE),
        "d": (0.785, 0, 0.215, 38, "4. Everything", ["make doctor"], GREEN),
    }, [("a", "b", ""), ("b", "c", ""), ("c", "d", "")]))
    add(p("Use only what your experiment needs: a camera test has no mocap step, and a mocap flight has no camera step."))
    add(table([["Command", "What it checks (and starts)", "Good looks like", "If not"],
        ["<b>make drones_check</b>", "is every <b>enabled</b> drone of drones.yaml reachable on its WiFi address (port 23); IDS= does not narrow it. Starts nothing",
         "every line OK", "UNREACHABLE: drone off, wrong WiFi, IP changed (it says the new IP if it knows it)"],
        ["<b>make drones_live IDS=1,3</b>", "the same, then connects (magisros) and shows the live data",
         "connected, ok_to_arm, imu, attitude, altitude flowing", "battery / crash / signal flags; not ok_to_arm"],
        ["<b>make mocap_probe</b>", "raw packets from the lab PC, without ROS",
         "about 100 packets/s from the lab PC, body positions", "nothing: sender not running, wrong target_ip, other network, firewall"],
        ["<b>make mocap_check</b>", "the probe, then the receiver: one row per mocap body",
         "droneK ok with a position that changes when you move it", "EMPTY slot: not in drones:= or not in QTM; NaN: body lost"],
        ["<b>make cam_check IDS=1</b>", "camera + detector, live table and the picture window",
         "about 30 pictures/s, your marker id in view", "no camera: replug; no marker: lighting, size, out of view"],
        ["<b>make camera_test</b>", "camera + detector in a tmux window with a topic board and the picture",
         "all true, ids with the share of frames", "close with make stop"],
        ["<b>make doctor</b>", "one table of everything that is running now; starts nothing",
         "every needed row ok", "the line under the table names the likely cause"],
        ["<b>make view</b>", "only the picture with the detected markers drawn", "boxes on your markers", "is the camera step running?"],
        ["<b>make topics</b> / <b>hz</b> / <b>echo</b>", "any single topic (section 13)", "the rate you expect", "wrong ROS_DOMAIN_ID"],
        ["<b>make test</b>", "the code's unit tests (no hardware)", "all pass", "run make build first"]],
        [0.23, 0.29, 0.22, 0.26]))
    add(p("Options, and checking while an experiment runs", H2))
    add(code("""
make cam_check IDS=1,3                       # also the raw detection of drones 1 and 3
make cam_check VIEW=false                    # no picture window
ROS_DOMAIN_ID=21 make doctor                 # look at a running swarm_up.sh (use your domain number)
ROS_DOMAIN_ID=21 make doctor ENV=gazebo IDS=1,2
make cam_check CHECK_ONLY=1 ROS_DOMAIN_ID=21 # start nothing, only watch what already runs
make doctor ONCE=8                           # one snapshot after 8 s, then exit
"""))
    add(table([["Word in a check table", "Meaning"],
               ["ok", "flowing"], ["NO PUBLISHER", "that program is not running, or you use the wrong ROS_DOMAIN_ID"],
               ["SILENT", "announced, but no message arrived"], ["STALE / SLOW", "it stopped / it is slower than needed"]], [0.28, 0.72]))
    add(p("<b>One owner at a time.</b> One program per camera, one connection per drone, one receiver per mocap port. So stop "
          "<font face='Courier'>swarm_up.sh</font> or <font face='Courier'>make drones</font> before drones_check, drones_live, mocap_probe, "
          "mocap_check, cam_check or camera_test; or watch with <font face='Courier'>make doctor</font> / <font face='Courier'>CHECK_ONLY=1</font>. "
          "<font face='Courier'>make stop</font> clears left-over check programs. There is no command called camera_check: use cam_check "
          "(table) or camera_test (window)."))
    add(PageBreak())
    # ------------------------------------------------------------------ 3 gazebo
    add(p("3. gazebo_camera: the simulation", H1))
    add(p("The same programs as the real camera test, but the room, camera, drones and their firmware are simulated. Nothing reads the "
          "simulator's true position, so what works here uses only what a real drone would have."))
    add(Diagram(122, {
        "gz": (0.00, 0, 0.26, 42, "Gazebo", ["room, roof camera,", "drones + firmware"], BLUE),
        "det": (0.37, 0, 0.26, 42, "ArUco detector", ["finds the markers"], BLUE),
        "ekf": (0.74, 0, 0.26, 42, "EKF (ekf_fusion)", ["camera + IMU + attitude", "-> position per drone"], GREEN),
        "mag": (0.00, 78, 0.26, 42, "magisros", ["IMU, attitude, altitude", "of each drone"], ORANGE),
        "ctl": (0.37, 78, 0.26, 42, "Controller", ["high + low level"], GREEN),
        "odom": (0.74, 78, 0.26, 42, "/droneK/odom", [], SLATE),
    }, [("gz", "det", "image_raw"), ("det", "ekf", "markers"), ("gz", "mag", ""), ("mag", "ekf", "imu, attitude"), ("ekf", "odom", ""),
        ("odom", "ctl", ""), ("ctl", "mag", "rpty")]))
    add(code("""
./docker/scripts/swarm_up.sh gazebo_camera 1,2 ROS_DOMAIN_ID=37 RUN_NAME=sim_1     # terminal 1, wait for READY
./docker/scripts/swarm_controller.sh                                               # terminal 2, wait for READY_DISARMED
./docker/scripts/swarm_commands.sh                                                 # terminal 3: fly (section 6)
./docker/scripts/swarm_controller.sh stop && ./docker/scripts/swarm_up.sh stop                    # after LANDED
./docker/scripts/analyze.sh gazebo_camera sim_1                                    # graphs
"""))
    add(p("<b>Remember:</b> gains that work in Gazebo are a starting point only. The real drone has WiFi delay, a slower height hold and "
          "motors that differ."))
    add(p("4. real_camera: fly on the roof camera", H1))
    add(Diagram(122, {
        "cam": (0.00, 0, 0.26, 42, "C920 camera", ["found by its name,", "any /dev/videoN"], BLUE),
        "det": (0.37, 0, 0.26, 42, "ArUco detector", ["marker corners"], BLUE),
        "ekf": (0.74, 0, 0.26, 42, "EKF (ekf_fusion)", ["uses the camera pose file"], GREEN),
        "mag": (0.00, 78, 0.26, 42, "magisros (real drone)", ["IMU, attitude, altitude"], ORANGE),
        "ctl": (0.37, 78, 0.26, 42, "Controller", ["high + low level"], GREEN),
        "odom": (0.74, 78, 0.26, 42, "/droneK/odom", [], SLATE),
    }, [("cam", "det", "picture"), ("det", "ekf", "markers"), ("mag", "ekf", "imu, attitude"), ("ekf", "odom", ""), ("odom", "ctl", ""),
        ("ctl", "mag", "rpty")]))
    add(p("<b>Before the first flight (calibration)</b>, because the position is only as good as what we know about the camera:"))
    add(table([["What", "Why", "Result file"],
               ["Lens calibration (chessboard)", "removes lens distortion", "~/.magis/cameras/cam1_pole.yaml (Jetson pole camera) or cam1_c920.yaml (USB), on EVERY laptop that runs the camera; a new PC copies them from config/localization/calibration/lens/; without them nominal values are used"],
               ["Camera pose, ChArUco board on the floor", "turns pixels into room metres", "config/localization/calibration/cameras_calibrated.yaml"],
               ["Drones in drones.yaml, on the lab WiFi", "to connect", "check: <font face='Courier'>make drones_check</font>"]], [0.30, 0.22, 0.48]))
    add(code("""
make camera_test                              # only camera + detector + picture: are the markers seen?
./docker/scripts/swarm_up.sh real_camera 1,3 RUN_NAME=cam_1  # then terminals 2 and 3 as in the simulation
./docker/scripts/analyze.sh real_camera cam_1
"""))
    add(p("Steps: <font face='Courier'>localization/calibration/README.md</font>. A camera flight with the mocap only watching: "
          "<font face='Courier'>docs/CAMERA_TEST_GUIDE.pdf</font>. The marker of a drone must stay in view; the camera covers about "
          "±1.4 m by ±0.8 m at 1 m height."))
    add(PageBreak())
    # ------------------------------------------------------------------ 5 mocap
    add(p("5. real_mocap: fly on the lab mocap", H1))
    add(p("The mocap is the most accurate position we have, so use this test to <b>tune the controller</b>: errors come from the controller or "
          "the drone, not from the camera."))
    add(chain([
        ("Lab PC: QTM + our sender (ROS 1)", ["localization/magis_mocap_udp/lab_pc/rishabh_inter_iit.launch drones:=1,2", "UDP port 5555, 100 Hz"], BLUE,
         "The lab runs ROS 1, we run ROS 2, so the data crosses as UDP. Six fixed places: camera, drone1..4, marker stand; unlisted drones are empty."),
        ("Our laptop: make mocap", ["/real/mocap/droneK/pose and /velocity"], BLUE,
         "Pose and velocity are both in the room frame. The camera and marker stand are ignored in this test."),
        ("magisros + drone_odom_publisher", ["/droneK/odom"], SLATE,
         "The controller always reads /droneK/odom, whatever the source, so it is the same code in all experiments."),
        ("Controller -> rpty -> drone", ["sticks over WiFi"], GREEN, "")],
        labels=["", "pose, velocity", "odom"], box=0.46))
    add(p("<b>Lab PC (copy both files after any change):</b> <font face='Courier'>localization/magis_mocap_udp/lab_pc/rishabh_inter_iit.launch</font> into mocap_qualisys/launch/ and "
          "<font face='Courier'>ros1_udp_sender_pose_velocity.py</font> into scripts/ (chmod +x)."))
    add(code("""
# on the lab PC:
roslaunch mocap_qualisys localization/magis_mocap_udp/lab_pc/rishabh_inter_iit.launch server_address:=<QTM IP> \\
          udp_port:=-1 target_ip:=<OUR IP> drones:=2
# on our laptop:
make mocap_check                                # is droneK "ok" with a position?  Ctrl-C ends
./docker/scripts/swarm_up.sh real_mocap 2 RUN_NAME=mocap_1     # then terminals 2 and 3
./docker/scripts/analyze.sh real_mocap mocap_1
"""))
    add(p("Before every real flight", H2))
    add(table([["Check", "Why"],
               ["QTM body defined level, nose along +x (yaw about 0; <font face='Courier'>localization/tools/mocap_yaw.py</font>)", "a wrong heading made a drone fly away sideways"],
               ["Drone near the centre: x and y within ±1.3 m", "outside the arena the drone stays NOT_READY"],
               ["Take off soon after ARM, start low, net or tether, one person on KILL", "see docs/TAKEOFF_INVESTIGATION.md"]], [0.62, 0.38]))
    add(PageBreak())
    # ------------------------------------------------------------------ 6 flying
    add(p("6. Flying: states and commands", H1))
    add(Diagram(150, {
        "nr": (0.00, 0, 0.22, 38, "NOT_READY", ["connected"], RED),
        "rd": (0.26, 0, 0.22, 38, "READY_DISARMED", ["all checks ok"], SLATE),
        "ar": (0.52, 0, 0.22, 38, "ARMED", ["ARM"], SLATE),
        "to": (0.78, 0, 0.22, 38, "TAKING_OFF", ["TAKEOFF 1.0"], ORANGE),
        "ho": (0.78, 68, 0.22, 38, "HOVER", ["waiting"], GREEN),
        "fo": (0.52, 68, 0.22, 38, "FORMATION", ["FORMATION 2 line"], PURPLE),
        "wa": (0.26, 68, 0.22, 38, "WAVE", ["WAVE"], BLUE),
        "la": (0.52, 118, 0.48, 30, "LANDING -> LANDED   (LAND)", [], RED),
    }, [("nr", "rd", ""), ("rd", "ar", ""), ("ar", "to", ""), ("to", "ho", ""), ("ho", "fo", ""), ("fo", "wa", ""), ("ho", "la", "")]))
    add(p("After FORMATION and after WAVE the drones return to HOVER. Wait for HOVER before the next command: FORMATION during take-off is refused, "
          "and WAVE needs a formation first."))
    add(table([["Pane", "Type", "Does"],
               ["ARM / TAKEOFF", "Enter / height", "motors on / climb"],
               ["FORMATION / WAVE", "<font face='Courier'>2 line</font>, <font face='Courier'>2 circle</font> / Enter", "make a shape / move up and down in it"],
               ["WAVE, one drone alone", "<font face='Courier'>bob</font> or <font face='Courier'>bob 0.15 4 3</font>", "up and down: height [m], seconds per cycle, cycles"],
               ["WAVE, one drone alone", "<font face='Courier'>circle</font> or <font face='Courier'>circle 0.3 8 3</font>", "circle toward the room centre: radius [m], seconds per lap, laps"],
               ["GOTO", "<font face='Courier'>1 0.3 0.0 1.0</font>", "move drone 1 to x y z (a clean step: good for tuning)"],
               ["STOP / LAND / STATUS", "Enter", "stop the move / land / print states"],
               ["<b>KILL</b>", "Enter = ALL, or a drone number", "<b>motors cut at once, flying drones fall</b>"]], [0.24, 0.30, 0.46]))
    add(p("<b>bob / circle</b> need exactly one drone in the air; they test how well it follows a moving set point (graph droneK_wave). Start "
          "with bob, then circle slow to fast (10, 8, 6, 5 s per lap). Refused above 0.40 m/s or outside the arena. STOP ends them smoothly.", SMALL))
    add(p("A drone stays NOT_READY if one of these is false", H2))
    add(table([["Condition", "How to look (add your ROS_DOMAIN_ID)"],
               ["flight controller connected and ok_to_arm", "<font face='Courier'>make echo T=/droneK/magisros/state SEC=3</font>"],
               ["position data fresh", "<font face='Courier'>make hz T=/droneK/odom</font>"],
               ["x, y inside arena_min / arena_max (±1.3 m, mission.yaml)", "<font face='Courier'>make echo T=/droneK/odom SEC=3</font>"]], [0.5, 0.5]))
    add(p("<b>Take-off:</b> when TAKEOFF is accepted, magisros hands the target to our controller at once; the controller holds x, y, heading and "
          "climbs. The drone's own altitude hold turns the climb request into thrust. <b>Land and disarm before stopping anything.</b>"))
    add(PageBreak())
    # ------------------------------------------------------------------ 7 vision
    add(p("7. vision_test: how accurate is the camera position?", H1))
    add(p("No flying. You carry or place the drones; each is compared <b>only with its own</b> mocap body. This is where the EKF is tuned."))
    add(Diagram(172, {
        "cam": (0.00, 0, 0.28, 40, "Camera + detector", ["raw = one picture,", "no filter"], BLUE),
        "ekf": (0.36, 0, 0.28, 40, "EKF", ["camera + drone IMU"], GREEN),
        "moc": (0.72, 0, 0.28, 40, "Mocap body droneK", ["the truth"], ORANGE),
        "cmp": (0.20, 74, 0.60, 36, "Compare per drone: raw, EKF, mocap", ["same frame: camera pose measured in the mocap frame"], SLATE),
        "a": (0.00, 136, 0.31, 34, "vision_compare.sh", ["live numbers"], PURPLE),
        "b": (0.345, 136, 0.31, 34, "eval pane", ["live graphs + IMU window"], PURPLE),
        "c": (0.69, 136, 0.31, 34, "analyze.sh", ["graphs afterwards"], PURPLE),
    }, [("cam", "ekf", "markers"), ("cam", "cmp", ""), ("ekf", "cmp", ""), ("moc", "cmp", ""), ("cmp", "a", ""), ("cmp", "b", ""), ("cmp", "c", "")]))
    add(code("""
./docker/scripts/swarm_up.sh vision_test 1 RUN_NAME=vis_1   # terminal 1: mocap, camera, drone, EKF; wait for READY
./docker/scripts/vision_compare.sh                          # terminal 2: EKF vs mocap numbers, one pane per drone
./docker/scripts/swarm_commands.sh                          # terminal 3: eval, record, report, ...
./docker/scripts/analyze.sh vision_test vis_1               # after ./docker/scripts/swarm_up.sh stop
"""))
    add(p("<b>eval</b> (type a name) opens per drone: position, velocity and roll/pitch/yaw graphs with a top view and an error table, and a "
          "second window comparing the drone's accelerometer and gyro with what the mocap says they should read. In the error table the "
          "<b>mean</b> is a constant offset; if rmse is about equal to the mean, the error is offset, not noise."))
    add(p("First time (or after moving the camera): measure the camera in the mocap frame", H2))
    add(p("Propellers off. Pane <font face='Courier'>record</font> with name <font face='Courier'>calib</font> while moving drone 1 (marker 1 on it) "
          "under the camera for one to two minutes, then pane <font face='Courier'>mocap_extrinsics</font> with that run. It writes "
          "<font face='Courier'>config/localization/calibration/cameras_mocap.yaml</font>. The profile also sets <font face='Courier'>corner_grow_px</font> "
          "(the detector sees the black square slightly small); it was fitted together with the lens file, so if one changes, fit again and "
          "re-measure the camera. Details: localization/calibration/README.md, docs/CAMERA_TEST_GUIDE.pdf."))
    add(PageBreak())
    # ------------------------------------------------------------------ camera flight with mocap watching
    add(p("8. real_mocap_camera: fly on the camera, check with the mocap", H1))
    add(p("The drones fly exactly as in real_camera. The mocap <b>never reaches the controller or the EKF</b>: it is recorded, then drawn next "
          "to what we asked for and what the EKF believed. So one flight answers two questions: did the drone follow (control), and did it know "
          "where it was (estimation)?"))
    add(Diagram(122, {
        "cam": (0.00, 0, 0.26, 42, "Camera + EKF", ["/droneK/odom"], BLUE),
        "ctl": (0.37, 0, 0.26, 42, "Controller + drone", ["flies on the EKF"], GREEN),
        "an": (0.74, 0, 0.26, 42, "./docker/scripts/analyze.sh", ["set point, EKF, mocap"], PURPLE),
        "moc": (0.37, 78, 0.26, 42, "Mocap", ["recorded only"], ORANGE),
    }, [("cam", "ctl", "odom"), ("ctl", "an", "recording"), ("moc", "an", "pose")]))
    add(table([["Needed file (camera where it stands now)", "Used for"],
               ["config/localization/calibration/cameras_calibrated.yaml (localization/calibration/README.md)", "the EKF flies with it"],
               ["config/localization/calibration/cameras_mocap.yaml (make mocap_extrinsics)", "graphs only: the mocap is drawn relative to the camera"]], [0.62, 0.38]))
    add(code("""
./docker/scripts/swarm_up.sh real_mocap_camera 1,2 RUN_NAME=check_1   # starts only if camera files and mocap are there
./docker/scripts/swarm_controller.sh          ./docker/scripts/swarm_commands.sh     # fly
./docker/scripts/analyze.sh real_mocap_camera check_1
"""))
    add(table([["Graph / table (per drone)", "Tells you"],
               ["setpoint_vs_ekf_vs_mocap (room and camera axes)", "black = asked, blue = believed, orange = really flown"],
               ["attitude_command_vs_ekf_vs_mocap", "did the drone obey the sticks"],
               ["phase_errors", "CONTROL error per phase: asked - mocap. Bad here: tune the controller"],
               ["ekf_vs_mocap + estimation_phase_errors", "ESTIMATION error: EKF - mocap. Bad here: calibration or EKF"]], [0.45, 0.55]))
    add(p("Limits: the mocap body offset is the value measured on drone 1; the two recordings are not corrected for clock delay, so fast motion "
          "adds a few cm to EKF - mocap.", SMALL))
    add(PageBreak())
    # ------------------------------------------------------------------ 8 analysis
    add(p("9. Recording and graphs", H1))
    add(chain([
        ("swarm_up.sh starts a recorder", ["all topics of your drones", "(camera pictures left out)"], BLUE,
         "Nothing to remember: every test can be studied later. Pictures are huge, so they are off unless you ask."),
        ("When EKF / controller start", ["their settings are copied into the test"], GREEN,
         "You can change a value for the next test and the old test still knows what it used. Your own files are never changed."),
        ("./docker/scripts/swarm_up.sh stop", ["closes the recording"], SLATE, ""),
        ("./docker/scripts/analyze.sh <experiment> [name]", ["graphs + numbers in plots/"], PURPLE, "One command for all four experiments.")], box=0.46))
    add(code("""
logs/<simulation|hardware>/<experiment>/<date_time>_<name>/    (gazebo_camera under simulation/)
    bag/        the recording                 run.txt     drones, domain
    params/     controller_<time>/  ekf_<time>/           (what was used)
    plots/      graphs + summary.txt          (made by analyze.sh)

./docker/scripts/analyze.sh list                      # all recorded tests
./docker/scripts/analyze.sh real_mocap                # newest test of that experiment
./docker/scripts/analyze.sh real_mocap mocap_1        # by name or part of the date
./docker/scripts/analyze.sh real_mocap mocap_1 T=5:30 drones=2   # seconds 5-30 after ARM, drone 2
                                                  # (T=all: the whole recording)
# compare the settings of two tests:
diff -r logs/<where>/<exp>/<A>/params/controller_*/ logs/<where>/<exp>/<B>/params/controller_*/
"""))
    add(table([["Experiment", "Settings saved"],
               ["real_mocap", "controller"], ["real_camera, gazebo_camera, real_mocap_camera", "controller and EKF (with the camera pose / lens files used)"],
               ["vision_test", "EKF"]], [0.35, 0.65]))
    add(p("The recordings stay on your laptop: git ignores everything in <font face='Courier'>logs/</font> (recordings, bags, logs, graphs). To share a test, send its folder."))
    add(PageBreak())
    # ------------------------------------------------------------------ 9 reading graphs
    # ------------------------------------------------------------------ what analyze.sh gives
    add(p("10. What ./docker/scripts/analyze.sh gives", H1))
    add(p("Run it after the test: <font face='Courier'>./docker/scripts/analyze.sh &lt;experiment&gt; [name]</font>. Everything lands in "
          "<font face='Courier'>logs/&lt;simulation|hardware&gt;/&lt;experiment&gt;/&lt;test&gt;/plots/</font>. K = drone number. Columns: <b>M</b> real_mocap, "
          "<b>C</b> real_camera, <b>G</b> gazebo_camera, <b>MC</b> real_mocap_camera, <b>V</b> vision_test."))
    add(Diagram(40, {
        "m": (0.000, 0, 0.19, 36, "M: actual", ["mocap"], ORANGE), "c": (0.2025, 0, 0.19, 36, "C: actual", ["EKF"], BLUE),
        "g": (0.405, 0, 0.19, 36, "G: actual", ["EKF"], BLUE), "mc": (0.6075, 0, 0.19, 36, "MC: actual", ["EKF and mocap"], PURPLE),
        "v": (0.81, 0, 0.19, 36, "V: compare", ["EKF with mocap"], SLATE),
    }, []))
    add(p("Control: did the drone do what it was told?", H2))
    add(table([["File", "What is in it", "M", "C", "G", "MC", "V"],
        ["droneK_setpoint_vs_actual", "x y z, vx vy vz: high level set point and actual", "x", "x", "x", "", ""],
        ["droneK_setpoint_vs_ekf_vs_mocap_room, _camera", "the same with three curves: set point, EKF, mocap", "", "", "", "x", ""],
        ["droneK_attitude_command_vs_actual", "roll, pitch, yaw, yaw rate, climb rate: low level command and actual", "x", "x", "x", "", ""],
        ["droneK_attitude_command_vs_ekf_vs_mocap", "the same with command, EKF, mocap", "", "", "", "x", ""],
        ["droneK_phase_errors", "table: error of each quantity in each phase, worst framed (MC: against the mocap)", "x", "x", "x", "x", ""],
        ["swarm_paths", "all drones, XY XZ YZ: commanded and actual path", "x", "x", "x", "x", ""],
        ["swarm_paths_by_phase", "the same, one row per phase", "x", "x", "x", "x", ""],
        ["droneK_wave", "each WAVE: top view, height; radius flown, centre shift, delay, % of height reached", "x", "x", "x", "x", ""]],
        [0.33, 0.42, 0.05, 0.05, 0.05, 0.05, 0.05]))
    add(p("Estimation: how good is the camera position?", H2))
    add(table([["File", "What is in it", "M", "C", "G", "MC", "V"],
        ["droneK_ekf_vs_mocap_room, _camera", "x y z, vx vy vz, roll pitch yaw: EKF and mocap, in room axes and camera axes", "", "", "", "x", "x"],
        ["droneK_estimation_phase_errors", "table: EKF - mocap in each phase", "", "", "", "x", ""]],
        [0.33, 0.42, 0.05, 0.05, 0.05, 0.05, 0.05]))
    add(p("The drone's own sensors", H2))
    add(table([["File", "What is in it", "M", "C", "G", "MC", "V"],
        ["droneK_imu", "accelerometer x y z against what the reference motion implies; gyro x y z against its turn rate", "x", "x", "x", "x", "x"],
        ["droneK_attitude_altitude", "flight controller roll, pitch, yaw; barometer height; climb speed", "x", "x", "x", "x", "x"],
        ["droneK_battery", "battery voltage over time", "x", "x", "x", "x", "x"],
        ["droneK_sensor_phase_errors", "table: sensor - reference in each phase", "x", "x", "x", "x", ""],
        ["summary.txt", "all rms and max numbers as text, and which settings were saved", "x", "x", "x", "x", "x"]],
        [0.33, 0.42, 0.05, 0.05, 0.05, 0.05, 0.05]))
    add(p("A drone that <b>never flew</b> gets no control, path or wave graphs (there are no set points): analyze.sh prints why, for example "
          "ARM refused, or its position outside the allowed area. "
          "<font face='Courier'>T=10:40</font> picks seconds after ARM, <font face='Courier'>T=all</font> the whole recording, "
          "<font face='Courier'>drones=2</font> one drone.", SMALL))
    add(PageBreak())
    # ------------------------------------------------------------------ 11 reading graphs
    add(p("11. How to read the graphs", H1))
    add(Diagram(60, {
        "a": (0.00, 0, 0.14, 30, "ARMED", [], SLATE), "b": (0.145, 0, 0.19, 30, "TAKEOFF", [], ORANGE), "c": (0.34, 0, 0.13, 30, "HOVER 1", [], GREEN),
        "d": (0.475, 0, 0.19, 30, "FORMATION", [], PURPLE), "e": (0.67, 0, 0.17, 30, "WAVE", [], BLUE), "f": (0.845, 0, 0.155, 30, "LANDING", [], RED),
    }, []))
    add(p("One continuous time axis, 0 = armed. The coloured bands are the phases of <b>that</b> drone. Each band shows its <b>rms</b> error "
          "(typical size of the error); the worst phase is written in red. Dotted lines are the commands you sent; a refused command makes no band."))
    add(table([["You see", "It usually means"],
               ["large height error only in TAKEOFF", "normal: the set point jumps to 1 m and the drone needs time to climb"],
               ["blue follows black but later", "delay (WiFi, drone response)"],
               ["blue swings around black", "a gain is too high, or too little damping"],
               ["constant gap between them", "offset: integral too weak, tilt bias, or (camera) calibration"],
               ["no set point in LANDING (-)", "normal: the drone lands by itself"],
               ["'no data on both curves'", "wrong ROS domain, or that program never ran"]], [0.42, 0.58]))
    add(p("Roll, pitch and climb commands are sticks turned back into degrees and m/s with the tables of the controller. There is no thrust number: "
          "we only ask the drone for a climb rate."))
    add(p("Paths and sensors", H2))
    add(table([["You see", "It usually means"],
               ["actual path beside the dashed one, grey lines long", "the drone is late or off course in that part of the flight"],
               ["constant gap in accelerometer or roll / pitch at rest", "accelerometer calibration, or the mocap body is not defined level"],
               ["strong shaking in accelerometer in one phase", "vibration: propellers, motors"],
               ["barometer height jumps while the drone does not", "normal indoors: never trust it for height"],
               ["battery voltage sags quickly", "old or empty battery: errors late in a test may come from this"]], [0.46, 0.54]))
    add(p("<b>Reference</b> = mocap in real_mocap and vision_test, EKF in the camera tests, both in real_mocap_camera. With the EKF the IMU "
          "comparison is not independent (the EKF uses that IMU). The drone's magnetic yaw offset and the barometer's zero are removed and "
          "written in the legend. IMU curves are 0.1 s averages. In graphs with three curves: black set point or command (sensor graphs: the "
          "drone's sensor), blue EKF, orange mocap."))
    add(PageBreak())
    # ------------------------------------------------------------------ what eval gives
    add(p("12. What eval gives (vision test, live)", H1))
    add(p("In the vision test you can look <b>while it runs</b>. Terminal 2 (<font face='Courier'>./docker/scripts/vision_compare.sh</font>) shows the latest "
          "numbers of one drone per pane: position, speed and quaternion from the EKF and from the mocap, and their difference. The "
          "<font face='Courier'>eval</font> pane of <font face='Courier'>./docker/scripts/swarm_commands.sh</font> gives graphs and saves a run."))
    add(chain([
        ("eval  (type a name)", ["make eval NAME=static_01"], PURPLE, "Compares three things per drone: raw detection (one picture), EKF, mocap truth."),
        ("Live windows, two per drone", ["position window + IMU window"], BLUE, "See at once whether a change or a place in the room is bad."),
        ("A run folder is written", ["logs/hardware/vision_tests/<name>_<date>/"], SLATE, "The numbers stay, so you can compare days."),
        ("report  /  replay", ["analysis of a run; run it again"], GREEN,
         "replay plays the recorded inputs with a changed EKF setting: tune without going to the lab.")], box=0.44))
    add(table([["Live window", "What you see"],
        ["position window", "last 30 s: position, velocity, roll pitch yaw (mocap, raw, EKF; flight controller roll/pitch in green), top view x-y, "
         "and an error table: mean = constant offset, rmse = size of the error (mm, cm/s, deg)"],
        ["IMU window", "accelerometer and gyro against what the mocap motion implies, |a| against g, the offsets, the EKF's learned bias"],
        ["terminal line, once a second", "running rmse of raw and EKF"],
        ["topics", "/eval/truth, /eval/error/(ekf|raw)/droneK/..., /eval/stats (for rqt_plot or PlotJuggler)"]], [0.25, 0.75]))
    add(table([["Pane / command", "Gives"],
        ["record", "a bag of all inputs into the run (needed for replay)"],
        ["runs", "the list of runs with their accuracy"],
        ["report latest  (SEGMENT=12:40)", "report/summary.md and .json (rmse, mean, 95%, max of position, velocity, angles, EKF and raw; time shift; "
         "EKF status), overview_droneK.png, errors_droneK.png. Several runs side by side: RUN=a,b"],
        ["replay RUN  SET=\"key=value\"", "the recorded inputs through detector and EKF again, a new run folder and its report"]], [0.30, 0.70]))
    add(p("Run folder: meta.yaml (drones, camera file, notes, git commit), CSV files per drone (ekf, raw, truth, status, imu, fc_attitude, "
          "ekf_diag), bag/, report/.", SMALL))
    add(table([["", "eval", "./docker/scripts/analyze.sh vision_test"],
        ["when", "while the test runs", "after the test"], ["shows", "raw, EKF, mocap", "EKF and mocap, room and camera axes, sensors, battery"],
        ["saved in", "logs/hardware/vision_tests/", "logs/hardware/vision_test/&lt;test&gt;/plots/"]], [0.16, 0.36, 0.48]))
    add(PageBreak())
    # ------------------------------------------------------------------ 10 topics
    add(p("13. How topics are named", H1))
    add(Diagram(52, {
        "a": (0.00, 0, 0.31, 48, "/real/...  or  /gazebo/...", ["where a sensor lives:", "real world or simulation"], BLUE),
        "b": (0.345, 0, 0.31, 48, "/droneK/...", ["belongs to drone K", "(K = ArUco id)"], GREEN),
        "c": (0.69, 0, 0.31, 48, "/ekf2/droneK/...", ["made by a named estimator;", "/swarm/... , /eval/..."], PURPLE),
    }, []))
    add(table([["Topic", "Made by", "Content"],
               ["/real/mocap/&lt;body&gt;/pose, /velocity", "mocap receiver", "bodies: camera, drone1..4, charuco"],
               ["/real/camera/image_raw/compressed, /camera_info", "camera driver", "picture and lens values (/gazebo/camera/image_raw in simulation)"],
               ["/real|gazebo/camera/markers", "ArUco detector", "ids and corner pixels"],
               ["/real|gazebo/camera/debug_image", "ArUco detector", "picture with the detected markers drawn"],
               ["/raw_aruco_detection/droneK/odom", "raw pose node", "position from one picture, no filter"],
               ["/droneK/magisros/state", "magisros", "connected, armed, ok_to_arm, battery flags"],
               ["/droneK/magisros/imu/data, /attitude, /altitude, /battery", "magisros", "the drone's own sensors"],
               ["/ekf2/droneK/odom, /diag, /camera_pnp", "EKF", "estimated position, its health, camera measurement"],
               ["<b>/droneK/odom</b>", "drone_odom_publisher", "THE position the controller uses (from EKF or mocap)"],
               ["/droneK/controller/tracking", "controller", "set point and actual together (only while flying)"],
               ["<b>/droneK/rpty</b>", "low level controller", "roll, pitch, throttle, yaw sticks (1000 to 2000)"],
               ["/droneK/cmd_pos", "magisros", "take-off target handed to the controller"],
               ["/swarm/command", "you", "ARM, TAKEOFF, ... as text"],
               ["/eval/truth, /eval/error, /eval/stats", "vision test", "truth and errors"]], [0.40, 0.18, 0.42]))
    add(p("Look at topics with these, not with plain <font face='Courier'>ros2</font>: your laptop does not know our message types."))
    add(code("""
make topics ROS_DOMAIN_ID=21                      make hz   T=/drone1/odom ROS_DOMAIN_ID=21
make echo T=/drone1/odom SEC=3 ROS_DOMAIN_ID=21   make info T=/drone1/odom ROS_DOMAIN_ID=21
make dev  ROS_DOMAIN_ID=21                        # a ROS shell
"""))
    add(PageBreak())
    # ------------------------------------------------------------------ 11 tuning
    add(p("14. The low level controller and how to tune it", H1))
    add(chain([
        ("1. Position loop", ["wanted velocity = pos_kp x position error", "+ reference velocity (height: - pos_kd_z x climb)"], GREEN,
         "Decides how fast to go back to the set point."),
        ("2. Velocity loop (x, y)", ["vel_kp, vel_ki, vel_kd + drag_ff_xy", "limit about 3.6 m/s2 (20 deg tilt)"], GREEN,
         "Turns velocity error into an acceleration."),
        ("3. Tilt and yaw", ["acceleration -> roll, pitch (tilt_map)", "yaw error x yaw_kp -> turn rate"], GREEN, ""),
        ("4. Height", ["climb request -> throttle stick"], ORANGE, "The drone's own altitude hold makes the thrust.")], box=0.52, h=38, gap=12))
    add(p("File: <font face='Courier'>config/control/low_level_controller.yaml</font>. Edit it by hand, restart only the controller. "
          "The ranges below are <b>suggestions from the code and simulation delay, not tested on a real drone</b>; change at most about 20% at a time."))
    add(table([["If you see", "Try", "Now", "Range"],
               ["velocity follows slowly / oscillates", "vel_kp_xy up / down", "3.0", "1.5 - 5.0 (real: start below 3.5)"],
               ["position overshoots", "pos_kp_xy down", "1.0", "0.5 - 1.5"],
               ["constant offset in hover / slow weaving", "vel_ki_xy up / down", "1.0", "0.3 - 2.0"],
               ["falls behind in moves", "drag_ff_xy up", "0.85", "0.3 - 1.2"],
               ["height oscillates", "pos_kd_z up or pos_kp_z down", "0.6 / 1.0", "0 - 0.8 / 0.5 - 1.5"],
               ["yaw slow / swings", "yaw_kp up / down", "1.5", "0.8 - 2.5"]], [0.37, 0.28, 0.11, 0.24]))
    add(p("Known limit: pos_kd_z damps the whole climb rate, so height trails a moving target (about 0.6 m for 1 m/s of wanted climb)."))
    add(p("Tuning loop", H2))
    add(Diagram(40, {
        "a": (0.00, 0, 0.22, 36, "Check hardware", ["props, battery, level"], ORANGE),
        "b": (0.26, 0, 0.22, 36, "Fly the same test", ["hover, GOTO steps"], BLUE),
        "c": (0.52, 0, 0.22, 36, "./docker/scripts/analyze.sh", ["find worst phase"], PURPLE),
        "d": (0.78, 0, 0.22, 36, "Change ONE value", ["by hand, fly again"], GREEN),
    }, [("a", "b", ""), ("b", "c", ""), ("c", "d", "")]))
    add(p("<b>Asking Claude Code:</b> \"Read the low level controller. Analyse logs/&lt;where&gt;/&lt;experiment&gt;/&lt;test&gt;. I saw: ... I changed: ... "
          "Is the test usable? Worst phase, likely cause with numbers, ONE value to change. Only suggest, do not edit any file.\" Check its "
          "reasons: it can be sure and wrong. A tuner that suggests values automatically is planned for later, once real flights show which rules work."))
    add(PageBreak())
    # ------------------------------------------------------------------ 12 problems
    add(p("15. When something is wrong", H1))
    add(table([["You see", "Reason", "Do"],
               ["red bar STOPPED at '&lt;step&gt;'", "that step's topics did not come", "read the bar and the pane; fix; ./docker/scripts/swarm_up.sh stop; start again"],
               ["ROS domain ... ALREADY IN USE", "someone else uses your number", "add ROS_DOMAIN_ID=&lt;your number&gt;"],
               ["drones not appearing in Gazebo, camera very slow", "two simulations on one domain", "same as above"],
               ["drone NOT_READY", "not ok_to_arm, stale position, or outside arena", "section 6, Flying"],
               ["no camera / no markers", "camera unplugged, marker out of view or wrong size", "make cam_check"],
               ["mocap check fails", "sender not running, wrong target_ip, drone not in drones:=", "make mocap_check; make mocap_probe"],
               ["drone unreachable / link lost", "off, battery, WiFi, IP changed", "ping it; make drones_check"],
               ["message type is invalid", "plain terminal", "use make echo / make dev"],
               ["already started / container running", "old run still alive", "./docker/scripts/swarm_up.sh stop  or  make stop"],
               ["new program receives nothing", "left-over shared memory", "./docker/scripts/swarm_up.sh stop, start again"],
               ["a command does nothing", "different ROS domains", "check the number in every terminal"]], [0.30, 0.33, 0.37]))
    add(p("To find which part is broken, use the single checks of section 2."))
    add(p("Note: <font face='Courier'>make bag NOIMAGES=1</font> does not work on our ROS version; use the automatic recording."))
    add(p("16. Where things are, and team rules", H1))
    add(table([["Path", "What"],
               ["docker/scripts/ (swarm_up.sh, swarm_controller.sh, swarm_commands.sh, vision_compare.sh, analyze.sh), docker/Makefile", "the scripts you run, the Makefile behind them"],
               ["config/", "every YAML: profiles/, drones.yaml, real.yaml, swarm/, control/, safety/, localization/"],
               ["swarm/magis_bringup/, safety/preflight/, monitoring/analysis/", "real launch, the start checks (start_gates.py), recording and graphs"],
               ["swarm/magis_swarm_control/, control/magis_low_level/, safety/magis_safety/", "mission and high level, low level, safety"],
               ["localization/ekf_fusion/", "the EKF + config"],
               ["localization/aruco_detection/, localization/camera_driver/", "marker detection, camera"],
               ["control/magisros/", "link to the drones"],
               ["localization/magis_mocap_udp/ (lab_pc/rishabh_inter_iit.launch)", "mocap sender and receiver"],
               ["localization/localization_eval/", "vision test: truth, live windows, reports"],
               ["sim/, localization/calibration/, logs/, docs/, docs/testing/", "simulation, calibration, everything a run writes, notes, test procedures"]], [0.46, 0.54]))
    add(table([["Rule", "Why"],
               ["git pull, then make build, before testing", "old builds behave differently"],
               ["change one setting at a time; note what you saw", "or nobody knows what helped"],
               ["never push build files, bags, logs or graphs", "already ignored by git"],
               ["tell others your ROS domain number", "avoid crossing commands"],
               ["real drones: propellers off for checks, KILL ready in flight", "safety"]], [0.58, 0.42]))
    add(p("State on 28 Nov 2026: the automatic graphs and saved settings have been checked on Gazebo recordings; check them on your first real "
          "recording. Drones 2 and 4 are station-only on the lab WiFi; drone 3 also has its own hotspot.", SMALL))
    return s


def main():
    doc = SimpleDocTemplate(OUT, pagesize=A4, leftMargin=15 * mm, rightMargin=15 * mm, topMargin=13 * mm, bottomMargin=15 * mm,
                            title="ARIITK Drona Aviation - team manual", author="ARIITK")
    doc.build(story(), onFirstPage=footer, onLaterPages=footer)
    print("wrote", OUT)


if __name__ == "__main__":
    main()
