# Drona Aviation Console (version 4)

This console is part of the drone repository (`monitoring/web/`); it was imported from `~/drona-web-controller-v4`.
Its paths follow the repository layout (`config/`, `docker/scripts/`, `safety/preflight/`).

A web page for the swarm (1 to 4 drones) with four screens: **start**, **pre-flight**, **flight** and **flight report**.
The start screen runs the swarm scripts on the laptop. It has an **Abort** button, **all the controller's commands** on
the flight screen (a popup asks for the values) and an **abort test** in the checklist that arms the drones for two
seconds. Every command also has a **key** (A arm, T takeoff, C formation circle, N formation line, W wave, G go to, S stop, L land, K abort; table under "Keyboard"). The console does not edit the repository's files; the scripts it starts write what they always write (the saved
use case, recordings, `logs/`).

Version 4 started as a copy of version 3 (`~/drona-web-controller-v3`), which sends only Takeoff, Land, Abort and the
abort test. Run one version at a time: they use the same ports. **Anyone who can open this page's
connection (port 9090) can fly the drones**: use a private network.

It follows the four experiments of the drone repository: Gazebo (with the simulated camera), real camera, real mocap
and the vision test.

```
Controller laptop                                               Viewer PC
  ./monitoring/web/run.sh -> ./docker/scripts/swarm_up.sh, swarm_controller.sh, swarm_commands.sh
          |  ROS 2
  rosbridge (port 9090) + web server (port 8000)   <-- Wi-Fi -->   browser: http://<laptop ip>:8000
  Gazebo only: a camera relay (small JPEG pictures)
```

The viewer PC needs only a browser. Nothing needs internet while running.

* [Set up and run](#set-up-and-run)
* [Start screen](#start-screen)
* [What the page sends](#what-the-page-sends)
* [Pre-flight screen](#pre-flight-screen)
* [Flight screen](#flight-screen)
* [Flight report](#flight-report)
* [Where it differs from the design](#where-it-differs-from-the-design)
* [What changes with the experiment](#what-changes-with-the-experiment)
* [Settings](#settings)
* [Testing](#testing)
* [Problems](#problems)
* [Files](#files)

## Set up and run

On the controller laptop. You need Docker, Python 3 with PyYAML, and the drone repository built (`make docker`, then
`make build` there; run `make build` again after every pull). Node.js is needed only for `./run.sh test`.

```bash
cd <drone repository>/monitoring/web
./run.sh build          # once: builds drona-web4:foxy (needs internet unless versions 1-3 already built drona-web:foxy)
```

The drone repository is the one this folder is in (`../..`). Another clone: `DRONE_REPO=/path ./run.sh`.

```bash
./run.sh                # opens the tmux session; then open http://localhost:8000 on the laptop
./run.sh stop           # stops everything: the swarm, the console and the tmux session
```

`./run.sh` opens one terminal with four panes:

| Pane | Shows |
|---|---|
| top left, `run.sh: console` | the page's addresses, pinned at the top, and a log underneath (also in `~/.cache/drona-console/console.log`) |
| top right, `swarm_up.sh` | `./docker/scripts/swarm_up.sh` and its own screen (camera, drones, filter, topic checklist) |
| bottom left, `swarm_commands.sh` | the command panes, with **KILL** |
| bottom right, the largest, `swarm_controller.sh` | the controller's screen (vision test: `./docker/scripts/vision_compare.sh`) |

The three script panes wait until **Start** is pressed on the page. `Ctrl-b z` makes the pane you are in fill the
terminal (again to go back), `Ctrl-b` and an arrow moves between panes, a click does too. `Ctrl-b d` leaves the terminal
with everything running; `./run.sh` brings it back. `Ctrl-C` in the console pane stops only the web page and rosbridge
(Enter starts them again); the swarm keeps running.

**The old way**, with the scripts in your own terminals: `./run.sh console` (the saved use case) or
`./run.sh gazebo_camera 1,2`, `./run.sh real_camera 1,3`, `./run.sh real_mocap 1,2,3`, `./run.sh vision_test 1,2` starts
only rosbridge and the web server in that terminal. The page then has no start screen.

**Without a drone:** `./run.sh demo`, then open `?demo=1` (pre-flight; Start swarm plays a whole flight),
`?demo=flight` (mid-wave) or `?demo=report`. Add `&faults=1` to also play the screens' sample faults. Demo data is made
up (it also has its own geofence, `web/js/demo.js`); never use `?demo` to watch real drones.

**Another PC:** put both on the same network and open the address `./run.sh` prints. If it stays "Not connected",
allow the viewer through the laptop's firewall:
`sudo ufw allow from <viewer-pc-ip> to any port 8000,9090 proto tcp`. Anyone who can reach port 9090 can command the
drones, so use a private network. A browser on the controller laptop takes processor time from the Gazebo simulation:
prefer the viewer PC.

## Start screen

Shown while no swarm runs, and from the **Swarm** button in the lower left corner of the other screens.

1. Choose the **use case**: Gazebo simulation, real drones with camera, mocap, or camera with the mocap watching, or the
   vision test.
2. Choose the drones (**any of D1 to D4**, in the simulation too: 1,4 or 1,3,4) and, in the simulation, whether the Gazebo window
   shows. The command that will run is written below. The other screens are built for the chosen drones when you leave
   this one (the page loads once more then, nothing changes while you choose); while a swarm runs they are the drones it runs.
3. Press **Start** (real drones ask first, at the button; double-click to start at once). The laptop then runs, one after the other: `./docker/scripts/swarm_up.sh` until its READY
   bar, rosbridge, `./docker/scripts/swarm_controller.sh`, `./docker/scripts/swarm_commands.sh`. **Progress** shows each step; a failed step turns red
   and its pane says why. Starting arms nothing.
4. The page changes to pre-flight by itself.

While the swarm starts the **Topic checklist** of the start screen shows what the `swarm_up` pane shows, complete (the pane cuts
its lines to its width): which camera, drone, filter and position topics flow, the ArUco ids in view with their share of
frames, and what is still missing. It is made by `tools/topic_board.py` in a ROS container that runs only while the swarm
starts (and 90 s after a failed start); afterwards the last picture stays, greying as it ages.

| Button | What |
|---|---|
| **Start** | when no swarm runs |
| **Connect** | a swarm already runs (started by hand, or the console was restarted): the page joins it, without restarting its programs |
| **Stop swarm** | asks at the button (double-click stops at once), then runs `./docker/scripts/swarm_up.sh stop`. **Locked** while a drone reports armed, and with real drones also while the page cannot tell that every drone is disarmed (no fresh state, no connection); the laptop refuses a stop without that report too. With real drones a double click does not confirm, and the script asks once more **in the swarm_up pane** |
| **Open pre-flight** / **Open flight view** | to that screen |

Start, Connect and Stop start programs, so they need a browser **on the laptop** (`http://localhost:8000`) **or another PC
with the access code**. The code is shown in the console pane ("Access code"), kept in `~/.cache/drona-console/access_code`
(only you can read it), and entered once on the start screen of the other PC, which must use an address of the laptop
(`http://<laptop ip>:8000`). Five wrong codes in a minute lock that PC out for a minute. The other PC then starts and
stops Gazebo and the rest on the laptop exactly as the laptop's own browser does; every request from it is in the console
log. The page can ask only for the listed use
cases and drones 1 to 4; nothing it sends is run as a command. (rosbridge, port 9090, is still open to the network.)

Real drones: the lab sender (mocap) must be started on the lab PC, and the drones switched on, before **Start**.

## What the page sends

| Control | Sends | Can be pressed |
|---|---|---|
| **Abort** with **All** (asks at the button; a double click skips the question) | `KILL` on `/swarm/command` three times, **and** disarms every drone directly (`/droneK/arm`), also one that runs without being on the page | always |
| **Abort** with **D1** … **D4** (the same) | `KILL k` three times, and disarms that drone directly | always |
| The command buttons of the flight screen | see [Commands](#commands) | the controller would take the command |
| **Start swarm** | **nothing**: it opens the flight view | the checklist is complete |
| **Arm and abort** (checklist step 09) | `ARM`, 2 s after every drone reports armed the same as **Abort** All | the swarm is in pre-flight and every drone is linked and disarmed |
| **Run checklist** and its ticks | nothing | |
| REC | nothing: records the camera picture in the browser | a picture is live |
| Start screen | nothing to the drones: asks the laptop to start or stop programs | only on the laptop, see [Start screen](#start-screen) |

The page also sends `STATUS` by itself when it does not know the state yet, for example when opened mid-flight.


**Abort cuts the motors, so flying drones fall. It also needs the network.** Keep the `KILL` pane of
`./docker/scripts/swarm_commands.sh` ready on the controller laptop as the real emergency stop. After an abort, restart the
controller, and the simulation too if fallen drones stay "Not ready".

## Commands

Eight buttons on the flight screen. A popup shows the exact line before it is sent on `/swarm/command`. A button is
grey, with the reason as its tooltip, while the controller would refuse the command. The popup is not modal: **Abort**
stays usable, and pressing it closes the popup. The controller's answer, also a refusal, appears in the command line of
the header for a few seconds. An empty field leaves the value to the controller.

**Keyboard** (`web/js/keys.js`, tests `tests/keys.test.js` and `tests/browser/keys.mjs`). A letter does what a click on the
button does (the popup opens); the same letter again does what a double click does (sends with the values the popup shows).
The letter is printed on each button. Ignored while a field has the focus, with Ctrl / Alt / Meta held, and for a held key.

| Key | Where | Does |
|---|---|---|
| **A** / **T** / **W** / **G** | flight screen | Arm / Takeoff / Wave / Go to (press again = send) |
| **C** / **N** | flight screen | Formation **c**ircle / formation li**n**e: opens the popup on that shape, the same key again sends, the other key switches the shape |
| **S** | flight screen | Stop (sent at once, no popup) |
| **L** | flight screen | Land (press again = send) |
| **K** | every screen | Abort: asks at the button, **K** again confirms, Escape cancels |
| **1** to **4**, **0** | every screen | Abort only that drone / all drones again (the same choice as the D1 ... All buttons) |
| **Escape** | everywhere | closes the popup or the question |

**Quick use**

| Do | Result |
|---|---|
| **Double-click** a command button | sends it with the starting values: `ARM`, `TAKEOFF`, `FORMATION <all> circle`, `WAVE`, `LAND`, `STOP`. Go to has no starting point, so it only opens. Arm needs the checklist first |
| One click | the popup opens under the buttons, **Send** next to the pointer; choices are one click each, no drop-downs |
| `Enter` / `Esc` / click elsewhere | send / close / close |
| Arrow keys on a choice | move it |
| **Double-click Abort** (or press it again) | aborts at once. One click asks at the button |
| Double-click the **Drona Aviation** tile on the flight screen | leaves to pre-flight without asking again |

| Button | Key | Popup asks | Sends | Offered when |
|---|---|---|---|---|
| Arm | **A** | confirm (the motors spin) | `ARM` | pre-flight |
| Takeoff | **T** | height | `TAKEOFF [h]` | armed |
| Formation | **C circle, N line** | shape, number of drones, radius, or gap and angle | `FORMATION n circle [r]`, `FORMATION n line [gap] [angle]` | hover; queued during a formation or wave |
| Wave | **W** | formation wave (k, v), or one drone: bob or circle (size, seconds, count) | `WAVE [k [v]]`, `WAVE bob [..]`, `WAVE circle [..]` | hover; queued |
| Go to | **G** | drone, and a point or another drone | `GOTO d x y z`, `GOTO a b` | hover; queued |
| Stop | **S** | nothing: sent at once | `STOP` | a formation or wave is running |
| Land | **L** | confirm | `LAND` | a drone is in the air |

`KILL` is the **Abort** button (key **K**; **1** to **4** choose one drone, **0** all). Arm is on the flight screen, which opens from the checklist (**Start swarm**) or by itself
when the swarm is armed from the laptop. Commands typed in `./docker/scripts/swarm_commands.sh` keep working.

## Pre-flight screen

Press **Run checklist**. Steps run in order. A step marked **Manual** waits for **Confirm** (or **Hold**, which stops the
run there); the page records only that you ticked it, and tests nothing. A step with live data passes once its data has
been good for 0.6 s. If it has not passed after 6 s (8 s for the controller, camera and position steps) it shows
**Failed** with the reason, and a button that runs the check again. A passed step keeps being checked and fails again if
the data goes bad. **Start swarm** replaces Run when all 9 steps pass and sends nothing.

| Step | Passes when |
|---|---|
| 01 Arena clear of people | **manual** |
| 02 Propeller check | **manual** |
| 03 Connection with controller | the swarm controller node runs |
| 04 Connection with drones | every drone sends its state, connected |
| 05 Battery OK | no drone reports a low battery |
| 06 Connection with camera feed | camera pictures arrive. Mocap: every drone has a position |
| 07 Stable position fix | each position moves less than 2 cm over 3 s (3D rms from the mean; `checklist.jitterCm` in `config.js`). If a drone still moves more after 8 s, the page asks whether that error is acceptable: **Accept and continue** passes the step, **Hold** stops the run there. A lost position still fails. Once the step has passed it fails again only above 3 cm (`jitterHoldFactor`: a reading at the limit does not flip it) and only after that lasted 1.5 s (`jitterKeepS`: a late message or a short gap in the positions does not drop it) |
| 08 Fail safe test | **manual** (see below) |
| 09 Abort test | automatic (see below) |

**Fail safe test** is only your tick. It stands for: you have checked what happens when a link is lost (the controller
raises `LINK_LOST` or `ODOM_LOST` and lands the drone; magisros releases the sticks after `rpty_timeout`). The page
cannot cut a link, so it tests nothing.

**Abort test.** Press **Arm and abort**. **The motors spin.** The page sends `ARM`, waits until every drone reports armed
(6 s), waits 2 s, sends the abort (as **Abort** All) and passes when every drone reports disarmed and the controller has
left the armed state (5 s). It sends nothing unless the swarm is in pre-flight with every drone linked and disarmed. If
the drones do not arm it aborts anyway and fails. Reset, or closing the page, aborts. If a flight is commanded while it
runs, it sends nothing more and says so. The controller refuses `ARM` for a drone outside its arena. If the connection
drops during the test the page cannot disarm: use the `KILL` pane of `./docker/scripts/swarm_commands.sh`.

Beside the checklist: a card per drone (link, attitude, battery), the arena size, linked and armed counts (live), the
camera picture, and:

| Tile | Where it comes from |
|---|---|
| Device | the network adapter the laptop that runs `./run.sh` uses to reach the first drone's address in `config/drones.yaml` (`ip route get`); "Simulation" in Gazebo |
| Link quality | share of the last 10 s with drone state messages, average over all drones (a silent drone counts as 0 %) |
| Band | the frequency of the Wi-Fi that adapter is joined to (`nmcli`); "Wired" for a cable. It is the **laptop's** link: the drones' own radio cannot be read |

Device and Band are asked from the web server every 3 s (`/api/link`). **Abort** is in the header of every screen (also the report and the start screen), and after one abort it is aimed at
all drones again. Arm stays off until the checklist has passed in this session; after a flight it must be done again.
Takeoff and Land are on the flight screen only. The flight view opens by itself when the swarm is armed from the controller laptop (not during
the abort test). The logo is "home".

## Flight screen

| Panel | Content |
|---|---|
| Header | round, phase bar with progress, one line with the running command, controller warnings and what comes next, **See report**. The formation phase reads **Formation: Circle** or **Formation: Line** once one is commanded |
| Large view and two small ones | swarm from above, camera, perspective view; click a small view (or press Enter on its swap icon) to make it large |
| Perspective view | drag to rotate (snaps to 15° steps), wheel or − / + to zoom 70–250 %, **Reset**. Dragging a small view does not swap it |
| Drone cards | battery, state, position, attitude; click one to graph that drone, click it again or **Drone swarm** for all |
| Graphs | the last 10 s, for one drone or the whole swarm (mean and range). Choose **Position** (x, y, z), **Velocity** (x, y, z) or **RPY** (roll, pitch, yaw): one graph each |

The phase bar shows progress for formations (controller stage), waves (time) and landing (height). Pre-flight, arming and
take-off show a plain segment.

| Colour | Meaning |
|---|---|
| Green / white | fine |
| Amber | frozen move group, collision braking, retreating, wall or pyramid limit, low battery (decided by the controller); off path by more than 15 cm (not while taking off or landing), outside the fence by more than 1 cm in x / y or above its top, data older than 0.2 s, roll or pitch over 10°, camera below 3 frames per second (decided by the page); no signal from the controller |
| Red | fault or kill, two drones too close so that both land (controller), link lost, crash, signal loss, disarmed while flying, no data for more than 1 s, camera picture lost for 2 s; in the vision test, a drone that is armed |
| Grey | not connected, or nothing received yet |

**Retry feed** on a lost camera picture only subscribes to the camera again.

## Flight report

**Flights and rounds.** A *flight* is one recording, from ARM until the swarm is down; the report shows the last one, and a
list in its header picks an older one when there are several (by time and SIM / HW). A flight is made of **rounds**, one after the other, with no time between them:

| Round | From | Until |
|---|---|---|
| 1: arm, take-off, hover | ARM | the first command given in hover |
| one per **command given in hover** (a formation, a wave, a go to) | that command | the next command given in hover. What it made the swarm do belongs to it: the formation, a wave queued behind it, the hover that follows |
| last: landing | the LAND command | the swarm is down |

A command given while the swarm is busy (a wave typed during a formation) and `STOP` belong to the round that runs.
Example: arm, take-off, hover, `FORMATION 3 circle`, `WAVE`, `FORMATION 3 line`, `LAND` makes five rounds: *Arm, take-off,
hover*, *Circle formation*, *Wave*, *Line formation*, *Landing*. The commands are those on `/swarm/command`, typed on the
page or in the terminal. Without any (the page was not connected to the topic) the states say where a round begins.

The **round buttons** of the report (**All rounds**, then one per round) show the whole flight or one round: the verdict, the cards, the replay, the flight view, the paths
and the error graphs then cover that round only (the overview below stays the whole flight). The limits count from hover
until the swarm lands, so round 1 is judged on its hover part and the landing round not at all. The header of
the flight screen does not show rounds: they are for the report. Its header names the phase (Hover, Formation: Circle, ...), in red when a
flight was aborted or the controller is lost, grey before take-off. A flight that was aborted in the air has no landing round.

A flight is recorded **from ARM until every drone is down**; arming and disarming without a flight is not kept. **The page
records the flight itself, from what it receives:** keep it open and connected from before ARM until landing. The last 8
flights stay in that browser, also after a reload. Flights stored by version 2 open too, without the armed time, command
markers and velocity graphs. **Export PDF** opens the browser's print dialog.

From top to bottom: verdict, spatial replay and drone flight view (both in 3D; the flight view is time × height × speed),
the result cards with **separation bounds** across the full width (background and line take the colour of the pair of
drones that is closest; a pair takes over once it is 1 cm closer for 0.3 s), **flight overview** (set point against the
controller's position and velocity over the whole flight, with phases, commands and the rms per phase) and **formation
error over time**. **Save data** keeps the recording as a JSON file; the header of the report says whether the flight was
SIMULATION or PHYSICAL DRONES (every flight button too).

**Formation error over time** has one block per round, with a vertical line where the drones reached hover and where a
wave began. Each block shows the distance from the set point and roll, pitch and yaw, one line per drone. Click an error
graph to move the replay there.

The cards cover the time from reaching hover until landing starts.

| Card | Measured | Fails when |
|---|---|---|
| Average RMS error | root-mean-square distance of each drone from its set point; the big number is the average of the drones | a drone's rms is above 8 cm (`report.rmsCm`) |
| Wave sync | during a wave: the delay that lines each drone's height up best with its set height | the lag is ever more than 150 ms |
| Separation | distance between the closest two drones | closer than the controller's own limit (`too_close.d_stop`, 0.28 m now) |

The flight, or the round shown, is **FAILED** if a limit is exceeded or a drone had a fault in flight (also a proximity landing) or was aborted.
The limits are in `web/js/config.js` (`report`). The 0.50 s and 150 ms limits come from the design; check that they suit
your drones. The wave lag needs at least 2 cm of set height movement.

In the flight overview, hatched bands mean no data, a log that ends early or no set point. A red band means the raw
camera position and the estimate differ by more than 10 cm for 0.5 s (a page value, `LOG` in `web/js/metrics.js`, not
tuned on real data); mocap rounds have no raw camera path. Commands typed at the controller's own console or run by its
script are not on `/swarm/command`, so they get no marker.

## Where it differs from the design

The design shows some things the drone system does not provide. They are replaced by what is really known:

| Design | Page |
|---|---|
| Radio 01, CH 14, 2.4 GHz | the laptop's network adapter and Wi-Fi band, and link quality from the drone state messages |
| Accuracy 99% | position **jitter** on the ground, **error** to the set point in flight, both in cm |
| Next waypoint | **Set point**: the point the controller steers to now (it publishes no waypoints) |
| Geofence 3 × 3 m | the controller's real limits from `safety.yaml` / `mission.yaml` (arena, geofence pyramid), drawn inside the room; a geofence that lies outside the room moves the pictures to it |
| Positions 0 to 3 m from a corner | controller coordinates, origin at the floor centre |
| "Start swarm" starts the routine | opens the flight view only |
| CAM 01, 40 fps, 1280×720 | the real camera name, the rate the page receives (5 fps at most) and its size |
| Operator GCS-01 | a fixed name in `config.js` (`operator`) |
| 0.15 m separation limit | the controller's limit |
| Geo-fence and drone-ID checklist steps | left out |
| Reconnect / Retry / Relink repair the fault | they only run the page's check again |
| Fail safe test passes by itself | manual |
| No Abort on pre-flight, no command line in flight, dark only | Abort, the command line and the light theme are kept; the drift correction card and section of the design are left out (removed on request) |
| "EKF" in the flight overview | "the controller's estimate" |

## What changes with the experiment

| | Gazebo | Real camera | Real mocap | Vision test |
|---|---|---|---|---|
| Positions come from | simulated camera + filter | camera + filter | mocap | camera + filter |
| Camera | simulated camera ("SIM CAM") | roof camera | "No camera in this use case" | roof camera |
| Screens | all three | all three | all three | flight view only, nothing flies |
| Second path in the views | desired path | desired path | desired path | the drone's mocap body |
| Progress bar | flight steps | flight steps | flight steps | Mocap, Camera, Drone, Filter, Compare |
| Buttons | all commands, Abort | all commands, Abort | all commands, Abort | Abort only |
| Raw camera path in the report | yes | yes | no | — |

## Boundaries

The page asks the **running controller** for its parameters (`get_parameters`) once it is there and again after it
restarted, and shows what it really holds the drones inside, at the height they fly at:

| Boundary | Shown as |
|---|---|
| Camera view | the picture of the roof camera shrunk by `margin_px`, seen from the camera: an area that narrows with height (dashed amber on the map and in 3D), size in the **Held area** tile. Only held if the controller loaded the camera pose |
| Arena geofence, pyramid | only controllers that have them |
| Arming area | the arena of the controller: the drones must stand inside it to arm; it is no fence in flight |

If nothing is held (for example the Gazebo use case, where `make controller` gets no camera file) the tile reads **none**
in amber and the pre-flight note says so. Until the controller has answered, nothing is claimed.

## Settings

| Where | What |
|---|---|
| `web/js/config.js` | topic names, camera frame rate, redraw rate, amber limits, checklist jitter limit, report limits, operator name |
| drone repo `config/swarm/mission.yaml`, `config/safety/{safety,arena}.yaml` | arena, geofence pyramid and safety limits, copied into `web/js/limits.js` at each `./run.sh` |
| drone repo `config/localization/localization_eval/eval.yaml` | vision test: mocap topics and body offset, copied into `web/js/setup.js` |
| `ROS_DOMAIN_ID` | default: that of the running experiment, else 21 |
| `CAMERA_WIDTH`, `CAMERA_FPS` | simulated camera on the page: default 960 and 5 |
| `WEB_PORT`, `ROSBRIDGE_PORT` | default 8000 and 9090 |
| `GATE_TIMEOUT`, `SPACING`, `SKIP_DOMAIN_CHECK`, `MODE`, `TOF`, `MARKER_CM` | set before `./run.sh`: passed on to `docker/scripts/swarm_up.sh` through the tmux session |

`setup.js` and `limits.js` are written by `./run.sh`; do not edit them. Reload the page after changing a file.

## Testing

`./run.sh test` runs the page logic tests (state from the controller's log, checklist and abort test, recording, report
numbers, command popups, start screen) and the launcher tests (request checks, order of the steps, stop, the console
pane).

Version 4 with the start screen, 1 December 2026, headless Chrome on the laptop with real mouse clicks:

| What | How |
|---|---|
| Whole flight from the page, 4 drones | Gazebo without window, ROS domain 77: start, checklist with abort test, Arm, Takeoff, circle, line, Go to, Land, report, double-click Abort while armed, Arm again, Stop swarm. All 114 state-change lines of the controller reached the page |
| Waves and Stop, 2 drones | Gazebo **with** window: circle, line, wave on the line, Stop, Land (a circle wave needs 3 drones: refused by the controller) |
| One drone; console restarted and **Connect**; `./run.sh stop` | the running controller was not restarted |
| Popups, double clicks, keyboard, Abort question, start screen | demo data, 1920 to 390 px |
| Requests to start or stop from the network address or another web site | refused |

**Not tested:** any real use case or the vision test from the start screen, a second PC, Firefox, touch screens.

Seen in the 4-drone runs (controller and simulation, not the page): Takeoff ends on its 30 s timeout and goes to hover,
because all drones must be within 10 cm at the same time for 2 s while they hover 5 cm high and bob; short odometry
gaps (0.31 s, limit 0.30 s) on all drones at once can abort a formation move, after which Wave is refused.

2 December 2026, with the boundaries, the safety changes and the report without drift correction: unit tests, demo data in
headless Chrome (popups, double clicks, every screen at 1920 to 390 px, lost controller, events), a controller alone with
the simulated camera file (the page read its parameters and drew the held view), and a live Gazebo run with two drones:
start from the page, checklist, Arm and Takeoff by Send, the report with Abort in flight, the controller stopped while
hovering (the page marks it lost, Land stays on), double-click Abort, Stop unlocks, Stop.

**Not tested:** real drones, mocap, the vision test, a second PC, Firefox, touch screens, four drones live since these
changes, the held camera view in a live flight (the Gazebo use case runs without a camera pose).

Before flying real drones, with **propellers off**: run the abort test and check that every drone arms and disarms; press
Abort on the page, for all drones and for one; repeat with the controller stopped. Then move each drone by hand and check
its position and camera box on the page.

## Problems

| Symptom | Fix |
|---|---|
| "Not connected to rosbridge" | is `./run.sh` running? same network? firewall rule? |
| "The swarm controller is not running" | read the controller pane; started by hand: `./docker/scripts/swarm_controller.sh`, same ROS domain |
| A step on the start screen turns red | read its pane (`Ctrl-b z` to enlarge it), then **Stop swarm** and **Start** again |
| Start is greyed out | open the page on the laptop at `http://localhost:8000`; if a swarm already runs, **Connect** or stop it |
| "Not shown on this page: drone N" | stop the console, start it again, reload |
| Drones stay "No link" / "No data" | wrong ROS domain or drone list: start the experiment first, then `./run.sh` |
| The same after the laptop slept or changed network | restart the experiment and the console |
| Gazebo: "Waiting for the camera" | `docker logs drona-web2-camera` |
| The page shows old states (a drone stays "Taking off" or "Killed") | the bridge image is old: `./run.sh build`, then start again |
| Gazebo: `ODOM_LOST` faults | the laptop is overloaded: open the page on another PC, close other programs |
| Takeoff or Land is greyed out | the swarm is not in a state that allows it (see [What the page sends](#what-the-page-sends)) |
| No flight in the report | the page must receive the flight from take-off to landing |
| "Port 8000 is in use" | a `./run.sh` of any version is already running |
| A newly started ROS program receives nothing after something was force-stopped | `./docker/scripts/swarm_up.sh stop` and `./run.sh stop`, then start again |
| Old page after an update | reload with `Ctrl-Shift-R` |

## Files

```
run.sh                   build / tmux console / stop / console only / demo / test
tools/launcher.py        runs the swarm scripts for the start screen
tools/topic_board.py     the topic checklist of swarm_up as JSON, for the start screen
tools/panes.sh           what runs in the three script panes
tools/screen.py          the console pane: pinned links, log
docker/                  rosbridge image; it talks UDP only (fastdds_udp.xml)
tools/sync_setup.py      writes web/js/setup.js: experiment, drones, topics, ROS domain
tools/sync_limits.py     writes web/js/limits.js from the controller's YAML files
tools/camera_relay.py    simulated camera: raw pictures -> small JPEG pictures
tools/serve.py           web server
web/index.html           pre-flight and flight screens (one marked section each), dialog (the report is built by report.js)
web/css/style.css        shared: fonts, colours, components, camera picture, 3D look
web/css/preflight.css, flight.css, report.css    the layout of each screen
web/js/config.js         settings
web/js/ros.js            rosbridge client
web/js/boundaries.js     what the running controller holds the drones inside (asked from it)
web/js/model.js          state, reading the controller log, status rules
web/js/checklist.js      the pre-flight steps
web/js/launch.js         the start screen (web/css/launch.css)
web/js/commands.js       the commands: popup fields, the line sent, when it is offered
web/js/commandbar.js     the command buttons and their popup
web/js/recorder.js       records rounds and keeps them in the browser
web/js/metrics.js        the report numbers
web/js/draw.js, charts.js    drawing helpers (components, attitude indicator, 3D) and graphs
web/js/feed.js, views.js     the camera picture; the swarm from above and in perspective
web/js/preflight.js, flight.js, report.js    the three screens
web/js/app.js            connection, screens and buttons
web/js/demo.js           demo data; demo-faults-*.js: the sample faults of each screen
web/assets/fonts/        Roboto (letters), JetBrains Mono (digits); licences included. Inter and IBM Plex Mono are no longer used
tests/                   node tests
```


## Theme (light / dark) and layout

The layout follows the window: on a desktop (1180 × 620 or larger) the pre-flight and flight screens fit it; smaller
windows scroll in one column and **Abort** stays fixed in the lower right corner. A small **Light | Dark** switch sits in
the lower left corner. Dark is the default; both themes use Roboto with JetBrains Mono digits. The choice is remembered
per browser (`localStorage`), and `?theme=dark` or `?theme=light` overrides it. Colours: CSS variables in
`web/css/style.css` (`:root` and `:root[data-theme="dark"]`) and the matching palettes in `web/js/draw.js`; keep both in
step. The camera picture stays dark in both themes.
