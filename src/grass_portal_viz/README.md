# grass_portal_viz

Kinematic RViz2 visualisation of the thesis outlook: the GRASS robot on a 2D portal that carries it along three
Green Researchers and up to their three levels; at one tray per level the arm visits the 20 plant positions.
No physics, no collision checking, no MoveIt, no Gazebo. The real robot, `~/GRASS` and `grass_description` are
not touched (the arm is copied into `urdf/portal_robot.urdf`).

## Build and run

```bash
~/grass_sim/run_portal.sh                                  # sources ROS, rebuilds if needed, starts the demo
~/grass_sim/run_portal.sh gui:=false                       # no control window: the demo plays right away
~/grass_sim/run_portal.sh mode:=sliders                    # joint sliders for still images
~/grass_sim/run_portal.sh hold_station:=3 hold_plant:=10   # skip ahead to a plant of the demo, paused
```

or by hand: `source /opt/ros/humble/setup.bash` (or jazzy), `colcon build --packages-select grass_portal_viz`,
`source install/setup.bash`, `ros2 launch grass_portal_viz portal_demo.launch.py [args]`.

RViz: Views panel -> Overview / Front / Side (saved views). White background, TF display off.

## Interaction

- **Control window** ("GRASS portal demo", stays on top): Play/Pause, Next plant, Next station, Restart and a
  speed slider (0.25x ... 4x). With the window the demo starts paused (`autostart:=true` to start playing).
- **Click to go**: choose **Publish Point** in the RViz toolbar and click a plant (or the tray next to it). The
  robot folds, travels, lifts, unfolds and images that plant, then stays there; click the next plant, or press
  Play to continue the demo where it left off. Clicks on anything else are ignored.
- The same commands without the window: `ros2 topic pub --once /portal_demo/command std_msgs/msg/String
  "{data: next_station}"` (play, pause, toggle, next_plant, next_station, restart, speed <factor>).

## Files

| File | Content |
|---|---|
| `urdf/portal_robot.urdf` | world -> rail -> `portal_x` -> carriage -> column -> `portal_z` -> lift plate -> robot base (yaw +90 deg) -> `j1` -> `z_joint` -> `j2` -> `tcp` |
| `grass_portal_viz/portal_demo.py` | node `portal_demo`: scene markers, IK, motion planning and playback, commands, click to go, checks |
| `grass_portal_viz/portal_control.py` | node `portal_control`: the control window (Qt), sends commands |
| `launch/portal_demo.launch.py` | robot_state_publisher + portal_demo + RViz + control window (+ joint_state_publisher_gui in `mode:=sliders`) |
| `tools/record.py` | records one loop as MP4/MKV/WebM without a screen recorder (see Media) |
| `../../run_portal.sh` | starter script in the workspace root |
| `config/portal.rviz` | RobotModel, MarkerArray `Scene` (transient local) and `Live`, three saved views |
| `media/` | screenshots and the recording |

Topics: `/joint_states` (portal_x, portal_z, j1, z_joint, j2, 30 Hz), `/portal_viz/scene` (static scene,
transient local), `/portal_viz/live` (served tray orange, plant under the camera yellow, visited plants blue,
camera line, status text), `/portal_demo/command` and `/portal_demo/status` (std_msgs/String),
`/clicked_point` (RViz Publish Point). Parameters of `portal_demo`: `animate` (false = scene only, used by the
slider mode), `autostart`, `hold_station`, `hold_plant`. Launch arguments: `mode`, `gui`, `autostart`,
`hold_station`, `hold_plant`, `rviz_config`.

## Robot (from the thesis, read from the URDF by the node)

- R-P-R: `j1` (base, +-120 deg), `z_joint` (0..0.105 m, real travel), `j2` (+-160 deg); L1 = 0.260 m, L2 = 0.360 m;
  `tcp` at the end of link 2, camera looking down (the 70 mm camera offset is ignored, as in `grass.urdf`).
- Visuals as in the original `grass.urdf`: base cylinder r 60 mm, 300 mm column, carriage 80 x 80 x 30 mm,
  links 40 x 20 mm, link 2 drawn 20 mm above link 1, tcp sphere. The arm slides on the column (z_joint) and the
  zero pose stretches along the base +x axis, which is mounted along world +y (into the tray).
- IK: planar 2-link IK in `base_link` with both elbow solutions; the solution within the limits closest to the
  current pose is used. Link lengths, offsets, mounting and limits come from `robot_description`.

## Scene (world frame: x along the row, y into the racks, z up; metres)

| Item | Value | Source |
|---|---|---|
| Trays | 0.40 (x) x 0.60 (y) x 0.04, 3 per level, 0.05 gap | thesis / brief |
| Plants | 4 x 5 grid, 0.10 pitch, 0.05 to the side edges, 0.10 to front/rear edges; cylinder r 0.035, h 0.06 | thesis |
| Levels | 3, 0.30 apart; tray top z = 0.70, 1.00, 1.30 | thesis (spacing), assumed (0.70) |
| Robot placement | j1 axis on the tray centre line, 0.07 in front of the tray front edge (y = -0.02) | thesis |
| Rack | **1.60** x 0.70, gap 0.20 -> pitch **1.80**; front face at **y = 0.05** | assumed, **changed** (brief: 1.45, 1.65, y = 0) |
| Trays in rack k | x = 1.80 k + **0.15** + 0.45 t ... + 0.40, y = 0.05 ... 0.65 | follows from the rack |
| Base cabinet | z 0 ... 0.645 + level-1 shelf -> 0.66 | assumed (brief 0.66) |
| Posts / top plate | 0.04 x 0.04 up to 1.62 / top plate 1.60 ... 1.62 | assumed |
| LED panels | 0.38 x 0.58 x 0.02, underside at tray top + 0.27 | assumed |
| Rail | x -0.6 ... 5.5, y = -0.45, 0.20 wide, 0.06 high | brief |
| Carriage / column | 0.35 x 0.35 x 0.10 / 0.12 x 0.12 x 1.90, 0.25 to +x of the robot axis | brief |
| Lift plate | y -0.50 ... 0.03 under the robot, cross bar to the column | brief |

Why the rack changed: with the brief's numbers the robot base (r 0.06 around y = -0.02, i.e. up to y = 0.04)
passes through the front posts (y 0 ... 0.04) on every portal move, and link 1 + elbow (0.285 m reach) sweeps
through the side posts, which were only 0.21 / 0.26 m from the j1 axis at the outer trays. With the rack front
at y = 0.05 and 0.15 m side margins (posts 0.31 m from the axis) nothing touches. Tray, plant grid, robot
offset and level spacing are unchanged.

Heights (computed from the URDF at start-up): tcp is 0.2925 m above the plate top at z_joint = 52.5 mm (middle
of the range) -> lift plate top (`portal_z`) = 0.5575 / 0.8575 / 1.1575 m, so the tcp is 0.150 m above the tray
top while imaging. Clearances: link 1 underside 60 mm above the plant tops, tcp sphere 72 mm; highest link
(z_joint 99.75 mm during fold/unfold) 63 mm below the LED panels.

## Demo sequence (one cycle 96.9 s at 1x)

Stations: GR 1 / level 1 / tray 1, GR 2 / level 2 / tray 2, GR 3 / level 3 / tray 3 (`portal_x` 0.35, 2.60, 4.85).
At each station: unfold, visit plants 1-2-3-4-8-7-6-5-9-10-11-12-16-15-14-13-17-18-19-20 (>= 0.6 s per move,
0.3 s pause), fold, travel with `portal_x`, then lift or lower with `portal_z` (arm folded) to the next station;
after station 3 back to station 1. Cosine ease-in/out on every segment. Every motion is planned from the
current pose when it starts, so pausing, stepping and click to go can interrupt the demo at any time (a new
plan starts when the current motion has finished). A loop (and its `LOOP n SUMMARY`) runs from the unfold at
station 1 to the last plant of station 3 (82 s); folding and returning to station 1 start the next loop.

- Transport pose: j1 = +-115 deg, j2 = +-155 deg (link 2 back over link 1), z_joint 99.75 mm; tcp at y = -0.13.
- Fold and unfold pass through a retract pose (tcp 0.20 m in front of the j1 axis, same elbow as the plant
  before/after it). Plant <-> retract is a short move inside the tray, retract <-> transport pose only turns the
  nearly folded arm (radius <= 0.29 m), so the arm never swings through a post.

## Checks (brief, Section 8)

`portal_demo` logs them while it runs and prints a `LOOP n SUMMARY` line at the end of every loop. Run them at
1x: the TF check needs about 3 ticks (0.1 s) at a plant, so at high speed some pauses are too short for it.

1. `colcon build` and the launch start without errors; Ctrl-C shuts down cleanly.
2. For every plant, `tcp` is looked up in `world` via TF during the pause: horizontal error 0.000 mm for all 60
   plants (limit 2 mm); no plant out of reach (an unreachable plant would be logged and skipped).
3. Joint limits: 0 violations. Ranges used: j1 -115 ... 115 deg, j2 -155 ... 155 deg, z_joint 52.5 ... 99.75 mm.
4. During portal moves the arm is folded: max tcp y = -0.130 m.
5. Look in the Side view. In addition, an offline plan-view check (arm, base, lift plate vs. the full-height
   posts) gave: demo loop 29.6 mm for the arm and ~10 mm for the robot base passing the front posts during
   travel; click to go at the four outer trays (every start pose to every plant, and the fold to another tray)
   29.5 mm for the arm. Links stay between plant tops and LED panels (see the clearances above).

## Media

`media/portal_overview.png` (station 3, plant 10), `media/portal_front.png` (station 2, plant 9),
`media/portal_side.png` (station 3, plant 20, camera line), 1870 x 908 px, white background;
`media/portal_demo.mp4` (one loop, made with `tools/record.py`: Overview view, H.264, 25 fps, 86 s) and the same video as
`media/portal_demo.webm` (VP8). Ubuntu's default player needs `gstreamer1.0-plugins-bad` for the MP4 (H.264);
the WebM plays without it, VLC plays both.
Screenshots: made with `hold_station`/`hold_plant`, an RViz config showing only the 3D view (panels removed)
and GStreamer `ximagesrc` on the RViz window.

Recording one loop without a screen recorder (starts the demo paused with only the 3D view, starts the
capture, presses Play and stops at the end of the loop; keep the RViz window uncovered):

```bash
python3 ~/grass_sim/src/grass_portal_viz/tools/record.py                              # media/portal_demo.mp4
python3 ~/grass_sim/src/grass_portal_viz/tools/record.py --view Front --out ~/Videos/front.webm
python3 ~/grass_sim/src/grass_portal_viz/tools/record.py --speed 2 --seconds 30 --out ~/Videos/fast.mp4
```

With OBS instead: Sources -> Screen Capture (PipeWire) -> the RViz window (Wayland), untick "Show cursor".

Notes (RViz2 Humble):
- The RViz title sometimes shows `portal.rviz*` ("modified") a few seconds after the start, although nothing
  was changed; it comes from the RobotModel display (it never appears with that display switched off). If
  RViz then asks to save when you close its window, don't save. Ctrl-C in the terminal does not ask.
- A space in a TEXT_VIEW_FACING marker is drawn about four letters wide, so the status text uses tabs.
