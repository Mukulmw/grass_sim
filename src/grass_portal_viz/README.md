# grass_portal_viz

Kinematic RViz2 visualisation of the thesis outlook: the GRASS robot on a 2D portal that carries it along three
Green Researchers and up to their three levels; at one tray per level the arm visits the 20 plant positions.
No physics, no collision checking, no MoveIt, no Gazebo. The real robot, `~/GRASS` and `grass_description` are
not touched (the arm is copied into `urdf/portal_robot.urdf`).

## Build and run

```bash
cd ~/grass_sim
source /opt/ros/humble/setup.bash          # or jazzy
colcon build --packages-select grass_portal_viz
source install/setup.bash

ros2 launch grass_portal_viz portal_demo.launch.py                    # scripted demo, loops (~97 s)
ros2 launch grass_portal_viz portal_demo.launch.py mode:=sliders      # joint sliders for still images
ros2 launch grass_portal_viz portal_demo.launch.py hold_station:=3 hold_plant:=10   # demo frozen at a plant
```

RViz: Views panel -> Overview / Front / Side (saved views). White background, TF display off.

## Files

| File | Content |
|---|---|
| `urdf/portal_robot.urdf` | world -> rail -> `portal_x` -> carriage -> column -> `portal_z` -> lift plate -> robot base (yaw +90 deg) -> `j1` -> `z_joint` -> `j2` -> `tcp` |
| `grass_portal_viz/portal_demo.py` | node `portal_demo`: scene markers, IK, demo timeline, checks |
| `launch/portal_demo.launch.py` | robot_state_publisher + portal_demo + RViz (+ joint_state_publisher_gui in `mode:=sliders`) |
| `config/portal.rviz` | RobotModel, MarkerArray `Scene` (transient local) and `Live`, three saved views |
| `media/` | screenshots and the recording |

Topics: `/joint_states` (portal_x, portal_z, j1, z_joint, j2, 30 Hz), `/portal_viz/scene` (static scene,
transient local), `/portal_viz/live` (served tray orange, plant under the camera yellow, visited plants blue,
camera line, status text). Parameters of `portal_demo`: `animate` (false = scene only, used by the slider mode),
`hold_station`, `hold_plant`.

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

## Demo sequence (one loop 96.8 s)

Stations: GR 1 / level 1 / tray 1, GR 2 / level 2 / tray 2, GR 3 / level 3 / tray 3 (`portal_x` 0.35, 2.60, 4.85).
At each station: travel with `portal_x`, then lift with `portal_z` (arm folded), unfold, visit plants
1-2-3-4-8-7-6-5-9-10-11-12-16-15-14-13-17-18-19-20 (>= 0.6 s per move, 0.3 s pause), fold; finally return
to GR 1. Cosine ease-in/out on every segment.

- Transport pose: j1 = +-115 deg, j2 = +-155 deg (link 2 back over link 1), z_joint 99.75 mm; tcp at y = -0.13.
- Fold and unfold pass through a retract pose (tcp 0.20 m in front of the j1 axis, same elbow as the plant
  before/after it). Plant <-> retract is a short move inside the tray, retract <-> transport pose only turns the
  nearly folded arm (radius <= 0.29 m), so the arm never swings through a post.

## Checks (brief, Section 8)

`portal_demo` logs them while it runs and prints a `LOOP n SUMMARY` line at the end of every loop.

1. `colcon build` and the launch start without errors; Ctrl-C shuts down cleanly.
2. For every plant, `tcp` is looked up in `world` via TF during the pause: horizontal error 0.000 mm for all 60
   plants (limit 2 mm); no plant out of reach (an unreachable plant would be logged and skipped).
3. Joint limits: 0 violations. Ranges used: j1 -115 ... 107.1 deg, j2 -155 ... 152.3 deg, z_joint 52.5 ... 99.75 mm.
4. During portal moves the arm is folded: max tcp y = -0.130 m.
5. Look in the Side view. In addition, a plan-view check over the whole timeline (arm, base, lift plate vs. the
   full-height posts) gave a minimum clearance of 29.6 mm for the arm and ~10 mm for the robot base passing the
   front posts during travel; links stay between plant tops and LED panels (see the clearances above).

## Media

`media/portal_overview.png` (station 3, plant 10), `media/portal_front.png` (station 2, plant 9),
`media/portal_side.png` (station 3, plant 20, camera line), 1870 x 908 px, white background;
`media/portal_demo.mp4` (one full loop, Overview view, H.264, 25 fps, 98 s) and the same video as
`media/portal_demo.webm` (VP8). Ubuntu's default player needs `gstreamer1.0-plugins-bad` for the MP4 (H.264);
the WebM plays without it, VLC plays both.
Made with `hold_station`/`hold_plant`, an RViz config showing only the 3D view (docks removed) and
GStreamer `ximagesrc` on the RViz window.

Note (RViz2 Humble): a space in a TEXT_VIEW_FACING marker is drawn about four letters wide, so the status text
uses tabs between words.
