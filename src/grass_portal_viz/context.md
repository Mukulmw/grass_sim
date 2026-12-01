# Context: RViz2 portal-system visualisation of the GRASS robot (`grass_portal_viz`)

This file explains, for an assistant helping to write the master's thesis, what was built, how it works, how it
was made and what can (and cannot) be claimed from it. All numbers are taken from the code and from logged
test runs on 2026-12-01.

Thesis: "Development of a Low-Cost Robotic Manipulator for Automated Plant Monitoring in Controlled Environment
Agriculture". The thesis built GRASS, a SCARA-type robot that images the plants of **one** growth tray of a
Green Researcher (a climate-controlled growth cabinet with several levels). As an outlook, the thesis proposes a
**portal system** that carries the robot to **every tray of several Green Researchers and all their levels**.
The task description asks for a simulation that demonstrates this "big vision": the robot on a 2D portal,
performing measurements across three vertical levels. This package is that simulation.

---

## 1. What it is (and is not)

- A **kinematic visualisation in RViz2** (ROS 2): joint positions are computed and drawn; nothing is
  simulated physically.
- It shows a floor rail and a lift column (the "portal") moving the GRASS arm along **three Green Researchers**
  and up to **three levels**; at one tray per level the arm moves its camera point over all **20 plant
  positions** of the tray.
- **Not included** (deliberately, out of scope): Gazebo or any physics, dynamics, motor/drive models,
  MoveIt or motion planning libraries, run-time collision checking, ros2_control, real camera images, the real
  robot or its firmware/controller. The existing robot code and the package `grass_description` were not
  changed.
- Purpose: figures and a short video for the thesis, and an interactive model to explain the concept.

## 2. Software and files

- Ubuntu 22.04.5, **ROS 2 Humble**, RViz2 11.2.29, rclpy 3.3.22, Python 3.10.12. (The brief targeted ROS 2
  Jazzy; nothing Humble-specific is used, but it was only tested on Humble.)
- Repository `grass_sim` (github.com/Mukulmw/grass_sim), branch `portal-viz`, commits `8c4a930` (package) and
  `fbe8d73` (interaction and recording tool). New package `src/grass_portal_viz/` (ament_python):

| File | Content |
|---|---|
| `urdf/portal_robot.urdf` | portal and robot as one kinematic chain |
| `grass_portal_viz/portal_demo.py` | node `portal_demo`: scene, inverse kinematics, motion planning and playback, commands, click to go, checks |
| `grass_portal_viz/portal_control.py` | node `portal_control`: small Qt control window |
| `launch/portal_demo.launch.py` | starts robot_state_publisher, portal_demo, RViz2, control window (or joint sliders) |
| `config/portal.rviz` | RViz config: white background, three saved views (Overview, Front, Side) |
| `tools/record.py` | records one loop of the demo as a video (GStreamer) |
| `media/` | screenshots and video for the thesis |
| `../../run_portal.sh` | start script in the workspace root |

Run: `~/grass_sim/run_portal.sh` (control window, demo starts paused), `run_portal.sh gui:=false` (plays at
once), `run_portal.sh mode:=sliders` (move all joints with sliders).

## 3. The robot model (from the thesis)

- Joint order **R-P-R**, like the real robot: `j1` revolute at the base, `z_joint` prismatic (vertical),
  `j2` revolute at the elbow. A fixed joint places the camera point `tcp` at the end of link 2; the camera looks
  straight down. (The real camera sits about 70 mm beside the end of link 2; this offset is ignored, as in the
  existing `grass.urdf`.)
- Link lengths **L1 = 0.260 m, L2 = 0.360 m**. Limits: j1 ±120°, j2 ±160°, z_joint 0 … 0.105 m (the real
  travel; the robot's `robot.yaml` still says 0.150 m).
- Visual style copied from the original `grass.urdf`: base cylinder r = 60 mm, 300 mm column, carriage
  80 × 80 × 30 mm that slides on the column (z_joint), links 40 mm wide and 20 mm thick, link 2 drawn 20 mm
  above link 1, camera point drawn as a sphere. Robot orange, portal light blue (as in the thesis figures).
- Thesis task frame: origin on the j1 axis, +Y from the base into the tray, Z up;
  `x = −(L1·sin j1 + L2·sin(j1+j2))`, `y = L1·cos j1 + L2·cos(j1+j2)`. In the URDF the zero pose points along
  the robot base +x axis and positive angles turn counter-clockwise seen from above; the base is mounted with a
  yaw of +90°, so the arm's "into the tray" direction is world +y.

## 4. The portal and the kinematic chain

One URDF contains portal and robot:

`world → rail (fixed) → portal_x (prismatic, along x) → carriage → column (fixed) → portal_z (prismatic,
along z) → lift plate → robot base (fixed, yaw +90°) → j1 → column → z_joint → link 1 → j2 → link 2 → tcp`

- **Rail** on the floor in front of the racks: x = −0.6 … 5.5 m, centred at y = −0.45 m, 0.20 m wide,
  0.06 m high.
- **portal_x** moves a carriage (0.35 × 0.35 × 0.10 m) along the rail; joint value = world x of the j1 axis.
- **Column** 0.12 × 0.12 × 1.90 m on the carriage, 0.25 m to the side (+x) of the robot axis, so it stands
  beside the robot, not in front of the tray.
- **portal_z** moves a horizontal **lift plate** along the column; joint value = world z of the plate top
  (= robot base). The plate reaches from the column to under the robot (y = −0.50 … 0.03 m).
- The j1 axis always lies at world **y = −0.02 m**, i.e. **0.07 m in front of the tray's front edge** and on
  the tray centre line — the robot placement of the thesis.

## 5. The scene (world frame: x along the row, y into the racks, z up; metres)

| Item | Value | Source |
|---|---|---|
| Green Researchers | 3 racks side by side, each 1.60 × 0.70 m, 0.20 m apart (pitch 1.80 m), front face at y = 0.05 | assumed |
| Base cabinet, posts, top | closed cabinet up to 0.66; corner posts 0.04 × 0.04 m up to 1.62; top plate at 1.60 | assumed |
| Levels | 3 per rack, **0.30 m apart**; tray top at z = 0.70, 1.00, 1.30 | spacing: thesis; 0.70: assumed |
| Trays | **0.40 × 0.60 m** (x × y), 0.04 thick, 3 per level, 0.05 m apart; tray t of rack k: x = 1.80k + 0.15 + 0.45t … +0.40, y = 0.05 … 0.65 | size: thesis |
| Plants | **20 per tray**, 4 columns × 5 rows, 0.10 m pitch, 0.05 m to the side edges and 0.10 m to front/rear edges; numbered row by row from the front, left to right (n = 4·row + col + 1); drawn as cylinders r 0.035, h 0.06 | thesis |
| LED panels | one above each tray, 0.38 × 0.58 × 0.02 m, underside 0.27 m above the tray top | assumed |

So the scene has 3 × 3 × 3 = 27 trays and 540 plant positions. With the thesis placement, the plant centres in
the task frame are x ∈ {−0.15, −0.05, 0.05, 0.15} m and y ∈ {0.17, 0.27, 0.37, 0.47, 0.57} m.

**Assumed dimensions changed during development** (the brief allowed this "so that the scene looks right"): the
first version used the brief's assumed rack (1.45 m wide, 1.65 m pitch, front face at y = 0). A clearance check
showed that the robot would then cut through the rack posts: (a) the robot base (radius 0.06 m around
y = −0.02, reaching y = +0.04) passed through the front posts (y = 0 … 0.04) on every portal move, and (b) link 1
plus the elbow housing (0.285 m reach) swept through the side posts, which were only 0.21 / 0.26 m from the j1
axis at the outer trays. The rack front was therefore moved to y = 0.05 (flush with the tray fronts) and the
racks widened to 1.60 m with 0.15 m side margins (posts 0.31 m from the j1 axis). Tray size, plant grid, robot
offset and level spacing — the thesis values — are unchanged.

## 6. How the simulation works

### 6.1 Nodes and data flow

- `robot_state_publisher` reads the URDF and turns joint values into TF frames.
- `portal_demo` publishes `/joint_states` (portal_x, portal_z, j1, z_joint, j2) at **30 Hz**, the static scene
  as a latched MarkerArray (`/portal_viz/scene`) and live markers (`/portal_viz/live`). It reads commands from
  `/portal_demo/command`, clicked points from `/clicked_point`, and publishes its state on `/portal_demo/status`.
- `portal_control` is the control window; it only sends commands and shows the status.
- RViz2 draws the robot (RobotModel) and the markers.
- All robot geometry used by `portal_demo` (link lengths, offsets, mounting, joint limits) is **read from the
  same URDF** at start-up, so the computed motion and the drawn robot cannot disagree.

### 6.2 Heights

From the URDF: the camera point is 0.2925 m above the plate top when z_joint is in the middle of its range
(52.5 mm). The plate heights are chosen so that the camera is **0.150 m above the tray top** while imaging:
plate top (portal_z) = 0.5575 / 0.8575 / 1.1575 m for levels 1 / 2 / 3. Resulting vertical clearances: link 1
underside 60 mm above the plant tops, camera sphere 72 mm above them, highest link (z_joint 99.75 mm during
fold/unfold) 63 mm below the LED panels.

### 6.3 Inverse kinematics

For a plant at world (x, y) the target is transformed into the robot base frame (u, v) and solved with the
standard planar two-link IK:
`cos j2 = (u² + v² − L1² − L2²) / (2·L1·L2)`, `j2 = ±acos(...)`,
`j1 = atan2(v, u) − atan2(L2·sin j2, L1 + L2·cos j2)`.
Both elbow solutions are computed; those inside the joint limits are kept and the one closest to the current
arm pose is used (fewest elbow flips). All 540 plant positions are reachable. Because of the ±120° limit of j1,
the two front-row plants near the centre line can only be reached with one specific elbow each, so the arm
flips its elbow once per tray (between plants 2 and 3).

### 6.4 Motion

Every motion is a straight line in joint space with **cosine ease-in/out** (smooth start and stop). Motions
are planned from the robot's current pose when they start (not as one fixed precomputed timeline), which is
what allows pausing, stepping and click-to-go. To go to a plant on another tray the planner adds:

1. **Fold**: first to a *retract pose* (camera point 0.20 m in front of the j1 axis, same elbow as before),
   then to the **transport pose** j1 = ±115°, j2 = ±155° (link 2 folded back over link 1, camera point at
   y = −0.13 m, i.e. outside the rack), z_joint 99.75 mm.
2. **Travel** with portal_x (0.55 m/s), then **lift or lower** with portal_z (0.20 m/s); the arm stays folded.
3. **Unfold** to the retract pose of the new tray.
4. **Plants**: move to each plant (at least 0.6 s, longer for large arm moves at 2.5 rad/s) and pause 0.3 s
   (z_joint 52.5 mm while imaging).

Why the retract pose: a direct joint-space fold from a far plant swung link 2 (0.64 m reach) sideways through a
rack post. Plant ↔ retract is a short move inside the tray, and retract ↔ transport pose only rotates the
nearly folded arm (radius ≤ 0.29 m < 0.31 m to the posts).

### 6.5 Demo sequence (one cycle 96.9 s at 1× speed)

| Station | Green Researcher | Level | Tray | portal_x | portal_z |
|---|---|---|---|---|---|
| 1 | 1 | 1 (bottom) | 1 (left) | 0.35 m | 0.5575 m |
| 2 | 2 | 2 (middle) | 2 (middle) | 2.60 m | 0.8575 m |
| 3 | 3 | 3 (top) | 3 (right) | 4.85 m | 1.1575 m |

So all three Green Researchers and all three levels appear. At each station the arm visits the 20 plants in
serpentine order **1-2-3-4, 8-7-6-5, 9-10-11-12, 16-15-14-13, 17-18-19-20**, then folds and the portal moves on;
after station 3 it returns to station 1 and the loop repeats. This follows the thesis sequence figure: fold →
move the portal (travel and lift) → run the tray routine → next tray. (The figure's steps "image reference
markers and correct the offset" and "store images with facility, level, tray, plant and time" are not
modelled; the simulation has no camera images.)

### 6.6 Visual feedback

- The tray being served is drawn **orange**.
- The plant under the camera turns **yellow** during the pause; visited plants turn **blue** for the rest of
  the loop.
- A thin **yellow line** from the camera point straight down to the plant shows the camera's view.
- A **text** above the scene, e.g. `Green Researcher 2 | Level 2 | Tray 2 | Plant 7`, or
  `next: Green Researcher 3 | Level 3 | Tray 3 | travelling`.

### 6.7 Interaction

- **Control window**: Play/Pause, Next plant, Next station, Restart, speed 0.25× … 4×. With the window the
  demo starts paused.
- **Click to go**: with RViz's *Publish Point* tool the user clicks any plant (or the tray next to it) of any
  Green Researcher, level and tray; the robot folds, travels, lifts, unfolds, images that plant and stays there.
  Play continues the demo where it stopped. Clicks elsewhere are ignored.
- **Slider mode**: all five joints by hand (joint_state_publisher_gui), for still images.
- Commands can also be sent as ROS messages, e.g.
  `ros2 topic pub --once /portal_demo/command std_msgs/msg/String "{data: next_station}"`.

## 7. Verification (the checks required by the brief)

The node logs these while it runs and prints a summary per loop. Results of a full loop at 1× (repeated several
times with the same result):

| Check | Result |
|---|---|
| 1. Build and start | `colcon build` succeeds; the launch starts without errors; Ctrl-C shuts all nodes down cleanly |
| 2. Camera point over each plant | for every plant, `tcp` is looked up in `world` via **TF** (i.e. through the URDF chain, independently of the planner's own maths) during the pause: horizontal error **0.000 mm** for all 60 plants (limit 2 mm); **no plant out of reach** |
| 3. Joint limits | **0 violations**; ranges used: j1 −115 … 115°, j2 −155 … 155°, z_joint 52.5 … 99.75 mm |
| 4. Arm folded during portal moves | camera point y ≤ **−0.130 m** (outside the rack) during all travel and lift motions |
| 5. No cutting through scene objects | checked visually in the side view, plus an offline plan-view clearance check of the arm, robot base and lift plate against the full-height rack posts over the whole sequence: demo loop: arm ≥ **29.6 mm**, robot base ≈ **10 mm** while passing the front posts during travel; click-to-go at the four outer trays (every start pose × every plant, plus the fold to another tray, 38 × 21 moves per tray): arm ≥ **29.5 mm**; no penetration anywhere; vertical margins see 6.2 |

Note: the TF check needs about 0.1 s at a plant, so it is only complete at 1× speed.

## 8. How it was made (development history)

1. **Requirements**: a written brief with four concept figures (front view of the portal and racks, side view
   of one level, the per-tray sequence, the tray layout with the 20 plant positions).
2. **Reuse**: the existing `grass_sim` workspace was inspected (`grass_description` with `grass.urdf`, the
   kinematics-check tools). The robot visuals were copied (not modified) into a new URDF in the original
   `grass.urdf` style, with the real joint order (R-P-R), link lengths and limits.
3. **First version**: URDF with portal and robot, a demo node with a precomputed looping timeline and planar
   IK, scene markers, launch file and RViz config; checks of the brief built into the node.
4. **Problems found and fixed**:
   - RViz2 (Humble) draws spaces in 3D text about four letters wide → words in the status text are separated by
     tabs.
   - The clearance check (6.4 / section 5) found the robot cutting through rack posts → rack dimensions
     changed (assumed values only) and the fold/unfold routed through the retract pose.
5. **Interaction**: the fixed timeline was replaced by on-the-fly planning from the current pose, which made
   pause/step/speed and click-to-go possible; a separate Qt window sends commands.
6. **Media**: screenshots from RViz with a config showing only the 3D view; the video is recorded with
   GStreamer (`tools/record.py`, H.264 MP4 and VP8 WebM), because no screen recorder was installed at first.

## 9. Media for the thesis (`src/grass_portal_viz/media/`, white background, 1870 × 908 px)

| File | Shows | Possible caption |
|---|---|---|
| `portal_overview.png` | perspective from front-left: the whole row of three Green Researchers, rail and lift column; robot at Green Researcher 3, level 3, tray 3, over plant 10; visited plants blue | Kinematic simulation of the portal concept: the GRASS robot serves three Green Researchers with three levels each. |
| `portal_front.png` | front view of the row; robot at Green Researcher 2, level 2, tray 2, plant 9, beside the lift column | Front view: the linear axis moves the robot along the row, the lift axis to the levels. |
| `portal_side.png` | side view of one rack; arm stretched to a rear plant (plant 20) with the camera line, LED panel above, robot on the lift plate in front of the rack | Side view: the arm reaches from the lift plate in front of the rack to the plants of one level. |
| `portal_demo.mp4` / `.webm` | one demo loop (86 s): all three stations, serpentine plant visits, folding, travel and lift | Animation of the complete measurement loop. |

Figures can be reproduced with `run_portal.sh hold_station:=<1-3> hold_plant:=<1-20>` and the saved views.

## 10. Limitations (state them when discussing the simulation)

- Purely **kinematic**: no masses, forces, acceleration limits of the real drives, vibrations or positioning
  errors; the "0.000 mm" error only shows that the model's kinematics are consistent, not the accuracy of the
  real robot or of a real portal.
- **No collision checking** at run time; the absence of collisions was verified offline for the rack posts
  (plan view) and by height margins for plants and LED panels. Self-collision is not considered.
- Rack, cabinet, LED and gap dimensions are **assumed**, not measured Green Researcher dimensions.
- The camera offset (≈ 70 mm) is ignored; the camera point is the end of link 2.
- The portal (rail, carriage, column, lift plate) is a concept, not a designed mechanism; speeds (0.55 m/s
  travel, 0.20 m/s lift) are illustrative.
- The demo visits one tray per level (three trays); click-to-go shows that all 27 trays / 540 plant positions
  are reachable with the same placement rule.
- Image acquisition, reference-marker offset correction and data storage are not simulated.
