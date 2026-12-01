"""Kinematic demo of the GRASS robot on a portal system (RViz2 only: no physics, no collision checking).

The portal carries the robot along three Green Researchers and up to their three levels; at one tray per
level the arm visits the 20 plant positions. The node

  * publishes the scene (racks, trays, LED panels, plants) once on /portal_viz/scene (transient local),
  * moves the robot on /joint_states at 30 Hz (portal_x, portal_z, j1, z_joint, j2) in cosine-eased segments
    and draws live markers on /portal_viz/live (served tray, plant colours, camera line, status text),
  * plans every motion from the current pose: fold (via the retract pose), travel, lift, unfold, plants,
  * takes commands on /portal_demo/command (std_msgs/String): play, pause, toggle, next_plant,
    next_station, restart, speed <factor>; reports its state on /portal_demo/status (JSON string),
  * sends the robot to a plant clicked in RViz (Publish Point tool -> /clicked_point) and keeps it there,
  * runs the checks of the brief: tcp-vs-plant error via TF, joint limits, tcp y during portal moves.

All robot geometry (link lengths, offsets, mounting, limits) is read from the URDF in the parameter
robot_description, so the IK cannot disagree with what robot_state_publisher draws.

Parameters: robot_description (str); animate (bool, default true; false = scene markers only, slider mode);
autostart (bool, default true; false = wait for 'play'); hold_station / hold_plant (int, default 0; skip
ahead to that plant of the demo and pause there, for screenshots).
"""

import json
import math
import signal
import xml.etree.ElementTree as ET
from collections import deque
from dataclasses import dataclass

import rclpy
from geometry_msgs.msg import Point, PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

JOINTS = ('portal_x', 'portal_z', 'j1', 'z_joint', 'j2')

# ---- scene, world frame, metres ((a) = assumed in the brief, only illustrative) ----
RACKS, LEVELS, TRAYS = 3, 3, 3
# Changed from the brief so that the robot never cuts through a post (see README):
#  * rack 1.60 wide (brief 1.45) with 0.15 m side margins -> the side posts are 0.31 m from the j1 axis,
#    beyond the 0.285 m reach of link 1 + elbow housing;
#  * rack front face at y = 0.05 (brief 0), flush with the tray fronts -> the robot base (r 0.06 around
#    y = -0.02, i.e. up to y = 0.04) passes in front of the posts during portal travel.
RACK_W, RACK_D = 1.60, 0.70  # (a)
RACK_PITCH = RACK_W + 0.20   # (a) 0.20 m gap between racks
RACK_Y0 = 0.05               # (a) front face of the racks
POST, RACK_H = 0.04, 1.62    # (a) corner posts; top plate 1.60..1.62
SHELF_T = 0.015
LEVEL_Z0, LEVEL_DZ = 0.70, 0.30            # tray top of level 0 (a); level spacing (thesis)
TRAY_W, TRAY_D, TRAY_T = 0.40, 0.60, 0.04  # thesis
TRAY_X0, TRAY_PITCH, TRAY_Y0 = 0.15, 0.45, 0.05  # tray t: x = pitch*k + 0.15 + 0.45 t; front edge y = 0.05
CABINET_TOP = LEVEL_Z0 - TRAY_T - SHELF_T   # (a) closed base cabinet up to the level-1 shelf (0.66 with it)
LED_W, LED_D, LED_T, LED_GAP = 0.38, 0.58, 0.02, 0.27  # (a) underside at tray top + 0.27
PLANT_R, PLANT_H, PLANT_PITCH = 0.035, 0.06, 0.10
ROBOT_Y = TRAY_Y0 - 0.07    # j1 axis: 0.07 m in front of the tray front edge (thesis)
TCP_ABOVE_TRAY = 0.15       # tcp height above the tray top while imaging

# ---- demo sequence ----
STATIONS = ((0, 0, 0), (1, 1, 1), (2, 2, 2))   # (rack, level, tray), 0-based
SERPENTINE = (1, 2, 3, 4, 8, 7, 6, 5, 9, 10, 11, 12, 16, 15, 14, 13, 17, 18, 19, 20)
FOLD_J1, FOLD_J2 = math.radians(115.0), math.radians(155.0)  # link 2 back over link 1, tcp at y < 0
RETRACT_R = 0.20            # retract pose: tcp 0.20 m in front of the j1 axis (between transport pose and plants)
Z_IMAGE_FRAC, Z_TRAVEL_FRAC = 0.5, 0.95    # z_joint as a fraction of its range
PLANT_MOVE_T, PLANT_PAUSE_T = 0.6, 0.3     # s
ARM_SPEED = 2.5                            # rad/s, stretches long arm moves beyond PLANT_MOVE_T
UNFOLD_T, FOLD_T = 1.6, 1.5
TRAVEL_SPEED, LIFT_SPEED = 0.55, 0.20      # m/s
RATE = 30.0
SPEED_RANGE = (0.1, 5.0)                    # allowed playback speed factors
CLICK_RADIUS = 0.075        # a click this close (horizontally) to a plant centre selects the plant
STATUS_EVERY = 6            # ticks between status messages (5 Hz)

GREY_RACK, GREY_POST, GREY_TRAY = (0.86, 0.86, 0.86), (0.62, 0.62, 0.64), (0.55, 0.55, 0.55)
LED_YELLOW, GREEN = (1.0, 0.95, 0.55), (0.30, 0.72, 0.25)
ORANGE, YELLOW, BLUE = (0.96, 0.55, 0.18), (1.0, 0.85, 0.0), (0.20, 0.40, 0.90)


def tray_top(level):
    return LEVEL_Z0 + LEVEL_DZ * level


def tray_centre(rack, tray):
    return (RACK_PITCH * rack + TRAY_X0 + TRAY_PITCH * tray + TRAY_W / 2, TRAY_Y0 + TRAY_D / 2)


def plant_xy(rack, tray, n):
    """Plant n (1..20): numbered row by row from the front, left to right; 4 x 5 grid, 0.10 m pitch."""
    row, col = divmod(n - 1, 4)
    cx, _ = tray_centre(rack, tray)
    return cx + (col - 1.5) * PLANT_PITCH, TRAY_Y0 + PLANT_PITCH * (row + 1)


def ease(s):
    s = min(max(s, 0.0), 1.0)
    return 0.5 - 0.5 * math.cos(math.pi * s)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ------------------------------------------------------------------------------------------------
# URDF chain (only what this URDF uses: yaw-only origins, revolute about z, prismatic along an axis)
# ------------------------------------------------------------------------------------------------

@dataclass
class UJoint:
    name: str
    type: str
    parent: str
    child: str
    xyz: tuple
    yaw: float
    axis: tuple
    lower: float = -math.inf
    upper: float = math.inf


class Chain:

    def __init__(self, urdf_xml, tip='tcp'):
        by_child = {}
        for j in ET.fromstring(urdf_xml).iter('joint'):
            org = j.find('origin')
            xyz = tuple(float(v) for v in (org.get('xyz', '0 0 0') if org is not None else '0 0 0').split())
            rpy = tuple(float(v) for v in (org.get('rpy', '0 0 0') if org is not None else '0 0 0').split())
            if abs(rpy[0]) > 1e-9 or abs(rpy[1]) > 1e-9:
                raise ValueError(f'joint {j.get("name")}: only yaw is supported in origins')
            ax = j.find('axis')
            axis = tuple(float(v) for v in (ax.get('xyz') if ax is not None else '1 0 0').split())
            uj = UJoint(j.get('name'), j.get('type'), j.find('parent').get('link'),
                        j.find('child').get('link'), xyz, rpy[2], axis)
            if uj.type == 'revolute' and axis != (0.0, 0.0, 1.0):
                raise ValueError(f'joint {uj.name}: only revolute joints about z are supported')
            lim = j.find('limit')
            if lim is not None and uj.type != 'fixed':
                uj.lower, uj.upper = float(lim.get('lower')), float(lim.get('upper'))
            by_child[uj.child] = uj
        self.joints, link = [], tip
        while link in by_child:
            self.joints.insert(0, by_child[link])
            link = by_child[link].parent
        self.by_name = {j.name: j for j in self.joints}

    def frame(self, q, link):
        """World pose (x, y, z, yaw) of `link` for the joint values q (dict, missing = 0)."""
        x = y = z = yaw = 0.0
        for j in self.joints:
            c, s = math.cos(yaw), math.sin(yaw)
            x, y, z = x + c * j.xyz[0] - s * j.xyz[1], y + s * j.xyz[0] + c * j.xyz[1], z + j.xyz[2]
            yaw += j.yaw
            v = q.get(j.name, 0.0)
            if j.type == 'prismatic':
                c, s = math.cos(yaw), math.sin(yaw)
                ax, ay, az = (v * a for a in j.axis)
                x, y, z = x + c * ax - s * ay, y + s * ax + c * ay, z + az
            elif j.type in ('revolute', 'continuous'):
                yaw += v
            if j.child == link:
                return x, y, z, yaw
        raise KeyError(link)


# ------------------------------------------------------------------------------------------------

@dataclass(eq=False)
class Seg:
    """One cosine-eased motion (or a pause) from q0 to q1 in T seconds; T = inf for 'hold'."""
    T: float
    q0: tuple
    q1: tuple
    kind: str              # fold, travel, lift, unfold, move, pause, hold
    tray: tuple            # (rack, level, tray), 0-based: the tray this segment works at or goes to
    plant: int = 0         # 1..20 for move / pause / hold
    label: str = 'demo'    # demo | click
    ticks: int = 0         # ticks this segment has been the current one (for the TF check)
    checked: bool = False


def tray_name(key):
    rack, level, tray = key
    return f'Green Researcher {rack + 1} | Level {level + 1} | Tray {tray + 1}'


def plant_id(key, n):
    rack, level, tray = key
    return ((rack * LEVELS + level) * TRAYS + tray) * 20 + n


class PortalDemo(Node):

    def __init__(self):
        super().__init__('portal_demo')
        self.declare_parameter('robot_description', '')
        self.declare_parameter('animate', True)
        self.declare_parameter('autostart', True)
        self.declare_parameter('hold_station', 0)
        self.declare_parameter('hold_plant', 0)
        urdf = self.get_parameter('robot_description').value
        if not urdf:
            raise RuntimeError('parameter robot_description is empty')
        self.chain = Chain(urdf)
        self._derive_geometry()

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.scene_pub = self.create_publisher(MarkerArray, 'portal_viz/scene', latched)
        self.scene_pub.publish(self._scene_markers())
        if not self.get_parameter('animate').value:
            self.get_logger().info('animate:=false -> scene markers only (slider mode)')
            return

        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.live_pub = self.create_publisher(MarkerArray, 'portal_viz/live', 10)
        self.status_pub = self.create_publisher(String, 'portal_demo/status', 10)
        self.create_subscription(String, 'portal_demo/command', self._on_command, 10)
        self.create_subscription(PointStamped, 'clicked_point', self._on_click, 10)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)

        rack, level, tray = STATIONS[0]
        self.q = (self.portal_x_for(rack, tray), self.portal_z_for(level), FOLD_J1, self.z_travel, FOLD_J2)
        self.here = STATIONS[0]            # the tray in front of the robot
        self.queue = deque()               # planned segments; queue[0] is the current one
        self.seg_t = 0.0                   # time into the current segment
        self.playing = self.get_parameter('autostart').value
        self.speed = 1.0
        self.step = None                   # None | ('plant', None) | ('station', tray) | ('at', (tray, plant))
        self.goal = None                   # clicked (tray, plant), planned at the next segment boundary
        self.demo_station, self.demo_idx = 0, 0
        self.visited, self.visited_ver, self.sent_ver = set(), 0, -1
        self.reset_pending = False
        self.unreachable = set()
        self.loop = 1
        self._reset_stats()
        self.status_text, self.n_tick = '', 0
        self._hold_at(self.get_parameter('hold_station').value, self.get_parameter('hold_plant').value)
        self.last = self.get_clock().now()
        self.create_timer(1.0 / RATE, self._tick)
        self.get_logger().info(
            ('playing' if self.playing else "paused, send 'play'") + '; commands on /portal_demo/command; '
            'click a plant with the RViz Publish Point tool to send the robot there')

    # ---------------------------------------------------------------- geometry from the URDF
    def _derive_geometry(self):
        ch, q0 = self.chain, {n: 0.0 for n in JOINTS}
        self.limits = {n: (ch.by_name[n].lower, ch.by_name[n].upper) for n in JOINTS}
        base = ch.frame(q0, 'base_link')
        j1 = ch.frame(q0, 'column')          # child of j1 = j1 axis
        elbow = ch.frame(q0, 'arm2')         # child of j2 = j2 axis
        tcp = ch.frame(q0, 'tcp')
        self.L1 = math.hypot(elbow[0] - j1[0], elbow[1] - j1[1])
        self.L2 = math.hypot(tcp[0] - elbow[0], tcp[1] - elbow[1])
        # zero pose must stretch along base_link +x for the planar IK below
        for a, b in ((j1, elbow), (elbow, tcp)):
            d = wrap(math.atan2(b[1] - a[1], b[0] - a[0]) - base[3])
            if abs(d) > 1e-6:
                raise ValueError('arm zero pose is not along base_link +x')
        lo, hi = self.limits['z_joint']
        self.z_image = lo + Z_IMAGE_FRAC * (hi - lo)
        self.z_travel = lo + Z_TRAVEL_FRAC * (hi - lo)
        # portal_x / portal_z offsets: j1-axis x and tcp z for portal values 0 (both enter linearly)
        self.x_off = j1[0]
        self.z_off = ch.frame(dict(q0, z_joint=self.z_image), 'tcp')[2]
        if abs(j1[1] - ROBOT_Y) > 1e-6:
            self.get_logger().warn(f'j1 axis at world y = {j1[1]:.3f}, expected {ROBOT_Y:.3f}')
        self.get_logger().info(
            f'from URDF: L1 = {self.L1:.3f} m, L2 = {self.L2:.3f} m, tcp {self.z_off:.4f} m above the '
            f'plate top at z_joint = {self.z_image * 1000:.1f} mm -> plate top per level: '
            + ', '.join(f'{self.portal_z_for(lv):.4f}' for lv in range(LEVELS)) + ' m')

    def portal_x_for(self, rack, tray):
        return tray_centre(rack, tray)[0] - self.x_off

    def portal_z_for(self, level):
        return tray_top(level) + TCP_ABOVE_TRAY - self.z_off

    def ik(self, q_portal, x, y):
        """Arm joints (j1, j2) that put the tcp above world (x, y): planar 2-link IK in base_link.

        Returns all solutions within the joint limits (empty list = out of reach)."""
        bx, by, _, byaw = self.chain.frame(q_portal, 'column')
        dx, dy = x - bx, y - by
        u = math.cos(byaw) * dx + math.sin(byaw) * dy      # target in base_link
        v = -math.sin(byaw) * dx + math.cos(byaw) * dy
        c2 = (u * u + v * v - self.L1 ** 2 - self.L2 ** 2) / (2 * self.L1 * self.L2)
        if abs(c2) > 1.0:
            return []
        sols = []
        for sign in (1.0, -1.0):
            j2 = sign * math.acos(c2)
            j1 = wrap(math.atan2(v, u) - math.atan2(self.L2 * math.sin(j2), self.L1 + self.L2 * math.cos(j2)))
            if all(self.limits[n][0] <= val <= self.limits[n][1] for n, val in (('j1', j1), ('j2', j2))):
                sols.append((j1, j2))
        return sols

    # ---------------------------------------------------------------- planning
    def _folded(self, q):
        return abs(abs(q[2]) - FOLD_J1) < 1e-6 and abs(abs(q[4]) - FOLD_J2) < 1e-6

    def _retract(self, px, pz, elbow):
        """Arm folded over the tray front (tcp RETRACT_R in front of the j1 axis) with the given elbow sign.

        Plant -> retract is an ordinary move inside the tray; retract <-> transport pose only turns the
        nearly folded arm (radius <= 0.29 m), so it clears the rack posts 0.31 m to the side."""
        x = self.chain.frame({'portal_x': px, 'portal_z': pz}, 'column')[0]
        sols = [s for s in self.ik({'portal_x': px, 'portal_z': pz}, x, ROBOT_Y + RETRACT_R) if s[1] * elbow > 0]
        return (px, pz, sols[0][0], self.z_travel, sols[0][1])

    def _plan(self, key, plants, label, hold_last=False):
        """Segments from the current pose self.q to the given plants of tray `key`, in this order.

        Away from that tray: fold (retract pose, then transport pose with the same elbow), travel along x,
        lift or lower, unfold to the retract pose. Then move to each plant and pause (or hold at the last)."""
        q, segs = self.q, []
        rack, level, tray = key
        px, pz = self.portal_x_for(rack, tray), self.portal_z_for(level)

        def add(q1, T, kind, plant=0, at=key):
            nonlocal q
            if kind in ('pause', 'hold') or max(abs(a - b) for a, b in zip(q, q1)) > 1e-9:
                segs.append(Seg(T, q, tuple(q1), kind, at, plant, label))
                q = tuple(q1)

        def arm_time(q1, t_min):
            return max(t_min, max(abs(q1[2] - q[2]), abs(q1[4] - q[4])) / ARM_SPEED)

        elbow = 1 if q[4] > 0 else -1
        if abs(q[0] - px) > 1e-6 or abs(q[1] - pz) > 1e-6:
            if not self._folded(q):
                r = self._retract(q[0], q[1], elbow)
                add(r, arm_time(r, PLANT_MOVE_T), 'fold', at=self.here)
                f = (q[0], q[1], elbow * FOLD_J1, self.z_travel, elbow * FOLD_J2)
                add(f, arm_time(f, FOLD_T), 'fold', at=self.here)
            add((px, q[1]) + q[2:], max(1.5, abs(px - q[0]) / TRAVEL_SPEED), 'travel')
            add((px, pz) + q[2:], max(1.0, abs(pz - q[1]) / LIFT_SPEED), 'lift')
        if self._folded(q):
            r = self._retract(px, pz, elbow)
            add(r, arm_time(r, UNFOLD_T), 'unfold')
        for i, n in enumerate(plants):
            sols = self.ik({'portal_x': px, 'portal_z': pz}, *plant_xy(rack, tray, n))
            if not sols:
                if (key, n) not in self.unreachable:
                    self.unreachable.add((key, n))
                    self.get_logger().warn(f'{tray_name(key)} | Plant {n}: out of reach, skipped')
                continue
            # the elbow solution closest to the current arm pose (fewest flips)
            j1, j2 = min(sols, key=lambda s: max(abs(s[0] - q[2]), abs(s[1] - q[4])))
            q1 = (px, pz, j1, self.z_image, j2)
            add(q1, arm_time(q1, PLANT_MOVE_T), 'move', n)
            last = hold_last and i == len(plants) - 1
            add(q1, math.inf if last else PLANT_PAUSE_T, 'hold' if last else 'pause', n)
        return segs

    def _next_task(self):
        if self.goal is not None:
            key, n = self.goal
            self.goal = None
            return self._plan(key, [n], 'click', hold_last=True)
        for _ in STATIONS:
            segs = self._plan(STATIONS[self.demo_station], SERPENTINE[self.demo_idx:], 'demo')
            if any(s.kind == 'pause' for s in segs):
                return segs
            self._station_done()                 # nothing reachable left at this station
        return [Seg(math.inf, self.q, self.q, 'hold', self.here)]

    def _station_done(self):
        self.demo_station, self.demo_idx = (self.demo_station + 1) % len(STATIONS), 0
        if self.demo_station == 0:               # all stations served: one loop of the demo is complete
            self._log_summary()
            self.loop += 1
            self._reset_stats()
            self.reset_pending = True            # visited plants stay blue until the next loop starts

    # ---------------------------------------------------------------- player
    def _advance(self, dt):
        """Move dt seconds of demo time forward (self.q follows); returns the current segment."""
        if not self.queue:
            self.queue.extend(self._next_task())
            self.seg_t = 0.0
            self._enter(self.queue[0])
        self.seg_t += dt
        while self.seg_t >= self.queue[0].T:
            seg = self.queue.popleft()
            self.seg_t -= seg.T
            self.q = seg.q1
            self._finish(seg)
            if self.goal is not None:
                self.queue.clear()
            if not self.queue:
                self.queue.extend(self._next_task())
            if self._enter(self.queue[0]):
                break
        seg = self.queue[0]
        e = ease(self.seg_t / seg.T) if math.isfinite(seg.T) else 0.0
        self.q = tuple(a + e * (b - a) for a, b in zip(seg.q0, seg.q1))
        return seg

    def _enter(self, seg):
        """Bookkeeping when seg becomes the current segment; True if a step command stops here."""
        if seg.kind in ('unfold', 'move', 'pause', 'hold'):
            self.here = seg.tray
        if self.reset_pending and seg.label == 'demo' and seg.kind in ('unfold', 'move'):
            self._clear_visited()
            self.reset_pending = False
        if seg.kind not in ('pause', 'hold') or self.step is None:
            return False
        mode, ref = self.step
        if mode == 'plant' or (mode == 'station' and seg.tray != ref) or \
                (mode == 'at' and (seg.tray, seg.plant) == ref):
            self.step, self.playing = None, False
            self.seg_t = seg.T / 2 if math.isfinite(seg.T) else 0.0
            return True
        return False

    def _finish(self, seg):
        if seg.kind != 'pause':
            return
        self._mark_visited(seg)
        if seg.label == 'demo':
            self.demo_idx = SERPENTINE.index(seg.plant) + 1
            if self.demo_idx >= len(SERPENTINE):
                self._station_done()

    def _mark_visited(self, seg):
        if seg.plant > 0:
            self.visited.add((seg.tray, seg.plant))
            self.visited_ver += 1

    def _clear_visited(self):
        self.visited.clear()
        self.visited_ver += 1

    def _interrupt(self):
        """Let a new plan start from a well-defined pose: now if the robot stands at a plant, else after the
        current motion."""
        if not self.queue:
            return
        cur = self.queue[0]
        if cur.kind in ('pause', 'hold'):
            if cur.kind == 'hold':
                self._mark_visited(cur)
            self.q = cur.q1
            self.queue.clear()
            self.seg_t = 0.0
        else:
            self.queue = deque([cur])

    def _hold_at(self, station, plant):
        """Skip ahead (without publishing) to the pause at `plant` of demo station `station`; pause there."""
        if station <= 0:
            return
        if station > len(STATIONS) or plant not in SERPENTINE:
            self.get_logger().warn(f'hold_station/hold_plant {station}/{plant} not in the demo, ignored')
            return
        self.step = ('at', (STATIONS[station - 1], plant))
        for _ in range(200000):
            self._advance(0.05)
            if self.step is None:
                self.get_logger().info(f'paused at station {station}, plant {plant}')
                return
        self.step = None
        self.get_logger().warn(f'station {station}, plant {plant} not reached, hold ignored')

    # ---------------------------------------------------------------- commands and clicks
    def _on_command(self, msg):
        words = msg.data.split()
        cmd = words[0].lower() if words else ''
        holding = bool(self.queue) and self.queue[0].kind == 'hold'
        if cmd == 'play' or (cmd == 'toggle' and not self.playing):
            if holding:
                self._interrupt()                # leave the clicked plant, continue the demo
            self.playing, self.step = True, None
        elif cmd in ('pause', 'toggle'):
            self.playing = False
        elif cmd in ('next_plant', 'next_station'):
            if holding:
                self._interrupt()
            self.step = ('plant', None) if cmd == 'next_plant' else ('station', self.here)
            self.playing = True
        elif cmd == 'restart':
            self._interrupt()
            self.goal, self.step, self.playing = None, None, True
            self.demo_station, self.demo_idx = 0, 0
            self._clear_visited()
            self.reset_pending = False
            self._reset_stats()
        elif cmd == 'speed' and len(words) == 2:
            try:
                self.speed = min(max(float(words[1]), SPEED_RANGE[0]), SPEED_RANGE[1])
            except ValueError:
                self.get_logger().warn(f'bad speed: {msg.data!r}')
        else:
            self.get_logger().warn(f'unknown command {msg.data!r} (play, pause, toggle, next_plant, '
                                   'next_station, restart, speed <factor>)')

    def _on_click(self, msg):
        """RViz Publish Point: send the robot to the plant nearest to the clicked point and keep it there."""
        p = msg.point
        if msg.header.frame_id not in ('', 'world'):
            self.get_logger().warn(f'clicked point in frame {msg.header.frame_id!r}, expected world')
            return
        best, best_d = None, math.inf
        for k in range(RACKS):
            for lv in range(LEVELS):
                dz = abs(p.z - (tray_top(lv) + PLANT_H / 2))
                for tr in range(TRAYS):
                    for n in range(1, 21):
                        x, y = plant_xy(k, tr, n)
                        dh = math.hypot(p.x - x, p.y - y)
                        if dh <= CLICK_RADIUS and dz <= 0.10 and dh + dz < best_d:
                            best, best_d = ((k, lv, tr), n), dh + dz
        if best is None:
            self.get_logger().info(f'click at ({p.x:.2f}, {p.y:.2f}, {p.z:.2f}): no plant there')
            return
        key, n = best
        q_portal = {'portal_x': self.portal_x_for(key[0], key[2]), 'portal_z': self.portal_z_for(key[1])}
        if not self.ik(q_portal, *plant_xy(key[0], key[2], n)):
            self.get_logger().warn(f'{tray_name(key)} | Plant {n}: out of reach')
            return
        self.get_logger().info(f'go to: {tray_name(key)} | Plant {n}')
        self.goal, self.step, self.playing = best, None, True
        self._interrupt()

    # ---------------------------------------------------------------- 30 Hz loop
    def _tick(self):
        now = self.get_clock().now()
        dt = min((now - self.last).nanoseconds * 1e-9, 0.2)
        self.last = now
        seg = self._advance(dt * self.speed if self.playing else 0.0)
        seg.ticks += 1

        js = JointState()
        js.header.stamp = now.to_msg()
        js.name, js.position = list(JOINTS), list(self.q)
        self.joint_pub.publish(js)

        self._check(seg)
        self._publish_live(seg)
        self.n_tick += 1
        if self.n_tick % STATUS_EVERY == 0:
            self.status_pub.publish(String(data=json.dumps({
                'playing': self.playing, 'speed': self.speed, 'mode': seg.label, 'loop': self.loop,
                'text': self.status_text})))

    # ---------------------------------------------------------------- checks (Section 8)
    def _reset_stats(self):
        self.max_err, self.n_checked = 0.0, 0
        self.limit_violations = 0
        self.max_transport_y = -math.inf
        self.q_min = [math.inf] * len(JOINTS)
        self.q_max = [-math.inf] * len(JOINTS)

    def _tcp_tf(self):
        try:
            tr = self.tf.lookup_transform('world', 'tcp', Time())
        except TransformException:
            return None
        return tr.transform.translation

    def _check(self, seg):
        for k, (name, v) in enumerate(zip(JOINTS, self.q)):     # 3: joint limits
            lo, hi = self.limits[name]
            self.q_min[k], self.q_max[k] = min(self.q_min[k], v), max(self.q_max[k], v)
            if not lo - 1e-9 <= v <= hi + 1e-9:
                self.limit_violations += 1
                self.get_logger().error(f'{name} = {v:.4f} outside [{lo}, {hi}]')
        if seg.kind in ('travel', 'lift'):                       # 4: folded during portal moves
            p = self._tcp_tf()
            if p is not None:
                self.max_transport_y = max(self.max_transport_y, p.y)
                if p.y >= 0.0:
                    self.get_logger().warn(f'tcp y = {p.y:.3f} m during a portal move')
        # 2: tcp over the plant, via TF; from the 3rd tick at the plant on, TF shows the published pose
        if seg.kind in ('pause', 'hold') and seg.plant > 0 and not seg.checked and seg.ticks >= 3:
            p = self._tcp_tf()
            if p is None:
                return
            seg.checked = True
            rack, level, tray = seg.tray
            x, y = plant_xy(rack, tray, seg.plant)
            err = math.hypot(p.x - x, p.y - y)
            self.max_err, self.n_checked = max(self.max_err, err), self.n_checked + 1
            log = self.get_logger().warn if err > 0.002 else self.get_logger().info
            log(f'{tray_name(seg.tray)} | Plant {seg.plant:2d}: tcp ({p.x:.4f}, {p.y:.4f}, {p.z:.4f}), '
                f'horizontal error {err * 1000:.3f} mm, {p.z - tray_top(level):.3f} m above the tray')

    def _log_summary(self):
        rng = ', '.join(
            f'{n} [{math.degrees(a):.1f}, {math.degrees(b):.1f}] deg' if n.startswith('j') else
            f'{n} [{a:.4f}, {b:.4f}] m' for n, a, b in zip(JOINTS, self.q_min, self.q_max))
        unreachable = [f'{tray_name(k)} | Plant {n}' for k, n in sorted(self.unreachable)] or 'none'
        self.get_logger().info(
            f'LOOP {self.loop} SUMMARY: {self.n_checked} plants checked via TF, max horizontal tcp '
            f'error {self.max_err * 1000:.3f} mm (limit 2 mm); unreachable: {unreachable}; '
            f'joint limit violations: {self.limit_violations}; max tcp y during portal moves: '
            f'{self.max_transport_y:.3f} m (must be < 0); ranges used: {rng}')

    # ---------------------------------------------------------------- markers
    @staticmethod
    def _marker(ns, mid, mtype, xyz, size, rgb, a=1.0):
        m = Marker()
        m.header.frame_id = 'world'
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.pose.position = Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = (float(v) for v in size)
        m.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=a)
        return m

    def _box(self, ns, mid, x0, x1, y0, y1, z0, z1, rgb, a=1.0):
        return self._marker(ns, mid, Marker.CUBE, ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2),
                            (x1 - x0, y1 - y0, z1 - z0), rgb, a)

    def _scene_markers(self):
        ms = []
        for k in range(RACKS):
            x0, x1 = RACK_PITCH * k, RACK_PITCH * k + RACK_W
            y0, y1 = RACK_Y0, RACK_Y0 + RACK_D
            ms.append(self._box('cabinet', k, x0, x1, y0, y1, 0.0, CABINET_TOP, GREY_RACK))
            for c, (px, py) in enumerate(((x0, y0), (x1 - POST, y0), (x0, y1 - POST), (x1 - POST, y1 - POST))):
                ms.append(self._box('posts', 4 * k + c, px, px + POST, py, py + POST, 0.0, RACK_H, GREY_POST))
            ms.append(self._box('top', k, x0, x1, y0, y1, RACK_H - 0.02, RACK_H, GREY_RACK))
            for lv in range(LEVELS):
                z = tray_top(lv)
                ms.append(self._box('shelves', LEVELS * k + lv, x0 + POST, x1 - POST, y0, y1 - POST,
                                    z - TRAY_T - SHELF_T, z - TRAY_T, GREY_RACK))
                for tr in range(TRAYS):
                    tid = (k * LEVELS + lv) * TRAYS + tr
                    cx, cy = tray_centre(k, tr)
                    ms.append(self._marker('trays', tid, Marker.CUBE, (cx, cy, z - TRAY_T / 2),
                                           (TRAY_W, TRAY_D, TRAY_T), GREY_TRAY))
                    ms.append(self._marker('led_panels', tid, Marker.CUBE, (cx, cy, z + LED_GAP + LED_T / 2),
                                           (LED_W, LED_D, LED_T), LED_YELLOW))
                    for n in range(1, 21):
                        x, y = plant_xy(k, tr, n)
                        m = self._marker('plants', tid * 20 + n, Marker.CYLINDER, (x, y, z + PLANT_H / 2),
                                         (2 * PLANT_R, 2 * PLANT_R, PLANT_H), GREEN)
                        ms.append(m)
        arr = MarkerArray(markers=ms)
        self.get_logger().info(f'scene: {len(ms)} markers on /portal_viz/scene')
        return arr

    def _plant_marker(self, ns, mid, key, n, rgb):
        rack, level, tray = key
        x, y = plant_xy(rack, tray, n)
        # slightly larger than the scene plant so that it covers it
        return self._marker(ns, mid, Marker.CYLINDER, (x, y, tray_top(level) + PLANT_H / 2 + 0.001),
                            (2 * PLANT_R + 0.004, 2 * PLANT_R + 0.004, PLANT_H + 0.002), rgb)

    @staticmethod
    def _delete(ns):
        m = Marker(ns=ns, id=0, action=Marker.DELETE)
        m.header.frame_id = 'world'
        return m

    def _publish_live(self, seg):
        ms = []
        if self.sent_ver != self.visited_ver:      # visited plants: blue (rebuilt when the set changes)
            ms.append(Marker(action=Marker.DELETEALL))
            ms += [self._plant_marker('visited', plant_id(k, n), k, n, BLUE) for k, n in self.visited]
            self.sent_ver = self.visited_ver
        rack, level, tray = seg.tray
        cx, cy = tray_centre(rack, tray)
        z = tray_top(level)
        ms.append(self._marker('served_tray', 0, Marker.CUBE, (cx, cy, z - TRAY_T / 2),
                               (TRAY_W + 0.004, TRAY_D + 0.004, TRAY_T + 0.002), ORANGE))
        at_plant = seg.kind in ('pause', 'hold') and seg.plant > 0
        ms.append(self._plant_marker('current', 0, seg.tray, seg.plant, YELLOW) if at_plant
                  else self._delete('current'))
        if seg.kind in ('move', 'pause', 'hold') and seg.plant > 0:
            x, y, zt, _ = self.chain.frame(dict(zip(JOINTS, self.q)), 'tcp')
            line = self._marker('camera_line', 0, Marker.LINE_LIST, (0, 0, 0), (0.006, 0, 0), YELLOW)
            line.points = [Point(x=x, y=y, z=zt - 0.018), Point(x=x, y=y, z=z + PLANT_H)]
            ms.append(line)
        else:
            ms.append(self._delete('camera_line'))
        phase = {'fold': 'folding the arm', 'travel': 'travelling',
                 'lift': 'lifting' if seg.q1[1] > seg.q0[1] else 'lowering', 'unfold': 'unfolding the arm',
                 'move': f'Plant {seg.plant}', 'pause': f'Plant {seg.plant}',
                 'hold': f'Plant {seg.plant}' if seg.plant else 'waiting'}[seg.kind]
        head = ('go to: ' if seg.label == 'click' else 'next: ') if seg.kind in ('travel', 'lift') else ''
        self.status_text = f'{head}{tray_name(seg.tray)} | {phase}'
        tm = self._marker('status', 0, Marker.TEXT_VIEW_FACING,
                          (RACK_PITCH * (RACKS - 1) / 2 + RACK_W / 2, RACK_Y0 + RACK_D / 2, RACK_H + 0.80),
                          (0, 0, 0.14), (0.1, 0.1, 0.1))
        # RViz2 draws a ' ' about four letters wide; a tab (no glyph) is drawn about half as wide
        tm.text = self.status_text.replace(' ', '\t')
        ms.append(tm)
        self.live_pub.publish(MarkerArray(markers=ms))


def main():
    rclpy.init()
    try:
        rclpy.spin(PortalDemo())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)   # launch forwards Ctrl-C a second time
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
