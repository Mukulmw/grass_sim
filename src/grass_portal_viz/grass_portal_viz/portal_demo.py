"""Kinematic demo of the GRASS robot on a portal system (RViz2 only: no physics, no collision checking).

The portal carries the robot along three Green Researchers and up to their three levels; at one tray per
level the arm visits the 20 plant positions. The node

  * publishes the scene (racks, trays, LED panels, plants) once on /portal_viz/scene (transient local),
  * plays a looping, cosine-eased joint timeline on /joint_states at 30 Hz (portal_x, portal_z, j1,
    z_joint, j2) together with live markers on /portal_viz/live (served tray, plant colours, camera
    line, status text),
  * runs the checks of the brief: tcp-vs-plant error via TF, joint limits, tcp y during portal moves.

All robot geometry (link lengths, offsets, mounting, limits) is read from the URDF in the parameter
robot_description, so the IK cannot disagree with what robot_state_publisher draws.

Parameters: robot_description (str), animate (bool, default true; false = scene markers only, for the
slider mode), hold_station / hold_plant (int, default 0; freeze the demo at that plant, for screenshots).
"""

import math
import signal
import xml.etree.ElementTree as ET
from bisect import bisect_right
from dataclasses import dataclass

import rclpy
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA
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

@dataclass
class Seg:
    t0: float
    T: float
    q0: tuple
    q1: tuple
    kind: str          # fold, travel, lift, unfold, move, pause, return
    station: int       # 0-based
    plant: int = 0     # 1..20 for move/pause


class PortalDemo(Node):

    def __init__(self):
        super().__init__('portal_demo')
        self.declare_parameter('robot_description', '')
        self.declare_parameter('animate', True)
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
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)

        elbow = self._build_timeline()
        if self._build_timeline(elbow) != elbow:     # start folded the way the loop ends: seamless loop
            raise RuntimeError('timeline does not close')
        for st, n in self.unreachable:
            self.get_logger().warn(f'station {st}, plant {n}: out of reach, skipped')
        self.get_logger().info(
            f'timeline: {len(self.pauses)} plant visits at {len(STATIONS)} stations, '
            f'loop {self.T_loop:.1f} s, unreachable: {self.unreachable or "none"}')
        self.hold_t = self._hold_time()
        self.t_start = self.get_clock().now()
        self.loop = 0
        self._reset_stats()
        self.sent_visited = -1
        self.create_timer(1.0 / RATE, self._tick)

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

    # ---------------------------------------------------------------- timeline
    def _retract(self, px, pz, elbow):
        """Arm folded over the tray front (tcp RETRACT_R in front of the j1 axis) with the given elbow sign.

        Plant -> retract is an ordinary move inside the tray; retract <-> transport pose only turns the
        nearly folded arm (radius <= 0.29 m), so it clears the rack posts 0.31 m to the side."""
        x = self.chain.frame({'portal_x': px, 'portal_z': pz}, 'column')[0]
        sols = [s for s in self.ik({'portal_x': px, 'portal_z': pz}, x, ROBOT_Y + RETRACT_R) if s[1] * elbow > 0]
        return (px, pz, sols[0][0], self.z_travel, sols[0][1])

    def _build_timeline(self, elbow=1):
        """Build the loop, starting folded with the given elbow sign; returns the elbow sign at the end."""
        segs, t = [], 0.0
        r0, l0, t0_ = STATIONS[0]
        q = (self.portal_x_for(r0, t0_), self.portal_z_for(l0), elbow * FOLD_J1, self.z_travel, elbow * FOLD_J2)
        self.unreachable = []

        def add(q1, T, kind, st, plant=0):
            nonlocal q, t
            if T <= 0.0 or (kind != 'pause' and max(abs(a - b) for a, b in zip(q, q1)) < 1e-9):
                return
            segs.append(Seg(t, T, q, tuple(q1), kind, st, plant))
            q, t = tuple(q1), t + T

        def arm_time(q1, t_min):
            return max(t_min, max(abs(q1[2] - q[2]), abs(q1[4] - q[4])) / ARM_SPEED)

        for si, (rack, level, tray) in enumerate(STATIONS):
            px, pz = self.portal_x_for(rack, tray), self.portal_z_for(level)
            add((px, q[1]) + q[2:], max(1.5, abs(px - q[0]) / TRAVEL_SPEED), 'travel', si)
            add((px, pz) + q[2:], max(1.0, abs(pz - q[1]) / LIFT_SPEED), 'lift', si)
            r = self._retract(px, pz, 1 if q[4] > 0 else -1)
            add(r, arm_time(r, UNFOLD_T), 'unfold', si)
            for n in SERPENTINE:
                x, y = plant_xy(rack, tray, n)
                sols = self.ik({'portal_x': px, 'portal_z': pz}, x, y)
                if not sols:
                    self.unreachable.append((si + 1, n))      # logged once in __init__
                    continue
                # the elbow solution closest to the current arm pose (fewest flips)
                j1, j2 = min(sols, key=lambda s: max(abs(s[0] - q[2]), abs(s[1] - q[4])))
                q1 = (px, pz, j1, self.z_image, j2)
                add(q1, arm_time(q1, PLANT_MOVE_T), 'move', si, n)
                add(q1, PLANT_PAUSE_T, 'pause', si, n)
            # fold the same way back, keeping the elbow of the last plant
            e = 1 if q[4] > 0 else -1
            r = self._retract(px, pz, e)
            add(r, arm_time(r, PLANT_MOVE_T), 'fold', si)
            f = (px, pz, e * FOLD_J1, self.z_travel, e * FOLD_J2)
            add(f, arm_time(f, FOLD_T), 'fold', si)
        # back to the start (travel first, then lower); seamless if the loop started with this elbow
        start = segs[0].q0
        add((start[0], q[1]) + q[2:], max(1.5, abs(start[0] - q[0]) / TRAVEL_SPEED), 'return', 0)
        add((start[0], start[1]) + q[2:], max(1.0, abs(start[1] - q[1]) / LIFT_SPEED), 'return', 0)

        self.segs, self.starts, self.T_loop = segs, [s.t0 for s in segs], t
        self.pauses = [s for s in segs if s.kind == 'pause']
        return 1 if q[4] > 0 else -1

    def _hold_time(self):
        st, pl = self.get_parameter('hold_station').value, self.get_parameter('hold_plant').value
        if st <= 0:
            return None
        for s in self.pauses:
            if s.station == st - 1 and s.plant == pl:
                self.get_logger().info(f'holding at station {st}, plant {pl}')
                return s.t0 + 0.5 * s.T
        self.get_logger().warn(f'hold_station/hold_plant {st}/{pl} not in the timeline, ignored')
        return None

    # ---------------------------------------------------------------- 30 Hz loop
    def _tick(self):
        elapsed = (self.get_clock().now() - self.t_start).nanoseconds * 1e-9
        loop = int(elapsed // self.T_loop)
        if self.hold_t is None and loop != self.loop:
            self._log_summary()
            self.loop = loop
            self._reset_stats()
        t = self.hold_t if self.hold_t is not None else elapsed - loop * self.T_loop
        i = max(0, bisect_right(self.starts, t) - 1)
        seg = self.segs[i]
        e = ease((t - seg.t0) / seg.T)
        q = [a + e * (b - a) for a, b in zip(seg.q0, seg.q1)]

        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name, js.position = list(JOINTS), q
        self.joint_pub.publish(js)

        self._check(i, seg, t, q)
        self._publish_live(seg, t, q)

    # ---------------------------------------------------------------- checks (Section 8)
    def _reset_stats(self):
        self.checked = set()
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

    def _check(self, i, seg, t, q):
        for k, (name, v) in enumerate(zip(JOINTS, q)):          # 3: joint limits
            lo, hi = self.limits[name]
            self.q_min[k], self.q_max[k] = min(self.q_min[k], v), max(self.q_max[k], v)
            if not lo - 1e-9 <= v <= hi + 1e-9:
                self.limit_violations += 1
                self.get_logger().error(f'{name} = {v:.4f} outside [{lo}, {hi}]')
        if seg.kind in ('travel', 'lift', 'return'):            # 4: folded during portal moves
            p = self._tcp_tf()
            if p is not None:
                self.max_transport_y = max(self.max_transport_y, p.y)
                if p.y >= 0.0:
                    self.get_logger().warn(f'tcp y = {p.y:.3f} m during a portal move')
        if seg.kind == 'pause' and i not in self.checked and t - seg.t0 >= 0.5 * seg.T:
            p = self._tcp_tf()                                  # 2: tcp over the plant (TF)
            if p is None:
                return
            self.checked.add(i)
            rack, _, tray = STATIONS[seg.station]
            x, y = plant_xy(rack, tray, seg.plant)
            err = math.hypot(p.x - x, p.y - y)
            self.max_err, self.n_checked = max(self.max_err, err), self.n_checked + 1
            log = self.get_logger().warn if err > 0.002 else self.get_logger().info
            log(f'station {seg.station + 1} plant {seg.plant:2d}: tcp ({p.x:.4f}, {p.y:.4f}, {p.z:.4f}), '
                f'horizontal error {err * 1000:.3f} mm, {p.z - tray_top(STATIONS[seg.station][1]):.3f} m '
                f'above the tray')

    def _log_summary(self):
        rng = ', '.join(
            f'{n} [{math.degrees(a):.1f}, {math.degrees(b):.1f}] deg' if n.startswith('j') else
            f'{n} [{a:.4f}, {b:.4f}] m' for n, a, b in zip(JOINTS, self.q_min, self.q_max))
        self.get_logger().info(
            f'LOOP {self.loop + 1} SUMMARY: {self.n_checked} plants checked via TF, max horizontal tcp '
            f'error {self.max_err * 1000:.3f} mm (limit 2 mm); unreachable: {self.unreachable or "none"}; '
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

    def _plant_marker(self, ns, mid, station, n, rgb):
        rack, level, tray = STATIONS[station]
        x, y = plant_xy(rack, tray, n)
        # slightly larger than the scene plant so that it covers it
        return self._marker(ns, mid, Marker.CYLINDER, (x, y, tray_top(level) + PLANT_H / 2 + 0.001),
                            (2 * PLANT_R + 0.004, 2 * PLANT_R + 0.004, PLANT_H + 0.002), rgb)

    def _publish_live(self, seg, t, q):
        ms = []
        visited = [s for s in self.pauses if s.t0 + s.T <= t]
        if len(visited) != self.sent_visited:          # visited plants: blue (rebuilt when the set changes)
            if len(visited) < self.sent_visited:
                ms.append(Marker(action=Marker.DELETEALL))
            ms += [self._plant_marker('visited', s.station * 20 + s.plant, s.station, s.plant, BLUE)
                   for s in visited]
            self.sent_visited = len(visited)
        rack, level, tray = STATIONS[seg.station]
        cx, cy = tray_centre(rack, tray)
        z = tray_top(level)
        if seg.kind == 'return':
            served = Marker(ns='served_tray', id=0, action=Marker.DELETE)
            served.header.frame_id = 'world'
        else:
            served = self._marker('served_tray', 0, Marker.CUBE, (cx, cy, z - TRAY_T / 2),
                                  (TRAY_W + 0.004, TRAY_D + 0.004, TRAY_T + 0.002), ORANGE)
        ms.append(served)
        cur = self._plant_marker('current', 0, seg.station, seg.plant, YELLOW) if seg.kind == 'pause' else None
        if cur is None:
            cur = Marker(ns='current', id=0, action=Marker.DELETE)
            cur.header.frame_id = 'world'
        ms.append(cur)
        line = Marker(ns='camera_line', id=0, action=Marker.DELETE)
        line.header.frame_id = 'world'
        if seg.kind in ('move', 'pause'):
            x, y, zt, _ = self.chain.frame(dict(zip(JOINTS, q)), 'tcp')
            line = self._marker('camera_line', 0, Marker.LINE_LIST, (0, 0, 0), (0.006, 0, 0), YELLOW)
            line.points = [Point(x=x, y=y, z=zt - 0.018), Point(x=x, y=y, z=z + PLANT_H)]
        ms.append(line)
        phase = {'fold': 'folding the arm', 'travel': 'travelling', 'lift': 'lifting',
                 'unfold': 'unfolding the arm', 'move': f'Plant {seg.plant}', 'pause': f'Plant {seg.plant}',
                 'return': 'returning'}[seg.kind]
        head = 'next: ' if seg.kind in ('travel', 'lift') else ''
        text = (f'{head}Green Researcher {rack + 1} | Level {level + 1} | Tray {tray + 1} | {phase}'
                if seg.kind != 'return' else 'returning to Green Researcher 1')
        tm = self._marker('status', 0, Marker.TEXT_VIEW_FACING,
                          (RACK_PITCH * (RACKS - 1) / 2 + RACK_W / 2, RACK_Y0 + RACK_D / 2, RACK_H + 0.80),
                          (0, 0, 0.14), (0.1, 0.1, 0.1))
        # RViz2 draws a ' ' about four letters wide; a tab (no glyph) is drawn about half as wide
        tm.text = text.replace(' ', '\t')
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
