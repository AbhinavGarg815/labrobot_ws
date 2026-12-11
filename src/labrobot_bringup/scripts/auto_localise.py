#!/usr/bin/env python3
"""Localise automatically at startup: spin in place until the map pose is trusted.

    ros2 run labrobot_bringup auto_localise.py            # run once, then exit
    ros2 run labrobot_bringup auto_localise.py --turns 1  # give up sooner
    ros2 run labrobot_bringup auto_localise.py --accept-current --then-mapping --saved-below ID
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np

import rclpy
from rclpy.signals import SignalHandlerOptions
import tf2_ros
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import DriveOnHeading, Spin
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rtabmap_msgs.msg import Info, Link
from rtabmap_msgs.srv import AddLink, GetMap
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters

import global_localise as gl
import localisation_check

try:
    from labrobot_reloc.views import appearance_vote, se2_compose
    HAVE_LEARNED = True
except ImportError:                      # learned relocalisation not built: RTAB-Map closures only
    HAVE_LEARNED = False

    def se2_compose(a, b):
        c, s = math.cos(a[2]), math.sin(a[2])
        return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])

    def appearance_vote(learned, geo_corr, rtab_corrs):
        agree = [r for r in rtab_corrs if same_correction(r, geo_corr)]
        if agree:
            return 'agree', f'{len(agree)}/{len(rtab_corrs)} RTAB-Map closures agree'
        if rtab_corrs:
            return 'disagree', f'{len(rtab_corrs)} RTAB-Map closure(s) disagree'
        return 'none', 'no appearance confirmation yet'

POOL = ThreadPoolExecutor(max_workers=1)    # geometric search during the turn
LOOSE_RATIO = 0.90                          # looser rule, logged only (not approved for use)


def yaw_of(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class AutoLocalise(Node):
    def __init__(self):
        super().__init__('auto_localise')
        self.buf = tf2_ros.Buffer(); self.tf_listener = tf2_ros.TransformListener(self.buf, self)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_ok = self.create_publisher(Bool, '/labrobot/localised', latched)
        self.pub_status = self.create_publisher(String, '/labrobot/localisation_status', latched)
        self.spin_client = ActionClient(self, Spin, 'spin')
        self.drive_client = ActionClient(self, DriveOnHeading, 'drive_on_heading')
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.first_id = None      # first node id RTAB-Map reports after we start
        self.pending = []         # old-map closure ids waiting for TF to settle
        self.corrections = []     # (closure id, x, y, yaw) of map->odom after each
        self.closure_poses = []   # (closure id, x, y, yaw) of the ROBOT in the map, per closure
        self.last_ref = 0
        self.info_sub = self.create_subscription(Info, '/info', self.on_info, 10)
        self.learned = None       # latest decision of the learned relocaliser (reloc_node.py)
        self.create_subscription(String, '/labrobot/reloc/decision', self.on_learned, latched)

    def on_learned(self, m):
        try:
            self.learned = json.loads(m.data)
        except ValueError:
            pass

    def status(self, ok, text):
        self.pub_ok.publish(Bool(data=ok))
        self.pub_status.publish(String(data=text))
        print(f'  [{"LOCALISED" if ok else "not localised"}] {text}', flush=True)

    def on_info(self, m):
        self.last_ref = m.ref_id
        if self.first_id is None and m.ref_id > 0:
            self.first_id = m.ref_id
        if (m.loop_closure_id and self.first_id is not None
                and m.loop_closure_id < self.first_id):
            self.pending.append((time.time(), m.loop_closure_id))

    def spin_for(self, s):
        t = time.time()
        while time.time() - t < s:
            rclpy.spin_once(self, timeout_sec=0.05)
            self.record_pending()

    def record_pending(self):
        # Read map->odom a moment AFTER the closure, once RTAB-Map has applied it.
        now = time.time()
        keep = []
        for t, cid in self.pending:
            if now - t < 1.5:
                keep.append((t, cid)); continue
            try:
                tf = self.buf.lookup_transform('map', 'odom', rclpy.time.Time())
                ob = self.buf.lookup_transform('odom', 'base_footprint', rclpy.time.Time())
                p = tf.transform.translation
                self.corrections.append((cid, p.x, p.y, yaw_of(tf.transform.rotation)))
                # Implied robot pose in the map: map->odom composed with odom->base.
                a = yaw_of(tf.transform.rotation); c, s_ = math.cos(a), math.sin(a)
                bx, by = ob.transform.translation.x, ob.transform.translation.y
                self.closure_poses.append((cid, p.x + c*bx - s_*by, p.y + s_*bx + c*by,
                                           a + yaw_of(ob.transform.rotation)))
                print(f'    closure to saved node {cid}: map->odom '
                      f'x={p.x:+.2f} y={p.y:+.2f} yaw={math.degrees(yaw_of(tf.transform.rotation)):+.1f}',
                      flush=True)
            except Exception:  # noqa: BLE001
                keep.append((t, cid))
        self.pending = keep

    def agreeing(self, agree_m, agree_deg):
        """Largest set of closures whose corrections all agree with its newest member."""
        best = []
        for _, x, y, th in self.corrections:
            grp = [c for c in self.corrections
                   if math.hypot(c[1]-x, c[2]-y) <= agree_m
                   and abs(math.degrees(math.atan2(math.sin(c[3]-th), math.cos(c[3]-th)))) <= agree_deg]
            if len(grp) > len(best):
                best = grp
        return best

    def spin_step(self, deg):
        g = Spin.Goal(); g.target_yaw = math.radians(deg)
        g.time_allowance = Duration(sec=30)
        f = self.spin_client.send_goal_async(g)
        rclpy.spin_until_future_complete(self, f, timeout_sec=10)
        h = f.result()
        if h is None or not h.accepted:
            return False
        r = h.get_result_async()
        while not r.done():
            rclpy.spin_once(self, timeout_sec=0.05); self.record_pending()
        return r.result().status == GoalStatus.STATUS_SUCCEEDED

    def spin_continuous(self, deg, allowance_s, stop_when):
        """One slow continuous Spin of `deg`, cancelled as soon as stop_when() is true."""
        g = Spin.Goal(); g.target_yaw = math.radians(deg)
        g.time_allowance = Duration(sec=int(allowance_s))
        fb = {'deg': 0.0}
        def on_fb(m):
            fb['deg'] = math.degrees(m.feedback.angular_distance_traveled)
        f = self.spin_client.send_goal_async(g, feedback_callback=on_fb)
        rclpy.spin_until_future_complete(self, f, timeout_sec=10)
        h = f.result()
        if h is None or not h.accepted:
            return 'aborted'
        r = h.get_result_async(); last = -45.0
        while not r.done():
            rclpy.spin_once(self, timeout_sec=0.05); self.record_pending()
            if fb['deg'] - last >= 45.0:
                last = fb['deg']
                print(f'  {fb["deg"]:4.0f} deg turned: {len(self.corrections)} closures to the '
                      f'saved map', flush=True)
            if stop_when(fb['deg']):
                c = h.cancel_goal_async()
                rclpy.spin_until_future_complete(self, c, timeout_sec=5)
                while not r.done():
                    rclpy.spin_once(self, timeout_sec=0.05)
                return 'stopped'
        return 'succeeded' if r.result().status == GoalStatus.STATUS_SUCCEEDED else 'aborted'

    def run_action(self, client, goal):
        f = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, f, timeout_sec=10)
        h = f.result()
        if h is None or not h.accepted:
            return False
        r = h.get_result_async()
        while not r.done():
            rclpy.spin_once(self, timeout_sec=0.05); self.record_pending()
        return r.result().status == GoalStatus.STATUS_SUCCEEDED

    def turn_by(self, rad, allowance=60):
        g = Spin.Goal(); g.target_yaw = float(rad); g.time_allowance = Duration(sec=allowance)
        return self.run_action(self.spin_client, g)

    def drive_forward(self, metres, speed=0.05):
        g = DriveOnHeading.Goal(); g.target.x = float(metres); g.speed = float(speed)
        g.time_allowance = Duration(sec=int(metres / speed) + 20)
        return self.run_action(self.drive_client, g)

    def hint(self, x, y, yaw):
        """Give RTAB-Map the geometric pose (the standard "2D Pose Estimate")."""
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'; m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.05 ** 2
        m.pose.covariance[35] = math.radians(3) ** 2
        for _ in range(3):
            self.init_pub.publish(m); self.spin_for(0.3)

    def map_pose(self):
        tf = self.buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        p = tf.transform.translation
        return p.x, p.y, yaw_of(tf.transform.rotation)

    def set_rtabmap_param(self, name, value):
        """Set an RTAB-Map parameter on the running node and apply it."""
        cli = self.create_client(SetParameters, '/rtabmap/set_parameters')
        if not cli.wait_for_service(timeout_sec=10.0):
            return False
        req = SetParameters.Request()
        req.parameters = [Parameter(name=name, value=ParameterValue(
            type=ParameterType.PARAMETER_STRING, string_value=str(value)))]
        f = cli.call_async(req); rclpy.spin_until_future_complete(self, f, timeout_sec=10.0)
        if f.result() is None or not f.result().results[0].successful:
            return False
        up = self.create_client(Empty, '/rtabmap/update_parameters')
        if not up.wait_for_service(timeout_sec=10.0):
            return False
        g = up.call_async(Empty.Request()); rclpy.spin_until_future_complete(self, g, timeout_sec=10.0)
        return g.result() is not None

    def call(self, srv_type, name, req, timeout=15.0):
        cli = self.create_client(srv_type, name)
        if not cli.wait_for_service(timeout_sec=timeout):
            return None
        f = cli.call_async(req); rclpy.spin_until_future_complete(self, f, timeout_sec=timeout)
        return f.result()

    def saved_node_poses(self, saved_below):
        """{id: (x, y, yaw)} of the saved map's nodes, optimised, from RTAB-Map."""
        req = GetMap.Request(); req.global_map = True; req.optimized = True; req.graph_only = True
        res = self.call(GetMap, '/rtabmap/get_map_data', req, timeout=30.0)
        if res is None:
            return {}
        g = res.data.graph
        return {i: (p.position.x, p.position.y, yaw_of(p.orientation))
                for i, p in zip(g.poses_id, g.poses) if 0 < i < saved_below}

    def join_saved_map(self, robot_pose, saved_below):
        """Switch to mapping AND keep the saved map's frame."""
        nodes = self.saved_node_poses(saved_below)
        if not nodes:
            return False, 'could not read the saved map graph'
        rx, ry, rth = robot_pose
        kid, (kx, ky, kth) = min(nodes.items(), key=lambda kv: math.hypot(kv[1][0]-rx, kv[1][1]-ry))
        if math.hypot(kx - rx, ky - ry) > 1.5:
            return False, f'nearest saved node {kid} is {math.hypot(kx-rx, ky-ry):.1f} m away - too far to link'
        before = self.last_ref
        if not self.set_mapping_mode():
            return False, 'set_mode_mapping failed'
        t0 = time.time()                      # first node of the new session
        while (self.last_ref <= before or self.last_ref < saved_below) and time.time() - t0 < 20:
            self.spin_for(0.2)
        nid = self.last_ref
        if nid <= before or nid < saved_below:
            return False, 'no new node after switching to mapping'
        c, s_ = math.cos(rth), math.sin(rth)
        dx, dy = kx - rx, ky - ry
        lx, ly = c*dx + s_*dy, -s_*dx + c*dy
        dth = math.atan2(math.sin(kth - rth), math.cos(kth - rth))
        link = Link(); link.from_id = int(nid); link.to_id = int(kid); link.type = 4
        link.transform.translation.x, link.transform.translation.y = float(lx), float(ly)
        link.transform.rotation.z, link.transform.rotation.w = math.sin(dth/2), math.cos(dth/2)
        info = [0.0] * 36
        for k, sigma in ((0, 0.05), (7, 0.05), (14, 0.01), (21, 0.01), (28, 0.01), (35, math.radians(3))):
            info[k] = 1.0 / sigma ** 2
        link.information = info
        req = AddLink.Request(); req.link = link
        if self.call(AddLink, '/rtabmap/add_link', req) is None:
            return False, 'add_link service failed'
        self.spin_for(3.0)
        try:
            mx, my, mth = self.map_pose()
        except Exception:  # noqa: BLE001
            return False, 'no map pose after linking'
        jump = math.hypot(mx - rx, my - ry)
        djaw = abs(math.degrees(math.atan2(math.sin(mth - rth), math.cos(mth - rth))))
        if jump > 0.15 or djaw > 5:
            return False, f'map pose moved {jump:.2f} m / {djaw:.0f} deg after linking - link rejected'
        return True, f'new node {nid} linked to saved node {kid}; map pose held ({jump*100:.0f} cm)'

    def set_localisation_mode(self):
        return self.call(Empty, '/rtabmap/set_mode_localization', Empty.Request()) is not None

    def set_mapping_mode(self):
        cli = self.create_client(Empty, '/rtabmap/set_mode_mapping')
        if not cli.wait_for_service(timeout_sec=10.0):
            return False
        f = cli.call_async(Empty.Request())
        rclpy.spin_until_future_complete(self, f, timeout_sec=10.0)
        return f.result() is not None

    def clear_costmaps(self, local_only=False):
        names = ['local_costmap/clear_entirely_local_costmap']
        if not local_only:
            names.append('global_costmap/clear_entirely_global_costmap')
        for name in names:
            cli = self.create_client(ClearEntireCostmap, name)
            if cli.wait_for_service(timeout_sec=5.0):
                f = cli.call_async(ClearEntireCostmap.Request())
                rclpy.spin_until_future_complete(self, f, timeout_sec=5.0)


class LearnedNode:
    """reloc_node.py in its own process: its GPU memory is freed when it exits."""

    def __init__(self, n, args):
        self.n, self.proc, self.log = n, None, None
        env = dict(os.environ)
        try:
            from ament_index_python.packages import get_package_share_directory
            env.setdefault('FASTRTPS_DEFAULT_PROFILES_FILE', os.path.join(
                get_package_share_directory('labrobot_bringup'), 'config', 'fastdds_shm.xml'))
        except Exception:  # noqa: BLE001
            pass
        d = os.path.join(os.path.dirname(args.match_png) or '.', 'reloc')
        os.makedirs(d, exist_ok=True)
        self.path = os.path.join(d, time.strftime('node_%Y%m%d_%H%M%S.out'))
        self.log = open(self.path, 'w')
        self.proc = subprocess.Popen(
            ['ros2', 'run', 'labrobot_reloc', 'reloc_node.py', '--after-localised', '5',
             '--duration', str(int(args.learned_duration))],
            stdout=self.log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, env=env,
            start_new_session=True)

    def wait_ready(self, timeout):
        t = time.time()
        while time.time() - t < timeout:
            self.n.spin_for(0.2)
            if self.n.learned is not None:
                return True
            if self.proc.poll() is not None:
                return False
        return False

    def stop(self):
        if self.proc is not None and self.proc.poll() is None:
            try:
                os.killpg(self.proc.pid, signal.SIGINT)
                self.proc.wait(timeout=20)
            except Exception:  # noqa: BLE001
                try:
                    os.killpg(self.proc.pid, signal.SIGKILL)
                except Exception:  # noqa: BLE001
                    pass
        if self.log:
            self.log.close()


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def current_pose(map_pose_then, odom_then, odom_now):
    """Map pose now, from a map pose at an earlier instant and odometry then and now."""
    ox, oy, oth = odom_then
    c, s = math.cos(map_pose_then[2] - oth), math.sin(map_pose_then[2] - oth)
    corr = (map_pose_then[0] - (c * ox - s * oy), map_pose_then[1] - (s * ox + c * oy),
            map_pose_then[2] - oth)
    x, y, th = se2_compose(corr, odom_now)
    return x, y, wrap_angle(th)


def same_correction(c1, c2):
    """Two map->odom corrections (x, y, yaw) describe the same localisation."""
    return (math.hypot(c1[0]-c2[0], c1[1]-c2[1]) <= 0.30 and
            abs(math.degrees(math.atan2(math.sin(c1[2]-c2[2]), math.cos(c1[2]-c2[2])))) <= 10)


def most_open_bearing(ring, half_width=0.30, step_deg=10):
    best = (0.0, 0.0)
    for b in np.radians(np.arange(-180, 180, step_deg)):
        c, s = math.cos(b), math.sin(b)
        fx = c * ring[:, 0] + s * ring[:, 1]
        fy = -s * ring[:, 0] + c * ring[:, 1]
        inside = (fx > 0) & (np.abs(fy) < half_width)
        clear = float(fx[inside].min()) if inside.any() else gl.R_MAX
        if clear > best[1]:
            best = (float(b), clear)
    return best


def save_attempt(args, spot, ring, out, grid):
    """Keep every attempt's ring and verdict for post-mortems (docs/logs/autoloc/)."""
    import json
    d = os.path.join(os.path.dirname(args.match_png) or '.', 'autoloc')
    os.makedirs(d, exist_ok=True)
    stamp = time.strftime('%Y%m%d_%H%M%S')
    rec = {k: v for k, v in out.items() if k in ('ok', 'score', 'runner_up', 'ratio', 'pose',
                                                  'runner_pose', 'points', 'why')}
    rec['ring'] = ring.tolist()
    with open(os.path.join(d, f'{stamp}_spot{spot + 1}.json'), 'w') as f:
        json.dump(rec, f)
    if 'pose' in out:
        gl.save_debug_png(os.path.join(d, f'{stamp}_spot{spot + 1}.png'), grid, ring, out['pose'])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--turns', type=float, default=2.0, help='full turns before giving up')
    ap.add_argument('--rate', type=float, default=0.15,
                    help='rad/s - must match behavior_server max_rotational_vel; only used '
                         'to size the time allowance')
    ap.add_argument('--saved-below', type=int, default=None,
                    help='node ids below this belong to the saved map: the FIRST node id of '
                         'the current RTAB-Map run (bringup_nav.sh reads it from the log). '
                         'Without it, the first id seen by THIS node is used - wrong if '
                         'RTAB-Map has been running a while, since nodes it already made '
                         'this session would count as the saved map.')
    ap.add_argument('--min-closures', type=int, default=2)
    ap.add_argument('--agree-m', type=float, default=0.15)
    ap.add_argument('--agree-deg', type=float, default=5.0)
    ap.add_argument('--localise-min-inliers', type=int, default=15,
                    help='Vis/MinInliers while localising (restored to --map-min-inliers after). '
                         'Measured 2026-10-14: the true place kept scoring 19, 12, 12 inliers '
                         'against the default 20, while wrong places scored 0-9. The agreement '
                         'rule (two closures to the same pose) is a stronger guard than the '
                         'count, so a lower count is safe for LOCALISING - but the map itself '
                         'is only ever built with the stricter value.')
    ap.add_argument('--map-min-inliers', type=int, default=20)
    ap.add_argument('--max-spots', type=int, default=4,
                    help='viewpoints to try: if the geometric match is ambiguous, drive to '
                         'the most open direction and spin again')
    ap.add_argument('--move', type=float, default=0.6, help='metres to drive between spots')
    ap.add_argument('--min-turn', type=float, default=240.0,
                    help='degrees of turn needed to attempt a match (a partial ring is fine '
                         'if it covers most of the room)')
    ap.add_argument('--min-ring-score', type=float, default=0.35,
                    help='mean likelihood of the 360 deg ring at the matched pose (good '
                         'matches on hardware: 0.57; the smeared first version: 0.20)')
    ap.add_argument('--match-png', default='docs/logs/autoloc_match.png')
    ap.add_argument('--no-learned', dest='learned', action='store_false',
                    help='do not start the learned relocaliser: appearance = RTAB-Map closures only')
    ap.add_argument('--learned-duration', type=float, default=1500.0,
                    help='seconds before the learned relocaliser stops by itself')
    ap.add_argument('--early-check-deg', type=float, nargs='*', default=[120.0, 180.0, 240.0, 300.0],
                    help='turn angles at which the partial ring is matched once the learned '
                         'views agree; the turn stops early if the approved rule passes')
    ap.add_argument('--then-mapping', action='store_true',
                    help='after localising, switch RTAB-Map to mapping mode so the map keeps '
                         'updating during navigation (lifelong SLAM). Start RTAB-Map in '
                         'localisation mode for this - see the module docstring.')
    ap.add_argument('--accept-current', action='store_true',
                    help='OPERATOR-CONFIRMED: a person has checked the pose RTAB-Map shows. '
                         'Accept it without spinning if visual closures agree with it and the '
                         'single-view check passes (see the module docstring)')
    ap.add_argument('--once', action='store_true',
                    help='exit after deciding. By default the node stays up so its latched '
                         'status survives - latched messages vanish with their publisher.')
    args, _ = ap.parse_known_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO); n = AutoLocalise()
    # SIGTERM behaves like Ctrl-C.
    def _interrupt(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, _interrupt)
    try:
        rc = run(n, args)
    except KeyboardInterrupt:
        rc = 130
    if not args.once and rc != 130:
        # Staying up only keeps the latched status alive.
        n.tf_listener.unregister()
        n.destroy_subscription(n.info_sub)
        try:
            while rclpy.ok():
                rclpy.spin_once(n, timeout_sec=0.5)
        except KeyboardInterrupt:
            pass
    try:
        n.destroy_node(); rclpy.try_shutdown()
    finally:
        os._exit(rc)   # never linger: a leftover instance's latched status is wrong


def run(n, args):
    lowered = False
    for _ in range(6):                    # RTAB-Map's parameter service can lag startup
        lowered = n.set_rtabmap_param('Vis/MinInliers', args.localise_min_inliers)
        if lowered:
            break
        n.spin_for(5.0)
    print(f'  Vis/MinInliers -> {args.localise_min_inliers} for localising'
          + ('' if lowered else ' FAILED (keeping the configured value)'), flush=True)
    learned = None
    if args.learned and not HAVE_LEARNED:
        print('  learned relocalisation not installed - appearance = RTAB-Map closures only', flush=True)
        args.learned = False
    if args.learned and not args.accept_current:
        learned = LearnedNode(n, args)
        if learned.wait_ready(60.0):
            print(f'  learned relocaliser ready (log {learned.path})', flush=True)
        else:
            print(f'  learned relocaliser did NOT start (see {learned.path}) - '
                  'appearance = RTAB-Map closures only', flush=True)
            learned.stop(); learned = None; args.learned = False
    try:
        return _run(n, args)
    finally:
        if learned is not None:
            learned.stop()
            print('  learned relocaliser stopped (GPU memory freed)', flush=True)
        # Always restore before anything maps with it - including on failure.
        ok = n.set_rtabmap_param('Vis/MinInliers', args.map_min_inliers)
        print(f'  Vis/MinInliers restored to {args.map_min_inliers}'
              + ('' if ok else ' - FAILED, check /rtabmap parameters!'), flush=True)


def _run(n, args):
    """Geometry (works when the room has changed) confirmed by appearance (learned, else RTAB-Map)."""
    n.status(False, 'starting: waiting for RTAB-Map, the map and the Spin behaviour')
    if not n.spin_client.wait_for_server(timeout_sec=60):
        n.status(False, 'Nav2 Spin behaviour not available - is navigation running?'); return 1
    if args.saved_below:
        n.first_id = args.saved_below
    t_start = time.time()
    grid = gl.get_map(n, timeout=30)
    if grid is None:
        n.status(False, 'no /map from RTAB-Map - is it running?'); return 1
    if args.accept_current:
        return accept_current(n, args)
    col = gl.RingCollector(n, n.buf)
    n.spin_for(2.0)

    def odom_pose():
        ob = n.buf.lookup_transform('odom', 'base_footprint', rclpy.time.Time())
        return ob.transform.translation.x, ob.transform.translation.y, yaw_of(ob.transform.rotation)

    def correction_for(pose, odom):
        """map->odom implied by a robot pose in the map and the odom pose at the same instant."""
        ox, oy, oth = odom
        x, y, th = pose
        cth = th - oth; c, s_ = math.cos(cth), math.sin(cth)
        return x - (c*ox - s_*oy), y - (s_*ox + c*oy), cth

    def geometry(ring, odom, with_loose=True):
        """Worker: global match, plus the looser rule's numbers (logged only, full ring only)."""
        t0 = time.time()
        out = gl.match(ring, grid)
        out['search_s'] = time.time() - t0
        loose = None
        ld = n.learned
        if with_loose and 'pose' in out and ld and ld.get('state') == 'agreed':
            c = ld['correction']
            lp = se2_compose(tuple(c), odom)
            sc, p = gl.best_near(ring, grid, lp)
            loose = {'learned_pose': lp, 'best_near': p, 'score': sc,
                     'ratio': sc / out['score'] if out['score'] > 0 else 0.0}
        return out, loose

    def judge(out, loose, ring, odom, label):
        """Approved rule: distinct geometry, ring fits, appearance agrees. -> (accepted, reason)."""
        if 'pose' not in out:
            return False, out['why']
        x, y, th = out['pose']
        geo = correction_for(out['pose'], odom)
        vis = [(c[1], c[2], c[3]) for c in n.corrections]
        vote, why = appearance_vote(n.learned if args.learned else None, geo, vis)
        print(f'  {label}: {len(ring)} beams, best x={x:+.2f} y={y:+.2f} '
              f'yaw={math.degrees(th):+.0f}, runner-up {out["ratio"]:.0%} '
              f'({"distinct" if out["ok"] else "ambiguous"}), ring score {out["score"]:.2f}; '
              f'appearance: {vote} - {why}', flush=True)
        old_vote, old_why = appearance_vote(None, geo, vis)
        old_ok = out['ok'] and out['score'] >= args.min_ring_score and old_vote == 'agree'
        print(f'    geometry-only method (RTAB-Map closures, logged): would '
              f'{"ACCEPT" if old_ok else "refuse"} - {old_why}', flush=True)
        if loose is not None:
            lp = loose['learned_pose']
            ok_loose = loose['ratio'] >= LOOSE_RATIO and loose['score'] >= args.min_ring_score
            print(f'    looser rule (logged only): learned pose ({lp[0]:+.2f}, {lp[1]:+.2f}, '
                  f'{math.degrees(lp[2]):+.0f}); best ring fit within 0.3 m scores '
                  f'{loose["ratio"]:.0%} of the global best -> would '
                  f'{"ACCEPT" if ok_loose else "refuse"}', flush=True)
        if out['ok'] and out['score'] >= args.min_ring_score and vote == 'agree':
            return True, why
        if not out['ok']:
            return False, f'geometry ambiguous (runner-up {out["ratio"]:.0%})'
        if out['score'] < args.min_ring_score:
            return False, f'ring fits the map poorly ({out["score"]:.2f})'
        if vote == 'disagree':
            return False, f'appearance DISAGREES with the geometric pose ({why})'
        return False, 'no appearance confirmation of the geometric pose yet'

    def adopt(out, ring, why, od):
        """Hint RTAB-Map with the CURRENT pose, check it took it and that the view fits the map.

        -> (True, (x, y, th, how)) or (False, reason). A refusal leaves the next viewpoint to try.
        """
        # The match is the pose when the ring was taken; the robot may have turned since.
        now = odom_pose()
        x, y, th = current_pose(out['pose'], od, now)
        print(f'  pose at ring time ({out["pose"][0]:+.2f}, {out["pose"][1]:+.2f}, '
              f'{math.degrees(out["pose"][2]):+.0f}) -> now ({x:+.2f}, {y:+.2f}, {math.degrees(th):+.0f}) '
              f'(odometry turned {math.degrees(wrap_angle(now[2] - od[2])):+.0f} deg since)', flush=True)
        gl.save_debug_png(args.match_png, grid, ring, out['pose'])
        print(f'  picture of the match: {args.match_png}', flush=True)
        n.hint(x, y, th)
        n.spin_for(4.0)
        try:
            mx, my, mth = n.map_pose()
        except Exception:  # noqa: BLE001
            return False, 'no map->base_footprint after the hint'
        dpos = math.hypot(mx - x, my - y)
        dyaw = abs(math.degrees(wrap_angle(mth - th)))
        if dpos > 0.30 or dyaw > 10:
            return False, f'RTAB-Map did not adopt the geometric pose ({dpos:.2f} m / {dyaw:.0f} deg off)'
        r = localisation_check.check(n, n.buf)
        print(f'  single-view check (gating): {r["verdict"]} - {r["why"]}', flush=True)
        if r['verdict'] == 'WRONG':
            return False, f'single-view check says the pose is WRONG ({r["why"]})'
        return True, (x, y, th,
                      f'geometric match x={x:+.2f} y={y:+.2f} yaw={math.degrees(th):+.0f} deg '
                      f'(runner-up {out["ratio"]:.0%}, ring score {out["score"]:.2f}); {why}; '
                      f'RTAB-Map adopted it; view check {r["verdict"]}')

    accepted = None; ring = None; out = None; reason = ''
    for spot in range(args.max_spots):
        col.pts, col.last_yaw, col.turned, col.frames = [], None, 0.0, 0
        n.status(False, f'spot {spot + 1}/{args.max_spots}: turning 360 deg to see the room')
        early = {'next': 0, 'job': None, 'hit': None}

        def early_stop(deg, spot=spot, early=early):
            """Early stop: once the learned views agree, try the approved rule on the partial ring."""
            job = early['job']
            if job is not None and job[0].done():
                (o, loose), r, od, d = job[0].result(), job[1], job[2], job[3]
                early['job'] = None
                ok, why = judge(o, loose, r, od, f'spot {spot + 1} at {d:.0f} deg (early check, '
                                                 f'{o.get("search_s", 0):.0f} s search, done at {deg:.0f} deg)')
                if ok:
                    early['hit'] = (o, r, why, od)
                    return True
            if (early['job'] is None and args.learned and n.learned
                    and n.learned.get('state') == 'agreed'
                    and early['next'] < len(args.early_check_deg)
                    and deg >= args.early_check_deg[early['next']]):
                while early['next'] < len(args.early_check_deg) and deg >= args.early_check_deg[early['next']]:
                    early['next'] += 1
                r = col.ring_in_robot_frame(grid.info.resolution)
                od = odom_pose()
                if len(r) >= 100:
                    early['job'] = (POOL.submit(geometry, r, od, False), r, od, deg)
            return False

        n.spin_continuous(360.0, 240, early_stop)
        if early['job'] is not None:
            early['job'][0].result()          # never leave a search running into the next spot
            print(f'  early check started at {early["job"][3]:.0f} deg did not finish before the turn ended',
                  flush=True)
        n.spin_for(1.0)
        if early['hit'] is not None:
            out, ring, why, od = early['hit']
            save_attempt(args, spot, ring, out, grid)
            ok, reason = adopt(out, ring, why, od)
            if ok:
                accepted = reason; break
        else:
            if math.degrees(col.turned) < args.min_turn:
                n.status(False, f'spot {spot + 1}: only turned {math.degrees(col.turned):.0f} deg '
                                '(obstacle within ~0.3 m?) - cannot see enough of the room')
                return 1
            ring = col.ring_in_robot_frame(grid.info.resolution)
            od = odom_pose()
            out, loose = geometry(ring, od)
            save_attempt(args, spot, ring, out, grid)
            ok, reason = judge(out, loose, ring, od, f'spot {spot + 1}')
            if ok:
                ok, reason = adopt(out, ring, reason, od)
                if ok:
                    accepted = reason; break
        if spot + 1 < args.max_spots:
            b, clear = most_open_bearing(ring)
            if clear < args.move + 0.5:
                n.status(False, f'{reason}; no open direction to move to (best {clear:.1f} m) - '
                                'move the robot to open space'); return 1
            print(f'  {reason}: moving {args.move:.1f} m towards the most open direction '
                  f'({math.degrees(b):+.0f} deg, {clear:.1f} m clear) - ROBOT DRIVES', flush=True)
            if not (n.turn_by(b) and n.drive_forward(args.move)):
                n.status(False, 'could not reach the next viewpoint (blocked)'); return 1
            n.clear_costmaps(local_only=True)
            n.spin_for(1.0)

    if accepted is None:
        n.status(False, f'NOT localised after {args.max_spots} viewpoints ({time.time() - t_start:.0f} s): '
                        f'{reason}')
        return 1
    x, y, th, how = accepted
    print(f'  ACCEPTED after {time.time() - t_start:.0f} s', flush=True)
    return go_live(n, args, x, y, th, how)


def accept_current(n, args):
    n.status(False, 'operator-confirmed pose: turning slowly for fresh views of the saved map')
    n.clear_costmaps(local_only=True)        # stale obstacles block the turn (see _run)
    n.spin_for(2.0)
    if len(n.agreeing(0.30, 10.0)) < args.min_closures:
        n.spin_continuous(360.0, 240, lambda _d: len(n.agreeing(0.30, 10.0)) >= args.min_closures)
    n.spin_for(2.0)
    try:
        mo = n.buf.lookup_transform('map', 'odom', rclpy.time.Time())
        x, y, th = n.map_pose()
    except Exception:  # noqa: BLE001
        n.status(False, 'operator-confirmed pose: no map->odom from RTAB-Map'); return 1
    cur = (mo.transform.translation.x, mo.transform.translation.y, yaw_of(mo.transform.rotation))
    vis = [(c[1], c[2], c[3]) for c in n.corrections]
    agree = [v for v in vis if same_correction(v, cur)]
    print(f'  current map->odom x={cur[0]:+.2f} y={cur[1]:+.2f} yaw={math.degrees(cur[2]):+.1f}; '
          f'visual closures {len(agree)}/{len(vis)} agree', flush=True)
    if len(agree) < args.min_closures:
        n.status(False, f'operator-confirmed pose NOT accepted: only {len(agree)}/{len(vis)} visual '
                        f'closures over one turn agree (need {args.min_closures})')
        return 1
    r = localisation_check.check(n, n.buf)
    print(f'  single-view check: {r["verdict"]} - {r["why"]}', flush=True)
    if r['verdict'] != 'OK':
        n.status(False, f'operator-confirmed pose NOT accepted: view does not match the map ({r["why"]})')
        return 1
    return go_live(n, args, x, y, th,
                   f'OPERATOR-CONFIRMED x={x:+.2f} y={y:+.2f} yaw={math.degrees(th):+.0f} deg; '
                   f'{len(agree)}/{len(vis)} visual closures agree; view check {r["why"]}')


def go_live(n, args, x, y, th, how):
    n.clear_costmaps()
    n.set_rtabmap_param('Vis/MinInliers', args.map_min_inliers)    # strict before mapping
    mode = 'localisation (map frozen)'
    if args.then_mapping:
        try:
            here = n.map_pose()
        except Exception:  # noqa: BLE001
            here = (x, y, th)
        ok, why = n.join_saved_map(here, n.first_id or args.saved_below or 10**9)
        if ok:
            mode = 'MAPPING, joined to the saved map'
            print(f'  {why}', flush=True)
        else:
            # Never navigate in a disconnected session: back to localisation.
            print(f'  WARNING: could not join the saved map ({why}) - returning to '
                  'localisation mode, map frozen', flush=True)
            n.set_localisation_mode(); n.spin_for(1.0); n.hint(x, y, th); n.spin_for(3.0)
    n.status(True, f'{how}; mode: {mode}')
    return 0

if __name__ == '__main__':
    sys.exit(main())
