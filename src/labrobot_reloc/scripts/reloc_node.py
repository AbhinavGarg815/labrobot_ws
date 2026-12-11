#!/usr/bin/env python3
"""Learned relocalisation node: queries camera views while the robot turns and reports.

    ros2 run labrobot_reloc reloc_node.py                  # until localised + 20 s, or 15 min
    ros2 run labrobot_reloc reloc_node.py --duration 300 --no-record

Never sets a pose itself. Publishes its multi-view decision on /labrobot/reloc/decision
(latched JSON); auto_localise.py decides whether to use it. Run on its own it is shadow mode.
Writes docs/logs/reloc/reloc_<time>.jsonl and the queried frames (for offline replay),
then compares every view with RTAB-Map's final pose.
"""

import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import argparse  # noqa: E402
import json  # noqa: E402
import math  # noqa: E402
import sys  # noqa: E402
import time  # noqa: E402

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
import tf2_ros  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,  # noqa: E402
                       qos_profile_sensor_data)
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402

from labrobot_follow.odom_pose import OdomPoseBuffer, yaw_of  # noqa: E402
from labrobot_reloc.place_db import DEFAULT_DIR, PlaceDB  # noqa: E402
from labrobot_reloc.pose import wrap  # noqa: E402
from labrobot_reloc.relocaliser import Relocaliser  # noqa: E402
from labrobot_reloc.views import ViewAccumulator, se2_compose  # noqa: E402

COLOUR = '/camera/camera/color/image_raw'
INFO = '/camera/camera/color/camera_info'


def mem_available_mb():
    with open('/proc/meminfo') as f:
        for line in f:
            if line.startswith('MemAvailable'):
                return int(line.split()[1]) / 1024
    return 0.0


class Shadow(Node):
    def __init__(self, a, out_dir):
        super().__init__('reloc_node')
        self.a, self.out_dir = a, out_dir
        self.odom = OdomPoseBuffer(maxlen=1000)
        self.img = None
        self.K = None
        self.localised = False
        self.loc_status = ''
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 50)
        self.create_subscription(Image, COLOUR, self.on_img, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, INFO, self.on_info, qos_profile_sensor_data)
        self.create_subscription(Bool, '/labrobot/localised', self.on_loc, latched)
        self.create_subscription(String, '/labrobot/localisation_status', self.on_status, latched)
        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)
        self.pub = self.create_publisher(String, '/labrobot/reloc/decision', latched)

    def publish(self, d):
        self.pub.publish(String(data=json.dumps(d, default=list)))

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.odom.add(m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, p.x, p.y,
                      yaw_of(q.x, q.y, q.z, q.w))

    def on_img(self, m):
        self.img = m

    def on_info(self, m):
        self.K = np.array(m.k).reshape(3, 3)

    def on_loc(self, m):
        self.localised = m.data

    def on_status(self, m):
        self.loc_status = m.data

    def map_odom(self):
        try:
            t = self.tf.lookup_transform('map', 'odom', rclpy.time.Time())
        except Exception:  # noqa: BLE001
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y, yaw_of(q.x, q.y, q.z, q.w))


def to_rgb(m):
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
    return a[:, :, :3] if m.encoding == 'rgb8' else cv2.cvtColor(a[:, :, :3], cv2.COLOR_BGR2RGB)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--db', default=DEFAULT_DIR)
    ap.add_argument('--duration', type=float, default=900.0, help='stop after this many seconds')
    ap.add_argument('--after-localised', type=float, default=20.0,
                    help='stop this long after /labrobot/localised turns true')
    ap.add_argument('--every-deg', type=float, default=20.0, help='query after this much turn')
    ap.add_argument('--every-s', type=float, default=5.0, help='or after this long')
    ap.add_argument('--min-free-mb', type=float, default=1800.0,
                    help='refuse to load the models with less RAM available')
    ap.add_argument('--no-record', action='store_true', help='do not save the queried frames')
    ap.add_argument('--out', default=os.path.expanduser('~/ros2_ws/docs/logs/reloc'))
    a, _ = ap.parse_known_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    free = mem_available_mb()
    if free < a.min_free_mb:
        print(f'  only {free:.0f} MB RAM available (< {a.min_free_mb:.0f}) - not loading the models')
        return 1
    stamp = time.strftime('%Y%m%d_%H%M%S')
    out_dir = os.path.join(a.out, f'reloc_{stamp}')
    os.makedirs(out_dir, exist_ok=True)
    log = open(os.path.join(a.out, f'reloc_{stamp}.jsonl'), 'w')

    db = PlaceDB(a.db)
    t_load = time.time()
    rel = Relocaliser(db)
    print(f'  models loaded in {time.time() - t_load:.1f} s; RAM available {mem_available_mb():.0f} MB '
          f'(was {free:.0f}); place DB {len(db)} keyframes', flush=True)

    rclpy.init()
    n = Shadow(a, out_dir)
    acc = ViewAccumulator()
    t0 = time.time()
    last_yaw, last_t, t_localised, t_agreed = None, 0.0, None, None
    k_checked = False
    n.publish({'state': 'waiting', 'why': 'ready', 'views': 0, 't': 0.0})
    print('  RELOC READY - decisions on /labrobot/reloc/decision; never sets a pose', flush=True)
    try:
        while rclpy.ok() and time.time() - t0 < a.duration:
            rclpy.spin_once(n, timeout_sec=0.05)
            if n.localised and t_localised is None:
                t_localised = time.time()
                print(f'  normal localisation says LOCALISED at {t_localised - t0:.0f} s: {n.loc_status}',
                      flush=True)
            if t_localised and time.time() - t_localised > a.after_localised:
                break
            m = n.img
            if m is None:
                continue
            ts = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
            op = n.odom.at(ts)
            if op is None:
                continue
            if not k_checked and n.K is not None:
                k_checked = True
                if abs(n.K[0, 0] - db.K[0, 0]) > 0.01 * db.K[0, 0]:
                    print(f'  WARNING: camera fx {n.K[0, 0]:.1f} differs from the map\'s {db.K[0, 0]:.1f}')
            turned = 999.0 if last_yaw is None else abs(math.degrees(wrap(op[2] - last_yaw)))
            if turned < a.every_deg and time.time() - last_t < a.every_s:
                continue
            n.img = None
            rgb = to_rgb(m)
            v = rel.query(rgb)
            last_yaw, last_t = op[2], time.time()
            rec = {'t': round(time.time() - t0, 2), 'stamp': ts, 'odom': list(op), 'verdict': v['verdict'],
                   'pose': None if v['pose'] is None else list(v['pose']), 'inliers': v['inliers'],
                   'why': v['why'], 'ms': {k: round(x) for k, x in v['ms'].items()},
                   'cands': [(c['id'], round(c['sim'], 3), c['inliers'], c['coverage'], c['plausible'])
                             for c in v['candidates']],
                   'autoloc': n.loc_status}
            if v['verdict'] == 'match':
                view = acc.add(v['pose'], op, v['inliers'], rec['t'])
                rec['correction'] = list(view['correction'])
            d = acc.decide()
            rec['decision'] = {k: (list(x) if isinstance(x, tuple) else x) for k, x in d.items()}
            n.publish(dict(rec['decision'], t=rec['t'], single=v['verdict']))
            if d['state'] == 'agreed' and t_agreed is None:
                t_agreed = rec['t']
            if not a.no_record:
                fn = os.path.join(out_dir, f'{ts:.3f}.jpg')
                cv2.imwrite(fn, cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 95])
                rec['frame'] = os.path.basename(fn)
            log.write(json.dumps(rec) + '\n'); log.flush()
            pose = '' if v['pose'] is None else \
                f' map ({v["pose"][0]:+.2f}, {v["pose"][1]:+.2f}, {math.degrees(v["pose"][2]):+.0f} deg)'
            print(f'  {rec["t"]:6.1f} s  odom yaw {math.degrees(op[2]):+4.0f}  {v["verdict"]:9s} '
                  f'{v["inliers"]:3d} inl{pose}  -> {d["state"]}: {d["why"]}  '
                  f'[{sum(v["ms"].values()):.0f} ms]', flush=True)
    except KeyboardInterrupt:
        pass
    rel.close()

    # Compare every view with RTAB-Map's final map->odom (after the normal method localised).
    mo = n.map_odom()
    rows = [json.loads(line) for line in open(log.name)]
    summary = {'queries': len(rows), 'matched': sum(r['verdict'] == 'match' for r in rows),
               'ambiguous': sum(r['verdict'] == 'ambiguous' for r in rows),
               'none': sum(r['verdict'] == 'none' for r in rows),
               'first_agreed_s': t_agreed, 'normal_localised_s': None if t_localised is None
               else round(t_localised - t0, 1), 'normal_status': n.loc_status,
               'final_decision': acc.decide() if acc.views else None,
               'rtabmap_map_odom': mo}
    if mo is not None:
        errs = []
        for r in rows:
            if r['pose'] is None:
                continue
            ref = se2_compose(mo, tuple(r['odom']))
            e = (math.hypot(r['pose'][0] - ref[0], r['pose'][1] - ref[1]),
                 abs(math.degrees(wrap(r['pose'][2] - ref[2]))))
            errs.append((r['t'], r['verdict'], r['inliers']) + e)
        summary['view_vs_rtabmap'] = errs
        if acc.views:
            c = acc.decide()['correction']
            summary['correction_vs_rtabmap'] = (math.hypot(c[0] - mo[0], c[1] - mo[1]),
                                                abs(math.degrees(wrap(c[2] - mo[2]))))
    with open(os.path.join(a.out, f'reloc_{stamp}_summary.json'), 'w') as f:
        json.dump(summary, f, indent=1, default=list)
    print(f'\n  {summary["queries"]} queries: {summary["matched"]} match, {summary["ambiguous"]} ambiguous, '
          f'{summary["none"]} none; learned method agreed at {t_agreed} s; normal method localised at '
          f'{summary["normal_localised_s"]} s', flush=True)
    if mo is not None:
        for t, verdict, inl, em, ed in summary['view_vs_rtabmap']:
            print(f'    {t:6.1f} s {verdict:9s} {inl:3d} inl: {em * 100:5.0f} cm / {ed:4.1f} deg from RTAB-Map')
        if 'correction_vs_rtabmap' in summary:
            em, ed = summary['correction_vs_rtabmap']
            print(f'  agreed correction vs RTAB-Map: {em * 100:.0f} cm / {ed:.1f} deg')
    else:
        print('  no map->odom from RTAB-Map - views not compared')
    print(f'  log: {log.name}', flush=True)
    log.close()
    n.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
