"""Multi-view agreement: single-view poses -> one map->odom correction, or no decision."""

import math

from .pose import wrap

AGREE_M, AGREE_DEG = 0.30, 10.0
MIN_VIEWS = 2
MIN_SPREAD_DEG = 30.0       # agreeing views must look in different directions


def se2_compose(a, b):
    """a * b for planar poses (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def se2_inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2]))


def correction(map_pose, odom_pose):
    """map->odom implied by the robot's pose in the map and in odom at the same instant."""
    return se2_compose(map_pose, se2_inv(odom_pose))


def same(c1, c2, m=AGREE_M, deg=AGREE_DEG):
    return (math.hypot(c1[0] - c2[0], c1[1] - c2[1]) <= m and
            abs(math.degrees(wrap(c1[2] - c2[2]))) <= deg)


def heading_spread_deg(yaws):
    """Largest angle between any two headings."""
    best = 0.0
    for i, a in enumerate(yaws):
        for b in yaws[i + 1:]:
            best = max(best, abs(math.degrees(wrap(a - b))))
    return best


class ViewAccumulator:
    """Collects matched views; decide() says whether they agree on one correction."""

    def __init__(self):
        self.views = []         # dicts: correction, odom_yaw, inliers, t

    def add(self, map_pose, odom_pose, inliers, t):
        v = {'correction': correction(map_pose, odom_pose), 'odom_yaw': odom_pose[2],
             'inliers': inliers, 't': t}
        self.views.append(v)
        return v

    def groups(self):
        """Views grouped around each view's correction; largest groups first."""
        out = []
        for v in self.views:
            g = [w for w in self.views if same(w['correction'], v['correction'])]
            if not any(set(map(id, g)) == set(map(id, h)) for h in out):
                out.append(g)
        return sorted(out, key=lambda g: (-len(g), -sum(w['inliers'] for w in g)))

    def decide(self):
        """{'state': 'agreed' | 'waiting' | 'conflict', 'correction', 'views', 'spread_deg', 'why'}."""
        if not self.views:
            return {'state': 'waiting', 'why': 'no matched view yet'}
        gs = self.groups()
        best = gs[0]
        spread = heading_spread_deg([w['odom_yaw'] for w in best])
        others = [w for w in self.views if all(w is not b for b in best)]
        rival = next((g for g in gs[1:] if len(g) >= MIN_VIEWS and
                      not any(w in best for w in g)), None)
        # Mean correction of the group; yaw averaged on the circle.
        n = len(best)
        cx = sum(w['correction'][0] for w in best) / n
        cy = sum(w['correction'][1] for w in best) / n
        cyaw = math.atan2(sum(math.sin(w['correction'][2]) for w in best),
                          sum(math.cos(w['correction'][2]) for w in best))
        out = {'correction': (cx, cy, cyaw), 'views': n, 'spread_deg': spread,
               'disagreeing': len(others)}
        if rival is not None:
            out.update(state='conflict', why=f'{len(rival)} views agree on a different place')
        elif n >= MIN_VIEWS and spread >= MIN_SPREAD_DEG:
            out.update(state='agreed', why=f'{n} views over {spread:.0f} deg agree'
                       + (f'; {len(others)} lone view(s) disagree' if others else ''))
        else:
            out.update(state='waiting', why=f'{n} agreeing view(s) over {spread:.0f} deg')
        return out


def appearance_vote(learned, geo_corr, rtab_corrs):
    """Does appearance confirm the geometric correction? -> ('agree' | 'disagree' | 'none', why).

    learned: the relocaliser's decision dict (or None); rtab_corrs: RTAB-Map closure corrections.
    """
    if learned and learned.get('state') == 'conflict':
        return 'disagree', f'learned relocaliser: {learned.get("why")}'
    if learned and learned.get('state') == 'agreed':
        c = tuple(learned['correction'])
        if same(c, geo_corr):
            return 'agree', f'learned relocaliser agrees ({learned.get("why")})'
        d = math.hypot(c[0] - geo_corr[0], c[1] - geo_corr[1])
        return 'disagree', (f'learned relocaliser disagrees by {d:.2f} m / '
                            f'{abs(math.degrees(wrap(c[2] - geo_corr[2]))):.0f} deg')
    agree = [r for r in rtab_corrs if same(r, geo_corr)]
    if agree:
        return 'agree', f'{len(agree)}/{len(rtab_corrs)} RTAB-Map closures agree'
    if rtab_corrs:
        return 'disagree', f'{len(rtab_corrs)} RTAB-Map closure(s) disagree'
    return 'none', 'no appearance confirmation yet'
