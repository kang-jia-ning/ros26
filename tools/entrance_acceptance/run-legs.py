#!/usr/bin/env python3
# Per-leg timing, base clearance and standstill summary of one finished acceptance run.
# usage: run-legs.py <run dir> <category>
# All times are simulation seconds read from <category>/audit.log and <category>/trace.jsonl.
import json
import math
import sys
from pathlib import Path

CUBE_FOR = {'Food': 'cube_0', 'Daily_Necessities': 'cube_1', 'Electronics': 'cube_2'}
BODY_X, BODY_Y = (-0.165, 0.19), (-0.133, 0.133)   # base collision box, metres
CONE_R = 0.08                                     # assumed cone footprint radius, metres
STILL_SPEED, STILL_YAW, STILL_MIN = 0.01, 0.02, 3.0
TIGHT = 0.05                                      # net cone gap below which the base is squeezing through
MARKS = ('STALLED', 'strafing ', 'strafe blocked by', 'strafe stopped by', 'safety stop',
         'no safe forward or lateral route', 'deadlock box armed')


def box_gap(px, py, yaw, ox, oy):
    # distance from the base rectangle edge to a point; 0 when the point is inside
    dx, dy = ox - px, oy - py
    lx = math.cos(yaw) * dx + math.sin(yaw) * dy
    ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
    ex = max(BODY_X[0] - lx, lx - BODY_X[1], 0.0)
    ey = max(BODY_Y[0] - ly, ly - BODY_Y[1], 0.0)
    return math.hypot(ex, ey)


def leg_point(msg):
    if 'move_base goal (' in msg:
        label, rest = msg.split(': move_base goal (', 1)
        nums = rest.replace(')', ' ').replace(',', ' ').split()
        return 'goal', label.strip(), [float(v) for v in nums[:2]]
    if 'move_base ' in msg and 'goal' not in msg and '(' in msg and ')' in msg:
        label, rest = msg.rsplit(': move_base ', 1)
        body = rest[rest.index('(') + 1:rest.rindex(')')]
        nums = [float(v) for v in body.replace(',', ' ').split()]
        if len(nums) >= 2:
            return 'arrive', label.strip(), nums[:2]
    return None


def quiet(a, b):
    # both samples at rest and adjacent in time
    return (b[0] - a[0] < 1.5 and math.hypot(a[4], a[5]) < STILL_SPEED
            and math.hypot(b[4], b[5]) < STILL_SPEED and abs(a[6]) < STILL_YAW and abs(b[6]) < STILL_YAW)


def main():
    run, category = Path(sys.argv[1]), sys.argv[2]
    events = []
    for raw in (run / category / 'audit.log').read_text(errors='replace').splitlines():
        parts = raw.strip().split(None, 2)
        if len(parts) == 3:
            try:
                events.append((float(parts[0]), parts[1], parts[2]))
            except ValueError:
                pass
    t_ready = next(t for t, kind, msg in events if kind == 'ready')
    t_done = next((t for t, kind, msg in events if kind == 'done'), events[-1][0])
    t_grasp = next((t for t, kind, msg in events if msg.startswith('grasp state: GRASPING')), None)

    rows = []
    trace_path = run / category / 'trace.jsonl'
    if trace_path.exists():
        for raw in trace_path.read_text(errors='replace').splitlines():
            try:
                rows.append(json.loads(raw))
            except ValueError:
                pass
    odom = [r['odom'] for r in rows if isinstance(r.get('odom'), list) and len(r['odom']) >= 7]
    cmd = [r['cmd_vel'] for r in rows if isinstance(r.get('cmd_vel'), list) and len(r['cmd_vel']) >= 4]

    legs, pending = [], {}
    for t, kind, msg in events:
        if 'STALLED' in msg:
            label = msg.split(':')[0].strip()
            if label in pending:
                t0, goal = pending.pop(label)
                legs.append({'label': label, 't0': t0, 't1': t, 'goal': goal, 'stalled': True})
            continue
        point = leg_point(msg)
        if point is None:
            continue
        what, label, xy = point
        if what == 'goal':
            pending[label] = (t, xy)
        elif label in pending:
            t0, goal = pending.pop(label)
            legs.append({'label': label, 't0': t0, 't1': t, 'goal': goal, 'stalled': False})
    for leg in legs:
        pts = [o for o in odom if leg['t0'] <= o[0] <= leg['t1']]
        path = still = 0.0
        for a, b in zip(pts, pts[1:]):
            path += math.hypot(b[1] - a[1], b[2] - a[2])
            if quiet(a, b):
                still += b[0] - a[0]
        leg['path'], leg['still'] = path, still
        leg['gap'] = (math.hypot(pts[-1][1] - leg['goal'][0], pts[-1][2] - leg['goal'][1])
                      if pts else float('nan'))

    episodes = []
    i = 1
    while i < len(odom):
        if not quiet(odom[i - 1], odom[i]):
            i += 1
            continue
        j = i
        while j < len(odom) and quiet(odom[j - 1], odom[j]):
            j += 1
        t0, t1 = odom[i - 1][0], odom[j - 1][0]
        if t_ready <= t0 and t1 <= t_done + 0.5 and t1 - t0 >= STILL_MIN:
            window = [c for c in cmd if t0 <= c[0] <= t1]
            zero = sum(1 for c in window if abs(c[1]) + abs(c[2]) + abs(c[3]) < 1e-3)
            active = next((leg['label'] for leg in legs if leg['t0'] <= t0 <= leg['t1']), 'arm/other')
            episodes.append((t0, t1, zero, len(window), active))
        i = j

    objs = {}
    layout_path = run / 'initial-layout.json'
    if layout_path.exists():
        for name, v in json.loads(layout_path.read_text()).get('objects', {}).items():
            if name != 'car3' and isinstance(v, dict) and len(v.get('xyz') or []) >= 2:
                objs[name] = (float(v['xyz'][0]), float(v['xyz'][1]))
    carried = CUBE_FOR.get(category)
    best_cone, best_cube, tight, prev = (9.0, '', 0.0), (9.0, '', 0.0), 0.0, None
    for o in odom:
        if not t_ready <= o[0] <= t_done:
            continue
        gap_cone = 9.0
        for name, (ox, oy) in objs.items():
            if name == carried and t_grasp is not None and o[0] > t_grasp:
                continue
            gap = box_gap(o[1], o[2], o[3], ox, oy)
            if name.startswith('cone'):
                gap_cone = min(gap_cone, gap)
                if gap < best_cone[0]:
                    best_cone = (gap, name, o[0])
            elif gap < best_cube[0]:
                best_cube = (gap, name, o[0])
        if gap_cone - CONE_R < TIGHT and prev is not None and o[0] - prev < 1.5:
            tight += o[0] - prev
        prev = o[0]

    log = run / 'launch.log'
    text = log.read_text(errors='replace') if log.exists() else ''
    marks = {m: text.count(m) for m in MARKS}

    nav = sum(leg['t1'] - leg['t0'] for leg in legs)
    print('== %s %s: task %.1f sim s = nav %.1f s (%d legs) + arm/other %.1f s; odom %d, cmd %d samples' % (
        run.name, category, t_done - t_ready, nav, len(legs), t_done - t_ready - nav, len(odom), len(cmd)))
    print('        t0    dur   path  still    gap  label')
    for leg in legs:
        print('%s %8.2f %6.1f %6.2f %6.1f %6.3f  %s' % (
            'S' if leg['stalled'] else ' ', leg['t0'], leg['t1'] - leg['t0'], leg['path'], leg['still'],
            leg['gap'], leg['label']))
    total_still = sum(e[1] - e[0] for e in episodes)
    print('standstill >= %.0f s during the task: %d episode(s), %.1f s in total' % (STILL_MIN, len(episodes), total_still))
    for t0, t1, zero, total, active in sorted(episodes, key=lambda e: e[0] - e[1])[:5]:
        print('  %8.2f - %8.2f  %5.1f s  cmd zero %d/%d  during %s' % (t0, t1, t1 - t0, zero, total, active))
    print('closest cone %s: centre gap %.3f m at %.2f s (net %.3f m); time with net gap < %.2f m: %.1f s' % (
        best_cone[1], best_cone[0], best_cone[2], best_cone[0] - CONE_R, TIGHT, tight))
    print('closest cube %s: centre gap %.3f m at %.2f s' % (best_cube[1], best_cube[0], best_cube[2]))

    marks = {m: text.count(m) for m in MARKS}
    print('launch.log marks: ' + '  '.join('%s=%d' % (m.strip(), n) for m, n in marks.items()))
    print('-- events')
    skip = MARKS + ('warehouse initial upstream', 'pickup camera sweep')
    elapsed = t_done - t_ready
    print('grasp locked   %6.1f s (%4.1f%%)  %s' % (
        (t_grasp - t_ready) if t_grasp else float('nan'),
        100.0 * ((t_grasp - t_ready) / elapsed if t_grasp else float('nan')), 'in place'))
    for t, kind, msg in events:
        if kind not in ('status', 'done', 'announce') or not t_ready <= t <= t_done + 1:
            continue
        if any(tok in msg for tok in skip) or ': move_base goal' in msg:
            continue
        if msg.startswith(('folding arm', 'base stopped at pick spot', 'opening gripper and extending',
                           'grasp: extending', 'grasp: target verified', 'grasp state: GRASPING',
                           'lifting arm', 'warehouse sign search', 'warehouse OCR viewpoint: move_base',
                           'warehouse park spot: move_base', 'warehouse base stopped', 'guiding TCP',
                           'lowering arm', 'opening gripper to release', 'cube dropped',
                           'warehouse exit', 'terminal result')) or msg.startswith(('warehouse OCR:', 'done', 'announce')):
            print('%8.2f %+6.1f  %s' % (t, t - t_ready, msg[:96]))


if __name__ == '__main__':
    main()
