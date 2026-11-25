#!/usr/bin/env python3
"""Summarise a coverage batch: one line per run, plus layout and planner counters.

usage: batch-summary.py <prefix>-<n>-<category> [more labels...]
Each label is resolved through <evidence>/<label>.path, written by run-layout.sh.
"""
import json
import math
import re
import sys
from pathlib import Path

ROOT = Path('/home/ucar/gazebo_evidence/parking-resume-20261116')
CUBES = {'Food': 'cube_0', 'Daily_Necessities': 'cube_1', 'Electronics': 'cube_2'}


def load(path):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return None


def found_category(run, category):
    # pickup_vision announces which cube matched the requested label through a
    # sim_collab status line, so it is in audit.log (or result.json), not in
    # trace.jsonl, which only holds odom samples.
    for path in (run / category / 'audit.log', run / category / 'result.json'):
        if not path.exists():
            continue
        text = path.read_text(errors='replace')
        for line in text.splitlines():
            if 'confirmed' in line and 'at (' in line:
                return line
        hit = re.search(r'pickup vision:\\s+confirmed[^)]*at \(([-0-9.]+), ([^,]+)', text)
        if hit:
            return hit.group(0)
    return None


def layout_xy(run):
    doc = load(run / 'initial-layout.json')
    if not doc:
        return None
    out = {}
    for name, v in (doc.get('objects') or {}).items():
        if name != 'car3' and isinstance(v, dict) and len(v.get('xyz') or []) >= 2:
            out[name] = (float(v['xyz'][0]), float(v['xyz'][1]))
    return out


def min_cone_gap(run, category):
    # base rectangle to nearest cone at the closest approach during the run
    xy = layout_xy(run)
    trace = run / category / 'trace.jsonl'
    if not xy or not trace.exists():
        return None
    cones = {k: v for k, v in xy.items() if k.startswith('cone')}
    best, at = 9.0, None
    for line in trace.read_text(errors='replace').splitlines():
        try:
            row = json.loads(line)
        except ValueError:
            continue
        od = row.get('odom') or []
        if len(od) < 4:
            continue
        c, s = math.cos(od[3]), math.sin(od[3])
        for name, (ox, oy) in cones.items():
            dx, dy = ox - od[1], oy - od[2]
            lx = c * dx + s * dy
            ly = -s * dx + c * dy
            gap = math.hypot(max(-0.165 - lx, lx - 0.19, 0.0), max(-0.133 - ly, ly - 0.133, 0.0))
            if gap < best:
                best, at = gap, row.get('t')
    return (best, at)


def main():
    rows, total, passed = [], 0, 0
    for label in sys.argv[1:]:
        total += 1
        p = ROOT / (label + '.path')
        if not p.exists():
            rows.append([label, 'no path file'])
            continue
        run = Path(p.read_text().strip())
        probe = label.split('-')
        category = next((c for c in CUBES if c in label), '?')
        res = load(run / category / 'result.json')
        log = run / 'launch.log'
        text = log.read_text(errors='replace') if log.exists() else ''
        if not res:
            rows.append([label, 'NO_RESULT', 'exit=' + str(load(run / 'run-exit-code.txt'))])
            continue
        done = (res.get('done') or ['?'])[0]
        ok = done.startswith('OK|')
        passed += 1 if ok else 0
        samples = (res.get('settled') or {}).get('samples') or []
        gap = min_cone_gap(run, category)
        # 品类与模型文件的对应是固定的（cube_0=Food, cube_1=Daily_Necessities,
        # cube_2=Electronics）；生成器打乱的是模型落在哪个区域。这里记录本单实际
        # 识别成功时车所在的 cube 编号，用来核对识别的是不是目标品类。
        hit = found_category(run, category)
        cube = '?'
        if hit:
            m = re.search(r'at \(([-0-9.]+), ([-0-9.]+)', hit)
            if m:
                x, y = float(m.group(1)), float(m.group(2))
                xy = layout_xy(run) or {}
                cube = min((k for k in xy if k.startswith('cube')), key=lambda k: math.hypot(xy[k][0] - x, xy[k][1] - y), default='?')
                cube = '%s(%.2f,%.2f)' % (cube, x, y)
        sim_s = res.get('task_sim_s') or float('nan')
        wall_s = res.get('task_wall_s') or float('nan')
        ratio = sim_s / wall_s if wall_s and wall_s == wall_s and wall_s > 0 else float('nan')
        degraded = 'DEGRADED' if ratio == ratio and ratio < 0.20 else ('ok' if ratio == ratio else '?')
        rows.append([
            label, 'PASS' if ok else 'FAIL', done,
            '%.1f' % ((samples[-1]['distance'] * 1000) if samples else float('nan')),
            '%.0f' % sim_s,
            '%.0f' % wall_s,
            '%.2f' % ratio if ratio == ratio else '-',
            degraded,
            str(text.count('STALLED')), str(text.count('strafing ')),
            str(text.count('no safe forward or lateral route')),
            str(text.count('Aborting because a valid control')),
            str(len((res.get('contact_coverage') or {}).get('robot_wall_or_cone_contacts') or [])),
            '%.3f' % gap[0] if gap else '-',
            cube,
        ])
    head = ['label', 'result', 'done', 'drop_mm', 'sim_s', 'wall_s', 'sim/wall', 'env',
            'stalled', 'strafe', 'no-route', 'abort', 'contacts', 'cone_m', 'cube']
    widths = [max(len(str(r[i])) for r in [head] + rows) for i in range(len(head))]
    line = lambda r: '  '.join(str(v).ljust(w) for v, w in zip(r, widths))
    print(line(head))
    for r in rows:
        print(line(r))
    print('passed %d/%d' % (passed, total))


if __name__ == '__main__':
    main()
