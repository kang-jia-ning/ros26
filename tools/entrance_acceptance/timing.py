#!/usr/bin/env python3
"""Derive repeatable simulation/monotonic-wall timings from raw observer events."""
import json
from pathlib import Path
import sys


def summarize(task):
    events = [json.loads(line) for line in (task / 'events.jsonl').read_text().splitlines()]
    result = json.loads((task / 'result.json').read_text())
    statuses = [e for e in events if e.get('kind') == 'status']

    def first(prefix):
        return next((e for e in statuses if e['value'].startswith(prefix)), None)

    def span(start, end):
        valid = bool(start and end and end['t'] >= start['t'] and
                     start.get('wall') is not None and end.get('wall') is not None and
                     end['wall'] >= start['wall'])
        return {'start': start, 'end': end, 'sim_s': end['t'] - start['t'] if valid else None,
                'wall_s': end['wall'] - start['wall'] if valid else None,
                'verification': 'measured' if valid else '未验证：缺少有序边界或墙钟记录'}

    nav_start = first('pickup survey viewpoint: move_base goal')
    entry_end = first(('warehouse park spot: move_base 到位',
                       'warehouse park spot: reached with checked forward approach'))
    record = {
        'source': str(task / 'events.jsonl'),
        'clock_basis': 'event.t = ROS simulation; event.wall = time.monotonic seconds',
        'segments_do_not_sum_to_whole': True,
        'pickup_navigation': span(nav_start, first('pickup survey viewpoint: move_base 到位')),
        'find_warehouse_sign': span(first('warehouse sign search: started') or
                                    first('warehouse OCR viewpoint: move_base goal'), result.get('ocr')),
        'warehouse_entry': span(result.get('warehouse_nav'), entry_end),
        'stopped_to_grasp': span(result.get('stopped'), result.get('grasp')),
        'whole': span(result.get('start'), result.get('end')),
        'pickup_including_sweeps': span(nav_start, result.get('stopped')),
        'warehouse_surroundings_scan': span(entry_end, first('warehouse base stopped')),
        'warehouse_ocr_after_viewpoint': span(first('warehouse OCR viewpoint: move_base 到位'), result.get('ocr')),
    }
    (task / 'timing.json').write_text(json.dumps(record, ensure_ascii=False, indent=2) + '\n')
    return record


if __name__ == '__main__':
    print(json.dumps(summarize(Path(sys.argv[1])), ensure_ascii=False, indent=2))
