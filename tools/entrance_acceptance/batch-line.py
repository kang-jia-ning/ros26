#!/usr/bin/env python3
"""Print a one-line summary of a finished acceptance run for the batch log."""
import json
import sys
from pathlib import Path

run, category = Path(sys.argv[1]), sys.argv[2]
result = json.loads((run / category / 'result.json').read_text())
done = ','.join(result.get('done') or [])
samples = (result.get('settled') or {}).get('samples') or []
drop_mm = samples[-1]['distance'] * 1000.0 if samples else float('nan')
coverage = result.get('contact_coverage') or {}
log = run / 'launch.log'
text = log.read_text(errors='replace') if log.exists() else ''
print('done=[%s] drop=%.1fmm wall=%.1fs sim=%.1fs stalled=%d strafe=%d covers=%s contacts=%d' % (
    done, drop_mm, result.get('task_wall_s') or float('nan'),
    result.get('task_sim_s') or float('nan'), text.count('STALLED'),
    text.count('strafing '), coverage.get('covers_task'),
    len(coverage.get('robot_wall_or_cone_contacts') or [])))
