#!/usr/bin/env python3
"""Stop only processes belonging to one acceptance run and record the outcome."""
import json
import os
from pathlib import Path
import signal
import sys
import time

run = Path(sys.argv[1]).resolve()
assert run.parent == Path('/home/ucar/gazebo_evidence/parking-resume-20261116')
report = {'run': str(run), 'started_wall': time.time(), 'signals': [], 'ownership_errors': []}
excluded = set()
parent = os.getpid()
while parent > 1 and parent not in excluded:
    excluded.add(parent)
    try:
        parent = int(Path('/proc', str(parent), 'stat').read_text().split(') ', 1)[1].split()[1])
    except (FileNotFoundError, ProcessLookupError):
        break


def context(pid):
    try:
        p = Path('/proc', str(pid))
        stat = (p / 'stat').read_text().split(') ', 1)[1].split()
        if stat[0] == 'Z':
            return None
        # Every launched run process inherits ROS_LOG_DIR, PULSE_* or the
        # dedicated audio runtime path. A path mentioned only in another
        # terminal's tail/cat command is not proof that we own that process.
        environment = (p / 'environ').read_bytes()
        return {'pid': pid, 'start_ticks': stat[19],
                'owned': str(run).encode() in environment,
                'cmd': (p / 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')}
    except (FileNotFoundError, ProcessLookupError, PermissionError):
        return None


def belonging():
    return [entry for p in Path('/proc').iterdir() if p.name.isdigit() and
            int(p.name) not in excluded and (entry := context(int(p.name))) and entry['owned']]


def send(entry, sig):
    current = context(entry['pid'])
    if not current:
        return
    if current['start_ticks'] != entry['start_ticks'] or not current['owned']:
        report['ownership_errors'].append(entry)
        return
    os.kill(entry['pid'], sig)
    report['signals'].append({'pid': entry['pid'], 'signal': signal.Signals(sig).name})


# Normally audit has already reached its terminal and exited. On a shell error,
# interrupt it first so its finally block retains the observed failure evidence.
for pidfile in run.glob('*/audit.pid'):
    entry = context(int(pidfile.read_text()))
    if entry:
        if entry['owned']:
            send(entry, signal.SIGINT)
        else:
            report['ownership_errors'].append(entry)
deadline = time.monotonic() + 5
while time.monotonic() < deadline and any('audit.py' in e['cmd'] for e in belonging()):
    time.sleep(0.1)

initial = belonging()
report['initial_processes'] = initial
launch_file = run / 'launch.pid'
launch = context(int(launch_file.read_text())) if launch_file.exists() else None
if launch:
    if launch['owned']:
        send(launch, signal.SIGINT)
    else:
        report['ownership_errors'].append(launch)
# Give roslaunch time to shut down its own ROS/Gazebo children normally.
deadline = time.monotonic() + 20
while launch and time.monotonic() < deadline and context(launch['pid']):
    time.sleep(0.2)
for entry in belonging():
    send(entry, signal.SIGTERM)
deadline = time.monotonic() + 8
while time.monotonic() < deadline and belonging():
    time.sleep(0.2)
report['remaining_processes'] = belonging()
report['finished_wall'] = time.time()
launch_log = run / 'launch.log'
report['shutdown_issues'] = [line for line in launch_log.read_text(errors='replace').splitlines()
                            if 'escalating to SIG' in line or
                            'Controller Spawner error while taking down controllers' in line] if launch_log.exists() else []
report['no_remaining_processes_verified'] = not report['remaining_processes'] and not report['ownership_errors']
report['clean_exit_verified'] = (report['no_remaining_processes_verified'] and
                                 launch_log.exists() and not report['shutdown_issues'])
(run / 'process-exit.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
print(json.dumps(report, ensure_ascii=False, indent=2))
sys.exit(0 if report['clean_exit_verified'] else 91)
