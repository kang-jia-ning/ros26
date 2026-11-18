#!/usr/bin/env python3
"""Stop one acceptance run in dependency order and retain shutdown evidence.

Gazebo must keep serving controller_manager until the spawner has stopped and
unloaded its controllers.  Sending SIGINT to roslaunch first stops both at once
and can strand the spawner's synchronous switch_controller call.
"""
import json
import os
from pathlib import Path
import signal
import sys
import time

run = Path(sys.argv[1]).resolve()
assert run.parent == Path('/home/ucar/gazebo_evidence/parking-resume-20261116')
report = {'run': str(run), 'started_wall': time.time(), 'signals': [],
          'ownership_errors': [], 'phases': [], 'shutdown_issues': []}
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
        proc = Path('/proc', str(pid))
        stat = (proc / 'stat').read_text().split(') ', 1)[1].split()
        if stat[0] == 'Z':
            return None
        # argv containing a run path is not proof of ownership: a separate
        # read-only tail/cat terminal may legitimately mention that path.
        environment = (proc / 'environ').read_bytes()
        argv = [part.decode(errors='replace') for part in
                (proc / 'cmdline').read_bytes().split(b'\0') if part]
        return {'pid': pid, 'start_ticks': stat[19],
                'owned': str(run).encode() in environment,
                'argv': argv, 'cmd': ' '.join(argv)}
    except (FileNotFoundError, ProcessLookupError, PermissionError):
        return None


def belonging():
    return [entry for proc in Path('/proc').iterdir() if proc.name.isdigit() and
            int(proc.name) not in excluded and (entry := context(int(proc.name))) and entry['owned']]


def save():
    target = run / 'process-exit.json'
    temporary = target.with_suffix('.json.tmp')
    temporary.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    temporary.replace(target)


def same_instance(entry):
    current = context(entry['pid'])
    if not current:
        return None
    if current['start_ticks'] != entry['start_ticks'] or not current['owned']:
        report['ownership_errors'].append({'expected': entry, 'current': current})
        return None
    return current


def send(entry, sig, phase):
    if not same_instance(entry):
        return
    try:
        os.kill(entry['pid'], sig)
    except ProcessLookupError:
        return
    report['signals'].append({'pid': entry['pid'], 'start_ticks': entry['start_ticks'],
                              'signal': signal.Signals(sig).name,
                              'phase': phase, 'wall': time.time()})


def stop_phase(name, entries, timeout):
    phase = {'name': name, 'started_wall': time.time(), 'processes': entries,
             'timeout_wall_s': timeout}
    report['phases'].append(phase)
    save()
    for entry in entries:
        send(entry, signal.SIGINT, name)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and any(same_instance(entry) for entry in entries):
        time.sleep(0.1)
    phase['remaining'] = [entry for entry in entries if same_instance(entry)]
    phase['finished_wall'] = time.time()
    phase['completed_without_escalation'] = not phase['remaining']
    if phase['remaining']:
        report['shutdown_issues'].append({'phase': name,
                                         'issue': 'SIGINT shutdown timed out',
                                         'pids': [entry['pid'] for entry in phase['remaining']]})
    save()
    return not phase['remaining']


def is_core(entry):
    return any('__name:=rosout' == arg for arg in entry['argv']) or any(
        Path(arg).name == 'rosmaster' for arg in entry['argv'][:2])


def is_gazebo(entry):
    return bool(entry['argv'] and any(Path(arg).name in {'gzserver', 'gzclient'}
                                    for arg in entry['argv'][:2]))


def is_audio(entry):
    return bool(entry['argv'] and any(Path(arg).name in
        {'dbus-run-session', 'dbus-daemon', 'pulseaudio'} for arg in entry['argv'][:2]))


def is_spawner(entry):
    return any('__name:=controller_spawner' == arg for arg in entry['argv']) or any(
        arg.endswith('/controller_manager/spawner') for arg in entry['argv'][:2])


report['initial_processes'] = belonging()
launch_file = run / 'launch.pid'
launch = context(int(launch_file.read_text())) if launch_file.exists() else None
if launch and not launch['owned']:
    report['ownership_errors'].append({'pidfile': str(launch_file), 'current': launch})
    launch = None
launch_pid = launch['pid'] if launch else None
# An interrupted observer writes its original observations from its finally
# block before any ROS/Gazebo dependency is removed.
audits = []
for pidfile in run.glob('*/audit.pid'):
    entry = context(int(pidfile.read_text()))
    if entry and entry['owned']:
        audits.append(entry)
    elif entry:
        report['ownership_errors'].append({'pidfile': str(pidfile), 'current': entry})
stop_phase('finish_audits', audits, 5)

# The first phase fixes the observed shutdown race.  Keep Gazebo, /clock and the
# ROS master alive throughout the spawner's stop/unload service calls.
spawners = [entry for entry in belonging() if is_spawner(entry)]
stop_phase('stop_and_unload_controllers_while_gazebo_serves', spawners, 15)

# Task nodes can no longer move the robot after the controllers are unloaded.
# Stop all run observers here too, while their ROS dependencies still exist.
nodes = [entry for entry in belonging() if entry['pid'] != launch_pid and
         not is_spawner(entry) and not is_core(entry) and
         not is_gazebo(entry) and not is_audio(entry)]
stop_phase('stop_ros_nodes_and_observers', nodes, 10)

# Signal the actual Gazebo executables, not the gazebo_ros shell wrappers.
# Their waiting shells should return naturally once their child has exited.
gazebo = [entry for entry in belonging() if is_gazebo(entry)]
gazebo_binaries = [entry for entry in gazebo if entry['argv'] and
                   Path(entry['argv'][0]).name in {'gzserver', 'gzclient'}]
stop_phase('stop_gazebo_after_controllers', gazebo_binaries, 20)
wrappers = [entry for entry in belonging() if is_gazebo(entry)]
if wrappers:
    # A wrapper only needs a signal if its child did not exit or startup never
    # reached the executable.  Keep this a distinct, inspectable phase.
    stop_phase('finish_gazebo_wrappers', wrappers, 3)

# roslaunch now owns only infrastructure or nodes that failed an earlier phase;
# it can reap the completed children before closing rosout and its master.
stop_phase('stop_roslaunch_last', [launch] if launch else [], 20)
stop_phase('stop_private_audio', [entry for entry in belonging() if is_audio(entry)], 5)

remaining = belonging()
if remaining:
    # Never label escalation as a clean exit.  It is solely a bounded cleanup
    # fallback, retaining every affected PID and the phase that failed first.
    report['shutdown_issues'].append({'phase': 'fallback_cleanup',
                                     'issue': 'remaining processes require SIGTERM',
                                     'pids': [entry['pid'] for entry in remaining]})
    for entry in remaining:
        send(entry, signal.SIGTERM, 'fallback_cleanup')
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline and belonging():
        time.sleep(0.1)
report['remaining_processes'] = belonging()
report['finished_wall'] = time.time()
launch_log = run / 'launch.log'
report['launch_log_shutdown_issues'] = [line for line in launch_log.read_text(errors='replace').splitlines()
    if 'escalating to SIG' in line or
       'Controller Spawner error while taking down controllers' in line] if launch_log.exists() else []
report['no_remaining_processes_verified'] = not report['remaining_processes'] and not report['ownership_errors']
report['clean_exit_verified'] = (report['no_remaining_processes_verified'] and
    launch_log.exists() and not report['shutdown_issues'] and not report['launch_log_shutdown_issues'])
save()
print(json.dumps(report, ensure_ascii=False, indent=2))
sys.exit(0 if report['clean_exit_verified'] else 91)
