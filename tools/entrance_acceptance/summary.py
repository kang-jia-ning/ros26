#!/usr/bin/env python3
"""Index observed terminal tasks without losing archived or failed attempts."""
from collections import Counter
import csv
import hashlib
import json
import math
import re
from pathlib import Path

ROOT = Path('/home/ucar/gazebo_evidence/parking-resume-20261116')
ROUND = ROOT.parent / 'round33-20261118'
BASE = ['layout1-v16.bO44yG', 'random1-v16.OmRJOO', 'random2-v16.iT0MOM', 'random3-v16.Q5NfUd']
PATTERNS = ['random2b.*', 'random2-v17-r[123].*', 'random4-v17.*', 'random5-v17.*',
            'user-v18-repro.*', 'camera-v*-food.*']
STRICT_PATTERNS = ['random2-v27-r[123].*', 'random4-v27.*', 'random5-v27.*', 'closed-*']
DISTRICTS = {'Food': '食品区', 'Daily_Necessities': '日用品区', 'Electronics': '电子产品区'}
TIMING_SEGMENTS = ('pickup_navigation', 'find_warehouse_sign', 'warehouse_entry',
                   'stopped_to_grasp', 'whole')


def read_json(path, default=None):
    return json.loads(path.read_text()) if path.exists() else default


def write_json(path, value):
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')
    temporary.replace(path)


def canonical_source(source):
    return str(Path(source).resolve())


def hash_records(path):
    """Compare digest records regardless of locale or absolute path spelling."""
    if not path.exists():
        return None
    records = {}
    for line in path.read_text().splitlines():
        fields = line.split(maxsplit=1)
        if len(fields) != 2 or not re.fullmatch(r'[0-9a-fA-F]{64}', fields[0]):
            return None
        name = fields[1].lstrip('*')
        target = Path(name) if Path(name).is_absolute() else Path('/home/ucar/gazebo_ws') / name
        records[str(target.resolve())] = fields[0].lower()
    return records or None


def run_metadata(run):
    fixture_path = run / 'robot-fixture.json'
    fixture = read_json(fixture_path, {})
    diagnostic = fixture_path.exists() or bool(fixture.get('diagnostic'))
    metadata = {'diagnostic': diagnostic,
                'natural_layout_acceptance_eligible': not diagnostic,
                'robot_fixture': str(fixture_path) if fixture_path.exists() else None,
                'robot_fixture_metadata': fixture or None}
    layout = run / 'initial-layout.json'
    layout_data = read_json(layout, {})
    metadata['initial_layout_metadata'] = {
        'path': str(layout),
        'sha256': hashlib.sha256(layout.read_bytes()).hexdigest() if layout.exists() else None,
        'simulation_time': layout_data.get('simulation_time'),
        'source': layout_data.get('source'),
        'robot_initial_pose': (layout_data.get('objects') or {}).get('car3'),
    }
    provenance = []
    for name in ('git-version.json', 'git.json', 'version.json', 'run-metadata.json', 'metadata.json'):
        path = run / name
        if path.exists():
            provenance.append({'source': str(path), 'value': read_json(path)})
    for name in ('git-head.txt', 'git-tag.txt', 'git-version.txt'):
        path = run / name
        if path.exists():
            provenance.append({'source': str(path), 'value': path.read_text().strip()})
    metadata['git_provenance'] = provenance
    match = re.search(r'(?:^|-)v([0-9]+)(?:-|\.)', run.name)
    metadata['version_from_run_label'] = 'v' + match.group(1) if match else None
    metadata['version_from_run_label_is_commit_proof'] = False
    triads = []
    for path in sorted(ROUND.glob('*.json')):
        if path.name in ('attempts.json', 'attempts-summary.json', 'timing-index.json'):
            continue
        value = read_json(path)
        if isinstance(value, dict) and value.get('run') == str(run):
            triads.append(str(path))
    triads += [str(path) for pattern in ('*repair*.json', '*triad*.json') for path in run.glob(pattern)]
    metadata['repair_evidence'] = sorted(set(triads))
    return metadata


def summarize_task(run, cat, result, events):
    source = run / cat / 'result.json'
    statuses = [e for e in events if e.get('kind') == 'status']
    ocr = result.get('ocr')
    match = re.search(r'drop centre \(([-+0-9.eE]+), ([-+0-9.eE]+)\)', ocr['value']) if ocr else None
    centre = list(map(float, match.groups())) if match else None
    settled = result.get('settled') or {}
    samples = settled.get('samples') or []
    landing = samples[-1].get('xyz') if samples else None
    error = math.dist(landing[:2], centre) if landing and centre else None
    contacts = result.get('contact_coverage') or {}
    contact_count = len(contacts['robot_wall_or_cone_contacts']) if 'robot_wall_or_cone_contacts' in contacts else None
    recovery = [e for e in statuses if e['value'].startswith('warehouse entrance: retry ') and
                ' after stalled viewpoint' in e['value'] and ': reverse blocked' not in e['value']]
    pickup_recovery = [e for e in statuses if re.match(r'pickup recovery: retry [12]/2:', e['value'])]
    # A retry emits several status messages; count distinct retry numbers.
    pickup_count = len({re.search(r'retry ([12])/2', e['value']).group(1) for e in pickup_recovery})
    departure = next((e for e in statuses if e['value'] == 'warehouse exit: base clear of the placement pose'), None)
    done = result.get('done') or []
    ocr_before_park = bool(ocr and result.get('warehouse_nav') and ocr['t'] < result['warehouse_nav']['t'])
    passed = bool(done and done[-1].startswith('OK|') and error is not None and error <= .25 and
                  settled.get('verified') and contacts.get('covers_task') and contact_count == 0 and
                  ocr_before_park and departure)
    row = {'layout': run.name.rsplit('.', 1)[0], 'category': cat, 'done': done, 'passed': passed,
           'announce': result.get('announce'), 'ocr_centre': centre, 'landing_xyz': landing,
           'landing_error_m': error, 'contact_count': contact_count,
           'contacts_covered': contacts.get('covers_task'), 'recovery_attempts': len(recovery),
           'recovery_events': recovery, 'pickup_recovery_attempts': pickup_count,
           'pickup_recovery_events': pickup_recovery,
           'recovery_statuses': [e for e in statuses if any(k in e['value'] for k in
                                 ('warehouse entrance', 'pickup recovery', 'STALLED'))],
           'departure': departure, 'task_sim_s': result.get('task_sim_s'),
           'task_wall_s': result.get('task_wall_s'), 'source': str(source),
           'initial_layout': str(run / 'initial-layout.json'),
           'implementation_manifest': str(run / 'implementation.sha256'),
           'start': result['start'], 'end': result['end']}
    if run in strict_runs:
        process = read_json(run / 'process-exit.json', {})
        launch = run / 'launch.log'
        shutdown_issues = [line for line in launch.read_text(errors='replace').splitlines() if
                           'escalating to SIG' in line or
                           'Controller Spawner error while taking down controllers' in line] if launch.exists() else []
        manifest = hash_records(run / 'protected-files.sha256')
        pre, post = (hash_records(run / name) for name in ('protected-pre.sha256', 'protected-post.sha256'))
        exit_file = run / 'run-exit-code.txt'
        strict = {'exact_ready': result.get('ready') == [cat],
                  'exact_done': done == ['OK|' + cat + '|' + DISTRICTS[cat]],
                  'exact_announce': result.get('announce') == ['仿真任务已完成，已将' + cat + '放入' + DISTRICTS[cat]],
                  'landing_error_within_025m': error is not None and error <= .25,
                  'settled_verified': settled.get('verified') is True,
                  'contacts_cover_task_and_zero': contacts.get('covers_task') is True and contact_count == 0,
                  'ocr_before_warehouse_park': ocr_before_park,
                  'warehouse_exit_verified': departure is not None,
                  'protected_hashes_equal': bool(manifest and manifest == pre == post),
                  'clean_process_exit': process.get('clean_exit_verified') is True and launch.exists() and
                       not shutdown_issues and not process.get('remaining_processes') and not process.get('ownership_errors'),
                  'run_exit_zero': exit_file.exists() and exit_file.read_text().strip() == '0'}
        row.update({'strict_evidence': strict, 'shutdown_issues': shutdown_issues,
                    'run_exit_code': int(exit_file.read_text().strip()) if exit_file.exists() else None,
                    'process_exit_evidence': str(run / 'process-exit.json'),
                    'protected_manifest_count': len(manifest) if manifest else None})
        row['passed'] = passed and all(strict.values())
    if run.name.startswith('closed-'):
        metadata = run_metadata(run)
        row.update(metadata)
        row['dod_eligible'] = bool(metadata['natural_layout_acceptance_eligible'] and
                                  row['layout'].startswith(('closed-final-random2-', 'closed-final-new-')))
        timing = run / cat / 'timing.json'
        timing_data = read_json(timing, {})
        row['timing'] = str(timing) if timing.exists() else None
        row['phase_timings'] = {name: {key: (timing_data.get(name) or {}).get(key) for key in
                                      ('sim_s', 'wall_s', 'verification')}
                                for name in TIMING_SEGMENTS}
    elif run in strict_runs:
        row['timing'] = str(run / cat / 'timing.json')
    return row


prior_path = ROOT / 'acceptance.json'
prior_rows = read_json(prior_path, [])
# Seed from every prior record so archive moves or future pattern changes cannot
# remove an old failed attempt from the denominator. Source is the task identity.
rows_by_source = {canonical_source(row['source']): row for row in prior_rows}
runs = {ROOT / name for name in BASE}
runs.update(p for pattern in PATTERNS for p in ROOT.glob(pattern) if p.is_dir())
strict_runs = {p for pattern in STRICT_PATTERNS for p in ROOT.glob(pattern) if p.is_dir()}
runs.update(strict_runs)
for run in sorted(runs):
    for cat in DISTRICTS:
        source = run / cat / 'result.json'
        result = read_json(source)
        if not result or not result.get('start') or not result.get('end'):
            continue
        events_path = source.parent / 'events.jsonl'
        events = [json.loads(line) for line in events_path.read_text().splitlines()] if events_path.exists() else []
        key = canonical_source(source)
        if not events and key in rows_by_source:
            continue
        rows_by_source[key] = summarize_task(run, cat, result, events)

# Retain the user's pre-observer real failure as one task. Never invent a result
# file, placement sample, contact coverage, or success announcement for it.
user_log = ROOT.parent / 'pickup-resume-20261117/user-failure-v18/rosout.log'
if user_log.exists():
    terminal = re.search(r"([0-9.]+) INFO /voice_dispatch .*done 原文 'FAIL\|Food'", user_log.read_text(errors='replace'))
    if terminal and canonical_source(user_log) not in rows_by_source:
        rows_by_source[canonical_source(user_log)] = {
            'layout': 'user-v18-original', 'category': 'Food', 'done': ['FAIL|Food'], 'passed': False,
            'ocr_centre': None, 'landing_xyz': None, 'landing_error_m': None, 'contact_count': None,
            'contacts_covered': None, 'recovery_attempts': 0, 'recovery_events': [], 'recovery_statuses': [],
            'departure': None, 'task_sim_s': None, 'task_wall_s': None, 'source': str(user_log),
            'source_kind': 'user original ROS log; no audit result', 'initial_layout': None,
            'implementation_manifest': None, 'start': None,
            'end': {'t': float(terminal.group(1)), 'value': 'FAIL|Food'}}
rows = list(rows_by_source.values())
write_json(prior_path, rows)
COLUMNS = ['layout', 'category', 'passed', 'diagnostic', 'dod_eligible', 'landing_error_m',
           'contact_count', 'contacts_covered', 'recovery_attempts', 'pickup_recovery_attempts',
           'task_sim_s', 'task_wall_s', 'run_exit_code', 'source']


def write_csv(path, records):
    with path.open('w') as output:
        writer = csv.DictWriter(output, fieldnames=COLUMNS, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(records)


write_csv(ROOT / 'acceptance.csv', rows)
ROUND.mkdir(exist_ok=True)
round_rows = [row for row in rows if Path(row['source']).parent.parent.name.startswith('closed-')]
write_json(ROUND / 'attempts.json', round_rows)
write_csv(ROUND / 'attempts.csv', round_rows)
write_json(ROUND / 'timing-index.json', [{'source': row['source'], 'layout': row['layout'],
           'category': row['category'], 'passed': row['passed'], 'diagnostic': row.get('diagnostic'),
           'timing': row.get('timing'), 'phase_timings': row.get('phase_timings'),
           'implementation_manifest': row.get('implementation_manifest'),
           'initial_layout_metadata': row.get('initial_layout_metadata')}
          for row in round_rows])

# All historical terminal messages are a separate index, not an acceptance rate.
# Append new observed sources only; archive history and original classifications
# remain intact, even when older versions lack strict acceptance evidence.
historical_path = ROOT / 'historical-attempt-index.json'
historical = read_json(historical_path, {'scope': 'Historical terminal messages; not a full acceptance rate', 'attempts': []})
historical_by_source = {canonical_source(row['source']): row for row in historical['attempts']}
for row in rows:
    key = canonical_source(row['source'])
    if key in historical_by_source or not row.get('end') or not row.get('done'):
        continue
    done = row['done'][-1]
    classification = 'OK消息' if done.startswith('OK|') else 'FAIL消息' if done.startswith('FAIL|') else '其他终态消息'
    historical_by_source[key] = {'source': row['source'], 'done': done, 'start': row.get('start'),
                                 'end': row['end'], 'classification': classification,
                                 'diagnostic': row.get('diagnostic', False)}
historical['attempts'] = list(historical_by_source.values())
historical['counts'] = dict(Counter(row['classification'] for row in historical['attempts']))
write_json(historical_path, historical)

passed = sum(bool(row['passed']) for row in rows)
summary = {'attempts': len(rows), 'passed': passed, 'rate': passed / len(rows) if rows else None,
           'round_attempts': len(round_rows), 'round_passed': sum(bool(row['passed']) for row in round_rows),
           'round_diagnostic_attempts': sum(bool(row.get('diagnostic')) for row in round_rows),
           'dod_attempts': [row['source'] for row in round_rows if row.get('dod_eligible')],
           'historical_terminal_counts': historical['counts'],
           'failed': [{'layout': row['layout'], 'category': row['category'], 'done': row['done']}
                      for row in rows if not row['passed']]}
write_json(ROUND / 'attempts-summary.json', summary)
print(json.dumps(summary, ensure_ascii=False, indent=2))
for row in rows:
    error = f"{row['landing_error_m']:.5f}" if row.get('landing_error_m') is not None else '未完成'
    contact = row.get('contact_count') if row.get('contact_count') is not None else '未验证'
    qualifier = '，诊断任务' if row.get('diagnostic') else ''
    print(f"| {row['layout']} | {row['category']} | {'通过' if row['passed'] else '失败'}{qualifier} | {error} | {contact} | {row['recovery_attempts']} |")
