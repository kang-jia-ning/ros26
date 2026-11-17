#!/usr/bin/env python3
"""Summarize every terminal task in this acceptance window; keep old failures."""
import csv
import json
import math
import re
from pathlib import Path
ROOT = Path('/home/ucar/gazebo_evidence/parking-resume-20261116')
BASE = ['layout1-v16.bO44yG', 'random1-v16.OmRJOO', 'random2-v16.iT0MOM', 'random3-v16.Q5NfUd']
patterns = ['random2b.*', 'random2-v17-r[123].*', 'random4-v17.*', 'random5-v17.*',
            'user-v18-repro.*', 'camera-v*-food.*']
strict_patterns = ['random2-v27-r[123].*', 'random4-v27.*', 'random5-v27.*']
runs = [ROOT / name for name in BASE]
for pattern in patterns:
    runs += sorted(p for p in ROOT.glob(pattern) if p.is_dir())
strict_runs = {p for pattern in strict_patterns for p in ROOT.glob(pattern) if p.is_dir()}
runs += sorted(strict_runs)
prior_path=ROOT/'acceptance.json'
prior={r['source']:r for r in json.loads(prior_path.read_text())} if prior_path.exists() else {}
rows = []
for run in runs:
    for cat in ['Food', 'Daily_Necessities', 'Electronics']:
        source = run / cat / 'result.json'
        if not source.exists():
            continue
        j = json.loads(source.read_text())
        if not j.get('start') or not j.get('end'):
            continue
        events_path = source.parent / 'events.jsonl'
        events = [json.loads(line) for line in events_path.read_text().splitlines()] if events_path.exists() else []
        statuses = [e for e in events if e.get('kind') == 'status']
        if not events and str(source) in prior:
            rows.append(prior[str(source)])
            continue
        ocr = j.get('ocr')
        match = re.search(r'drop centre \(([-+0-9.eE]+), ([-+0-9.eE]+)\)', ocr['value']) if ocr else None
        centre = list(map(float, match.groups())) if match else None
        settled = j.get('settled')
        samples = settled.get('samples', []) if settled else []
        landing = samples[-1]['xyz'] if samples else None
        error = math.dist(landing[:2], centre) if landing and centre else None
        contacts = j.get('contact_coverage') or {}
        contact_count = len(contacts.get('robot_wall_or_cone_contacts', []))
        recovery = [e for e in statuses if e['value'].startswith('warehouse entrance: retry ') and ' after stalled viewpoint' in e['value']]
        departure = next((e for e in statuses if e['value'] == 'warehouse exit: base clear of the placement pose'), None)
        done = j.get('done', [])
        passed = bool(done and done[-1].startswith('OK|') and error is not None and error <= .25 and settled.get('verified') and contacts.get('covers_task') and contact_count == 0 and ocr and j.get('warehouse_nav') and ocr['t'] < j['warehouse_nav']['t'] and departure)
        strict_evidence = {}
        if run in strict_runs:
            district = {'Food':'食品区', 'Daily_Necessities':'日用品区', 'Electronics':'电子产品区'}[cat]
            pre, post = run/'protected-pre.sha256', run/'protected-post.sha256'
            process_file = run/'process-exit.json'
            process = json.loads(process_file.read_text()) if process_file.exists() else {}
            launch_log = run/'launch.log'
            shutdown_issues = [line for line in launch_log.read_text(errors='replace').splitlines()
                               if 'escalating to SIG' in line or
                               'Controller Spawner error while taking down controllers' in line] if launch_log.exists() else []
            manifest = run/'protected-files.sha256'
            def hash_records(path):
                return dict((line.split(maxsplit=1)[1].lstrip('*'), line.split(maxsplit=1)[0])
                            for line in path.read_text().splitlines())
            strict_evidence = {
                'exact_done': done == ['OK|'+cat+'|'+district],
                'exact_announce': j.get('announce') == ['仿真任务已完成，已将'+cat+'放入'+district],
                'protected_hashes_equal': bool(pre.exists() and post.exists() and
                    manifest.exists() and pre.read_bytes() == post.read_bytes() and
                    hash_records(pre) == hash_records(manifest)),
                'clean_process_exit': process.get('clean_exit_verified') is True and
                    launch_log.exists() and not shutdown_issues,
                'run_exit_zero': (run/'run-exit-code.txt').exists() and
                    (run/'run-exit-code.txt').read_text().strip() == '0',
            }
            passed = passed and j.get('ready') == [cat] and all(strict_evidence.values())
        rows.append({'layout':run.name.rsplit('.', 1)[0], 'category':cat, 'done':done, 'passed':passed,
                     'ocr_centre':centre, 'landing_xyz':landing, 'landing_error_m':error,
                     'contact_count':contact_count, 'contacts_covered':contacts.get('covers_task'),
                     'recovery_attempts':len(recovery), 'recovery_events':recovery,
                     'recovery_statuses':[e for e in statuses if 'warehouse entrance' in e['value'] or 'STALLED' in e['value']],
                     'departure':departure, 'task_sim_s':j.get('task_sim_s'), 'task_wall_s':j.get('task_wall_s'),
                     'source':str(source), 'initial_layout':str(run/'initial-layout.json'),
                     'implementation_manifest':str(run/'implementation.sha256'), 'start':j['start'], 'end':j['end'],
                     **({'strict_evidence':strict_evidence, 'timing':str(source.parent/'timing.json')} if run in strict_runs else {})})
# The user's real failure predates our observer; keep it in the denominator.
# Do not manufacture contact or placement evidence absent from that log.
user_log = ROOT.parent/'pickup-resume-20261117/user-failure-v18/rosout.log'
if user_log.exists():
    raw = user_log.read_text(errors='replace')
    terminal = re.search(r"([0-9.]+) INFO /voice_dispatch .*done 原文 'FAIL\|Food'", raw)
    if terminal:
        rows.append({'layout':'user-v18-original', 'category':'Food', 'done':['FAIL|Food'],
                     'passed':False, 'ocr_centre':None, 'landing_xyz':None,
                     'landing_error_m':None, 'contact_count':None, 'contacts_covered':None,
                     'recovery_attempts':0, 'recovery_events':[], 'recovery_statuses':[],
                     'departure':None, 'task_sim_s':None, 'task_wall_s':None,
                     'source':str(user_log), 'source_kind':'user original ROS log; no audit result',
                     'initial_layout':None, 'implementation_manifest':None,
                     'start':None, 'end':{'t':float(terminal.group(1)), 'value':'FAIL|Food'}})
(ROOT/'acceptance.json').write_text(json.dumps(rows, ensure_ascii=False, indent=2)+'\n')
columns = ['layout','category','passed','landing_error_m','contact_count','contacts_covered','recovery_attempts','task_sim_s','task_wall_s','source']
with (ROOT/'acceptance.csv').open('w') as f:
    w=csv.DictWriter(f, fieldnames=columns, extrasaction='ignore');w.writeheader();w.writerows(rows)
passed=sum(row['passed'] for row in rows)
print(json.dumps({'attempts':len(rows),'passed':passed,'rate':passed/len(rows) if rows else None,'failed':[{'layout':r['layout'],'category':r['category'],'done':r['done']} for r in rows if not r['passed']]}, ensure_ascii=False, indent=2))
for row in rows:
    err = f"{row['landing_error_m']:.5f}" if row['landing_error_m'] is not None else '未完成'
    contacts = row['contact_count'] if row['contact_count'] is not None else '未验证'
    print(f"| {row['layout']} | {row['category']} | {'通过' if row['passed'] else '失败'} | {err} | {contacts} | {row['recovery_attempts']} |")
