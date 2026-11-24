#!/usr/bin/env python3
"""Read-only audit of one Electronics task. Time bases: ROS simulation and monotonic."""
import argparse
from collections import deque
import json
import math
import re
from pathlib import Path
import threading
import time

import rospy
from gazebo_msgs.srv import GetModelState
from geometry_msgs.msg import Twist
from move_base_msgs.msg import MoveBaseActionGoal
from nav_msgs.msg import OccupancyGrid, Odometry
from rosgraph_msgs.msg import Clock, Log
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64, String
from trajectory_msgs.msg import JointTrajectory

parser = argparse.ArgumentParser()
parser.add_argument('out', type=Path)
parser.add_argument('--timeout', type=float, default=1600)
args = parser.parse_args()
out = args.out
out.mkdir(parents=True, exist_ok=True)
lock = threading.RLock()
events = (out / 'events.jsonl').open('a', encoding='utf-8', buffering=1)
trace = (out / 'trace.jsonl').open('a', encoding='utf-8', buffering=1)
clock = 0.0
begin = end = opened = stopped = ocr = parked = grasp = release = announced = None
final_broadcast = None
ready_values = []
done_values = []
announce_values = []
gripper_commands = []
arm_commands = []
cube_samples = []
recent_odometry = deque()
scan_mask = None
scan_signature = None
last_odom = last_scan = last_cmd = last_goal = last_grid_stamp = None
stage = 'before_ready'
carry = {key: [0, None, 0, 0.0] for key in ('survey', 'carry', 'placement')}
twists = {key: [0, None, None, 0] for key in ('pickup', *carry)}
clock_seen = False
ros_setup = time.monotonic()


def event(kind, value):
    rec = {'t': clock, 'wall': time.monotonic(), 'kind': kind, 'value': value}
    print(json.dumps(rec, ensure_ascii=False), file=events)
    return rec


def on_clock(m):
    global clock, clock_seen
    with lock:
        clock = m.clock.to_sec()
        clock_seen = True


def on_string(m, kind):
    global stage, begin, end, opened, stopped, ocr, parked, grasp, release, announced
    s = m.data
    with lock:
        rec = event(kind, s)
        if kind == 'ready':
            ready_values.append(s)
            if s == 'Electronics' and begin is None:
                begin = rec
                stage = 'pickup'
        elif kind == 'done':
            done_values.append(s)
            if '|Electronics' in s and end is None:
                end = rec
                stage = 'terminal'
        elif kind == 'announce':
            announce_values.append(s)
            if 'Electronics' in s and announced is None:
                announced = rec
        elif kind == 'status' and begin:
            if s == 'base stopped at pick spot':
                stopped = rec
            elif s == 'opening gripper and extending arm to the grasp pose':
                opened = rec
            elif s == 'grasp state: GRASPING':
                grasp = rec
                stage = 'survey'
            elif s.startswith('warehouse OCR: ') and __OCR_WORD__ and ' confidence ' in s:
                ocr = rec
            elif s.startswith(('warehouse park spot: move_base goal',
                               'warehouse parking approach station: move_base goal')):
                if parked is None:
                    parked = rec
                stage = 'carry'
            elif s.startswith('warehouse base stopped'):
                stage = 'placement'
            elif s == 'opening gripper to release the cube':
                release = rec
                stage = 'released'
        if kind != 'question':
            print(f'{rec["t"]:8.3f} {kind:8} {s}', flush=True)


def on_odom(m):
    global last_odom
    pos = m.pose.pose.position
    q = m.pose.pose.orientation
    yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
    stamp = m.header.stamp.to_sec()
    vx = m.twist.twist.linear.x
    vy = m.twist.twist.linear.y
    wz = m.twist.twist.angular.z
    with lock:
        if stage in carry:
            stat = carry[stage]
            stat[0] += 1
            stat[1] = vx if stat[1] is None else min(stat[1], vx)
            if last_odom is not None:
                old = last_odom
                dt = stamp - old[0]
                if 0.00001 < dt <= 0.25:
                    dx = math.cos(old[3]) * (pos.x - old[1])
                    dx += math.sin(old[3]) * (pos.y - old[2])
                    if dx / dt < -0.002:
                        stat[2] += 1
                        stat[3] -= dx
        last_odom = [stamp, pos.x, pos.y, yaw, vx, vy, wz]
        recent_odometry.append(last_odom)
        while recent_odometry and stamp - recent_odometry[0][0] > 0.55:
            recent_odometry.popleft()


def on_cmd(m):
    global last_cmd
    with lock:
        last_cmd = [clock, m.linear.x, m.linear.y, m.angular.z]
        if stage in twists:
            stat = twists[stage]
            stat[0] += 1
            stat[1] = m.linear.x if stat[1] is None else min(stat[1], m.linear.x)
            stat[2] = m.linear.x if stat[2] is None else max(stat[2], m.linear.x)
            if m.linear.x < -0.002:
                stat[3] += 1


def on_goal(m):
    global last_goal
    p = m.goal.target_pose.pose.position
    with lock:
        last_goal = [p.x, p.y]
        event('move_base_goal', {'xy': last_goal, 'id': m.goal_id.id})


def on_grid(m):
    global last_grid_stamp
    with lock:
        last_grid_stamp = m.header.stamp.to_sec()


def on_scan(m):
    global last_scan, scan_mask, scan_signature
    signature = (m.angle_min, m.angle_increment, len(m.ranges))
    if signature != scan_signature:
        angles = (0, math.pi/2, math.pi, -math.pi/2)
        beam_angle = [signature[0] + i * signature[1] for i in range(signature[2])]
        scan_mask = [[i for i, a in enumerate(beam_angle)
                      if abs(math.atan2(math.sin(a - desired), math.cos(a - desired))) < math.radians(12)]
                     for desired in angles]
        scan_signature = signature
    distances = [min((m.ranges[i] for i in mask if m.range_min <= m.ranges[i] <= m.range_max),
                     default=None) for mask in scan_mask]
    with lock:
        last_scan = distances


def on_gripper(m):
    with lock:
        observed = {'angle': m.data, 'odom': last_odom, 'cmd_vel': last_cmd}
        if stage == 'pickup' and m.data > 1.0 and len(recent_odometry) >= 2:
            observed['stop_window'] = {
                'duration_sim_s': recent_odometry[-1][0] - recent_odometry[0][0],
                'max_linear_speed': max(math.hypot(p[4], p[5]) for p in recent_odometry),
                'max_angular_speed': max(abs(p[6]) for p in recent_odometry),
            }
        rec = event('gripper_command', observed)
        gripper_commands.append(rec)


def on_arm(m):
    with lock:
        rec = event('arm_command', {'points': [list(p.positions) for p in m.points],
                                    'odom': last_odom, 'cmd_vel': last_cmd})
        arm_commands.append(rec)


def on_log(m):
    global final_broadcast
    if 'voice_dispatch' not in m.name:
        return
    if any(fragment in m.msg for fragment in ('识别原文', '派单', '播报')):
        with lock:
            rec = event('voice', m.msg)
            if '播报播放完成' in m.msg and ('Electronics' in m.msg or '任务失败' in m.msg):
                final_broadcast = rec


def sample_model(get_model):
    try:
        result = get_model('cube_2', 'world')
    except rospy.ServiceException:
        return
    if not result.success:
        return
    p = result.pose.position
    v = result.twist.linear
    with lock:
        match = re.search(r'drop centre \(([-+0-9.eE]+), ([-+0-9.eE]+)\)', ocr['value']) if ocr else None
        centre = list(map(float, match.groups())) if match else None
        rec = event('cube', {'xyz': [p.x, p.y, p.z], 'speed': math.sqrt(v.x*v.x + v.y*v.y + v.z*v.z),
                             'distance': math.hypot(p.x-centre[0], p.y-centre[1]) if centre else None, 'ocr_centre': centre})
        cube_samples.append(rec)


def coverage():
    source = out / 'contacts.log'
    if not source.exists():
        return None
    points, contacts = [], []
    for line in source.read_text(errors='replace').splitlines():
        if line.startswith('coverage '):
            try:
                t, n, count = line.split()[1:]
                points.append((float(t), int(n), int(count)))
            except (ValueError, IndexError):
                continue
        elif line.startswith('contact '):
            try:
                timestamp = float(line.split()[1])
                if begin and timestamp >= begin['t'] and (end is None or timestamp <= end['t']):
                    contacts.append(line)
            except (ValueError, IndexError):
                continue
    if not points:
        return None
    return {'first_heartbeat': points[0], 'last_heartbeat': points[-1],
            'max_heartbeat_gap': max((b[0] - a[0] for a, b in zip(points, points[1:])), default=0),
            'covers_task': bool(begin and end and points[0][0] <= begin['t'] <= end['t'] <= points[-1][0]),
            'robot_wall_or_cone_contacts': contacts}


def output_summary(reason):
    with lock:
        last = cube_samples[-8:] if release else []
        val = [item['value'] for item in last]
        settled = {'samples': val, 'duration_sim_s': last[-1]['t'] - last[0]['t']} if val else None
        if len(last) >= 4 and all(rec['t'] >= release['t'] for rec in last):
            settled['max_change_m'] = max(math.dist(a['xyz'], b['xyz']) for a in val for b in val)
            settled['verified'] = (settled['duration_sim_s'] >= 0.5
                                   and settled['max_change_m'] <= 0.005
                                   and max(item['speed'] for item in val) <= 0.02)
        summary = {'reason': reason, 'ready': ready_values, 'done': done_values,
                   'announce': announce_values, 'start': begin, 'end': end,
                   'task_sim_s': end['t'] - begin['t'] if begin and end else None,
                   'task_wall_s': end['wall'] - begin['wall'] if begin and end else None,
                   'stopped': stopped, 'open_status': opened, 'grasp': grasp, 'ocr': ocr,
                   'warehouse_nav': parked, 'release': release, 'announcement_played': final_broadcast,
                   'gripper_commands': gripper_commands,
                   'arm_first_after_stop': next((r for r in arm_commands if stopped and r['wall'] >= stopped['wall']), None),
                   'carry_odom': {k: dict(zip(('samples', 'min_vx', 'negative_samples', 'reverse_distance_m'), v))
                                  for k, v in carry.items()},
                   'carry_cmd': {k: dict(zip(('samples', 'min_x', 'max_x', 'negative_samples'), v))
                                 for k, v in twists.items()},
                   'settled': settled, 'contact_coverage': coverage()}
    temp = out / 'result.json.tmp'
    temp.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
    temp.replace(out / 'result.json')


rospy.init_node('electronics_acceptance_observer', anonymous=True, disable_signals=True)
subs = [rospy.Subscriber('/sim_collab/' + kind, String, on_string, callback_args=kind, queue_size=100)
        for kind in ('ready', 'status', 'done', 'announce')]
subs += [
    rospy.Subscriber('/question', String, on_string, callback_args='question', queue_size=20),
    rospy.Subscriber('/clock', Clock, on_clock, queue_size=20),
    rospy.Subscriber('/odom', Odometry, on_odom, queue_size=60),
    rospy.Subscriber('/move_base/goal', MoveBaseActionGoal, on_goal, queue_size=15),
    rospy.Subscriber('/move_base/local_costmap/costmap', OccupancyGrid, on_grid, queue_size=2),
    rospy.Subscriber('/cmd_vel', Twist, on_cmd, queue_size=60),
    rospy.Subscriber('/scan', LaserScan, on_scan, queue_size=2),
    rospy.Subscriber('/gripper_controller/command', Float64, on_gripper, queue_size=25),
    rospy.Subscriber('/arm_controller/command', JointTrajectory, on_arm, queue_size=25),
    rospy.Subscriber('/rosout', Log, on_log, queue_size=250),
]
get_model = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
last_trace_time = last_model_time = -1.0
armed = False
reason = 'observer wall timeout: terminal evidence may be incomplete'
try:
    while not rospy.is_shutdown() and time.monotonic() - ros_setup <= args.timeout:
        with lock:
            if not armed and clock_seen and all(s.get_num_connections() > 0 for s in subs[:4]):
                armed = True
                (out / 'armed').write_text('ROS subscriptions connected\n')
                print('MONITOR_READY', flush=True)
            if clock >= last_trace_time + 1 and last_odom is not None:
                print(json.dumps({'t': clock, 'wall': time.monotonic(), 'stage': stage, 'odom': last_odom, 'cmd_vel': last_cmd,
                                  'scan_front_left_back_right': last_scan, 'goal_xy': last_goal,
                                  'goal_dist': math.hypot(last_odom[1] - last_goal[0], last_odom[2] - last_goal[1]) if last_goal else None,
                                  'local_costmap_age': clock - last_grid_stamp if last_grid_stamp is not None else None}), file=trace)
                last_trace_time = clock
            sample_now = clock - last_model_time >= (0.25 if release else 1.0)
            terminal = end
            announced_played = final_broadcast
        if sample_now:
            sample_model(get_model)
            last_model_time = clock
        if terminal and clock - terminal['t'] >= 3:
            if announced_played or time.monotonic() - terminal['wall'] >= 30:
                reason = 'terminal result captured'
                break
        time.sleep(0.06)
except KeyboardInterrupt:
    reason = 'observer interrupted'
finally:
    output_summary(reason)
    print(reason, flush=True)
