#!/usr/bin/env python3
"""Place a historical diagnostic start before any voice order, never in-task."""
import json
import math
import os
from pathlib import Path
import sys
import time

import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import GetModelState, SetModelState

run = Path(sys.argv[1]).resolve()
assert Path(os.environ['ROS_LOG_DIR']).resolve() == run / 'ros'
assert not tuple(run.rglob('voice-replay-attempted'))
assert 'ready signal received:' not in (run / 'ros/latest/rosout.log').read_text()
target = list(map(float, sys.argv[2].split(',')))
assert len(target) == 3 and all(math.isfinite(v) for v in target)
rospy.init_node('historical_start_fixture', anonymous=True)
get = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
initial = get('car3', 'world')
assert initial.success and math.hypot(initial.pose.position.x, initial.pose.position.y) < .005
cmd = ModelState(model_name='car3', reference_frame='world')
cmd.pose.position.x, cmd.pose.position.y = target[:2]
cmd.pose.position.z = .03
cmd.pose.orientation.z = math.sin(target[2] / 2)
cmd.pose.orientation.w = math.cos(target[2] / 2)
response = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)(cmd)
assert response.success, response.status_message
time.sleep(1)
actual = get('car3', 'world')
assert actual.success
p, q = actual.pose.position, actual.pose.orientation
yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
assert math.hypot(p.x-target[0], p.y-target[1]) < .005
assert abs(math.atan2(math.sin(yaw-target[2]), math.cos(yaw-target[2]))) < .01
(run / 'robot-fixture.json').write_text(json.dumps({
    'diagnostic': True, 'applied_before_voice_order': True,
    'target_xy_yaw': target, 'actual_xyz_yaw': [p.x, p.y, p.z, yaw],
    'simulation_time': rospy.get_time(),
    'note': 'historical start regression; does not count toward natural random-layout DoD',
}, indent=2) + '\n')
print('Historical diagnostic robot start verified before voice order', target, flush=True)
