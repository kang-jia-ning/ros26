#!/usr/bin/env bash
set -eo pipefail
if [[ "$#" -ne 1 ]]; then
    echo '用法 voice_demo.sh "把食品送到仓库"' >&2
    exit 2
fi
source /opt/ros/noetic/setup.bash
if ! rospack find sim_collab >/dev/null 2>&1; then
    source /home/ucar/gazebo_ws/devel/setup.bash
fi
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
PYTHONPATH="$script_dir${PYTHONPATH:+:$PYTHONPATH}" python3 -B - "$1" <<'PY'
import sys
import time

import rospy
from std_msgs.msg import String

from voice_rules import load_rules, normalize

rospy.init_node('voice_demo', anonymous=True, disable_rostime=True)
path = rospy.get_param('/voice_dispatch/rules_file', None)
if not path:
    sys.exit('请先启动 sim_collab voice.launch')
rules = load_rules(path)
question = sys.argv[1]
sentence = normalize(question)
if (sentence and rules.get('wake_required') and
        not any(normalize(word) in sentence for word in rules['wake_word'])):
    question = rules['wake_word'][0] + '，' + question

publisher = rospy.Publisher('/question', String, queue_size=1)
deadline = time.monotonic() + 5
while not publisher.get_num_connections() and not rospy.is_shutdown():
    if time.monotonic() >= deadline:
        sys.exit('/question 暂无订阅者')
    time.sleep(0.05)
print('/question 文本演示 {!r}'.format(question), flush=True)
publisher.publish(String(data=question))
time.sleep(0.25)
PY
