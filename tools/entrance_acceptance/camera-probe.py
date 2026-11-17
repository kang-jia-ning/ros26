#!/usr/bin/env python3
"""Passively record camera frames and joint feedback during a real order."""
import collections
import json
import sys
import threading
import time
from pathlib import Path

import cv2
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String

root = Path(sys.argv[1]) / "camera-probe"
root.mkdir(exist_ok=True)
rospy.init_node("acceptance_camera_probe", anonymous=True)
bridge = CvBridge()
lock = threading.Lock()
counts = collections.Counter()
last_saved = {}
status = ""
log = (root / "events.jsonl").open("w", buffering=1)


def record(data):
    with lock:
        log.write(json.dumps(data, ensure_ascii=False) + "\n")


def image(message, name):
    counts[(name, message.encoding)] += 1
    stamp = message.header.stamp.to_sec()
    evidence = {"kind": "image", "camera": name, "stamp": stamp,
                "received_sim": rospy.Time.now().to_sec(), "frame": message.header.frame_id,
                "encoding": message.encoding, "width": message.width, "height": message.height}
    if name == "wrist_ocr" or ("pickup wrist:" in status and stamp - last_saved.get(name, 0) >= 2):
        if name != "depth":
            path = root / (name + "-" + str(message.header.stamp.to_nsec()) + ".png")
            cv2.imwrite(str(path), bridge.imgmsg_to_cv2(message, "bgr8"))
            evidence["file"] = str(path)
        last_saved[name] = stamp
        record(evidence)


def state(message):
    global status
    status = message.data
    if "pickup wrist:" in status:
        record({"kind": "status", "sim": rospy.Time.now().to_sec(), "text": status})


def joints(message):
    if "pickup wrist:" in status:
        record({"kind": "joints", "stamp": message.header.stamp.to_sec(),
                "positions": dict(zip(message.name, message.position))})


subscriptions = [rospy.Subscriber(topic, Image, image, name, queue_size=2)
                 for name, topic in [("wrist", "/depth_camera/rgb/image_raw"),
                                     ("depth", "/depth_camera/depth/image_raw"),
                                     ("wrist_ocr", "/wrist_pickup_vision/recognized_image")]]
subscriptions += [rospy.Subscriber("/sim_collab/status", String, state),
                  rospy.Subscriber("/joint_states", JointState, joints, queue_size=100)]
try:
    while not rospy.is_shutdown():
        time.sleep(1)
        (root / "image-counts.json").write_text(json.dumps(
            {name + "|" + encoding: n for (name, encoding), n in counts.items()}, indent=2))
finally:
    log.close()
