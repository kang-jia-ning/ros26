#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""仿真定位：把 map 接到已有的 odom 树上（直接发布 /tf）。

为什么手写而不直接用 tf2_ros.TransformBroadcaster：
  实测在 roslaunch 下 TransformBroadcaster 建了连接但消息发不出去
  （节点日志显示 /tf 只有订阅连接，没有发布连接），
  改用 rospy.Publisher('/tf', TFMessage) 直接发布，稳定可靠。

仿真中 odom 就是世界真值（实测与 Gazebo 位姿差 0.0000），故为恒等变换。
实车换 amcl，本节点不要启动。
"""
import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage


class OdomToMap(object):
    def __init__(self):
        self.map_frame = rospy.get_param('~map_frame', 'map')
        self.odom_frame = rospy.get_param('~odom_frame', 'odom')
        self.rate_hz = rospy.get_param('~rate', 30.0)

        # 直接发布到 /tf，避免 TFMessage 被 broadcaster 的内部队列吞掉
        self.pub = rospy.Publisher('/tf', TFMessage, queue_size=10)
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.rate_hz), self._tick)
        rospy.loginfo('odom_to_map: 发布 %s -> %s (%.0f Hz, 恒等变换, 直接发 /tf)',
                      self.map_frame, self.odom_frame, self.rate_hz)

    def _tick(self, _event):
        t = TransformStamped()
        t.header.stamp = rospy.Time.now()
        t.header.frame_id = self.map_frame
        t.child_frame_id = self.odom_frame
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.0
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = 0.0
        t.transform.rotation.w = 1.0
        msg = TFMessage()
        msg.transforms.append(t)
        self.pub.publish(msg)


if __name__ == '__main__':
    rospy.init_node('odom_to_map')
    node = OdomToMap()
    rospy.spin()
