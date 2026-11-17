#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""仿真用“真值定位”：用 Gazebo 模型状态发布 map->odom，替代 AMCL。

真值定位只用于 Gazebo 演示，不改变导航栈（costmap / move_base 仍然用地图）。
实车部署时把本节点换成 amcl 即可（话题与 TF 完全一致）。
"""
import math
import threading

import rospy
import tf2_ros
from gazebo_msgs.srv import GetModelState
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class GroundTruthTf(object):
    def __init__(self):
        self.robot = rospy.get_param('~robot_model', 'car3')
        self.rate_hz = rospy.get_param('~rate', 30.0)
        self.odom = None
        self.lock = threading.Lock()
        self.get_model = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
        rospy.wait_for_service('/gazebo/get_model_state', timeout=60)
        rospy.Subscriber('/odom', Odometry, self._odom_cb, queue_size=1)
        self.br = tf2_ros.TransformBroadcaster()
        rospy.Timer(rospy.Duration(1.0 / self.rate_hz), self._tick)
        rospy.loginfo('ground_truth_tf 启动：发布 map->odom（robot=%s）', self.robot)

    def _odom_cb(self, msg):
        with self.lock:
            self.odom = msg

    def _tick(self, _):
        with self.lock:
            odom = self.odom
        if odom is None:
            return
        try:
            r = self.get_model(self.robot, 'world')
        except rospy.ServiceException:
            return
        if not r.success:
            return
        bx, by = r.pose.position.x, r.pose.position.y
        byaw = yaw_of(r.pose.orientation)
        ox, oy = odom.pose.pose.position.x, odom.pose.pose.position.y
        oyaw = yaw_of(odom.pose.pose.orientation)
        # T_map_odom = T_map_base * inv(T_odom_base)
        c, s = math.cos(oyaw), math.sin(oyaw)
        dx, dy = bx - ox, by - oy
        tx = c * dx + s * dy
        ty = -s * dx + c * dy
        tyaw = byaw - oyaw
        t = TransformStamped()
        t.header.stamp = rospy.Time.now()
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'
        t.transform.translation.x = tx
        t.transform.translation.y = ty
        qz = math.sin(tyaw / 2.0)
        qw = math.cos(tyaw / 2.0)
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.br.sendTransform(t)


if __name__ == '__main__':
    rospy.init_node('ground_truth_tf')
    GroundTruthTf()
    rospy.spin()
