#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""测试用：模拟实体机器人发出的“就绪信号”。"""
import rospy
from std_msgs.msg import String


def main():
    rospy.init_node('fake_ready_pub', anonymous=True)
    item = rospy.get_param('~item', 'Food')
    delay = rospy.get_param('~delay', 3.0)
    rospy.sleep(delay)
    pub = rospy.Publisher('/sim_collab/ready', String, queue_size=1, latch=True)
    rospy.sleep(0.5)
    # 与实体机器人对接时，两端统一改成 JSON 也可以在这里拼接
    pub.publish(String(data=item))
    rospy.loginfo('已发送就绪信号: %s', item)


if __name__ == '__main__':
    main()
