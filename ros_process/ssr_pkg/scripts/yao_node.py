#!/usr/bin/env python3
#coding = utf-8

import rospy
from std_msgs.msg import String

if __name__ == "__main__":
    rospy.init_node("yao_node")
    rospy.logwarn("是谁的小鹿啊！")

    pub = rospy.Publisher("follow",String,queue_size=10)

    rate = rospy.Rate(10)

    while not rospy.is_shutdown():
        rospy.loginfo("躲着")
        msg = String()
        msg.data = "求带飞,giegie"
        pub.publish(msg)
        rate.sleep()