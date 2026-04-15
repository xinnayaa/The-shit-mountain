#!/usr/bin/env python3
#coding = utf-8

import rospy
from std_msgs.msg import String

def chao_call_back(msg):
    rospy.loginfo(msg.data)

def yao_call_back(msg):
    rospy.logwarn(msg.data)

if __name__ == "__main__":
    rospy.init_node("ma_node")

    sub = rospy.Subscriber("fight",String,chao_call_back,queue_size=10)
    sub_2 = rospy.Subscriber("follow",String,yao_call_back,queue_size=10)

    rospy.spin()