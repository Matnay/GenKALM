#!/usr/bin/env python
from std_msgs.msg import Int32
import rospy, cv2, cv_bridge, numpy
from sensor_msgs.msg import Image
import cv2
import numpy as np
from matplotlib import pyplot as plt


def image_callback(msg):
    bridge = cv_bridge.CvBridge()
    image = bridge.imgmsg_to_cv2(msg)
    cv2.imwrite(str(count)+'.jpg',image)
    count+=1

if __name__ == '__main__':	
	rospy.init_node('follower')
	image_sub = rospy.Subscriber('/quad_f450_camera/camera_link/raw_image',Image,image_callback)
	rospy.spin()
