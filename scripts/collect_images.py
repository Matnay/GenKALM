#!/usr/bin/env python3
"""Save CLAHE-enhanced camera frames for labelling."""
import os

import cv2
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

from landing_detection.perception import enhance

if __name__ == "__main__":
    rospy.init_node("collect_images")
    output = os.path.expanduser(rospy.get_param("~output", "~/landing_pad/images/train"))
    period = rospy.get_param("~period", 0.5)
    os.makedirs(output, exist_ok=True)
    bridge = CvBridge()
    count = 0
    while not rospy.is_shutdown():
        try:
            msg = rospy.wait_for_message("image", Image, timeout=5.0)
        except rospy.ROSException:
            rospy.logwarn("No image on %s", rospy.resolve_name("image"))
            continue
        # Named by timestamp so that repeated runs do not overwrite each other
        path = os.path.join(output, "{}.jpg".format(msg.header.stamp.to_nsec()))
        if not cv2.imwrite(path, enhance(bridge.imgmsg_to_cv2(msg, "mono8"))):
            rospy.logfatal("Could not write %s", path)
            break
        count += 1
        rospy.loginfo_throttle(5, "Saved %d images to %s", count, output)
        rospy.sleep(period)
