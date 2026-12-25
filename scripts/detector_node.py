#!/usr/bin/env python3
"""Detect the landing pad and publish its Kalman-filtered state."""
import cv2
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from ultralytics import YOLO

from landing_detection.msg import States
from landing_detection.perception import PadKalmanFilter, corners_to_state, enhance


class DetectorNode:
    def __init__(self):
        self.model = YOLO(rospy.get_param("~model"))
        self.confidence = rospy.get_param("~confidence", 0.5)
        self.max_coast = rospy.get_param("~max_coast", 1.0)
        self.filter = PadKalmanFilter(
            rospy.get_param("~process_noise", 200.0), rospy.get_param("~measurement_noise", 4.0))
        self.bridge = CvBridge()
        self.last_stamp = None
        self.last_detection = None
        self.state_pub = rospy.Publisher("/predicted_states", States, queue_size=1)
        self.image_pub = rospy.Publisher("~image", Image, queue_size=1)
        # The large buffer keeps rospy from queueing stale frames.
        rospy.Subscriber("image", Image, self.image_callback, queue_size=1, buff_size=2 ** 24)

    def detect(self, image):
        """Return the corners of the most confident box, or None."""
        result = self.model.predict(image, conf=self.confidence, verbose=False)[0]
        if result.obb is not None:  # Oriented model
            boxes, corners = result.obb, result.obb.xyxyxyxy
        else:  # Axis-aligned model: the yaw of the pad is not observable
            boxes, corners = result.boxes, result.boxes.xyxy[:, [0, 1, 2, 1, 2, 3, 0, 3]]
        if len(boxes) == 0:
            return None
        return corners[int(boxes.conf.argmax())].cpu().numpy().reshape(4, 2)

    def image_callback(self, msg):
        image = enhance(self.bridge.imgmsg_to_cv2(msg, "mono8"))
        corners = self.detect(image)
        stamp = msg.header.stamp

        if self.filter.x is not None:
            dt = (stamp - self.last_stamp).to_sec()
            if dt < 0 or (stamp - self.last_detection).to_sec() > self.max_coast:
                self.filter.reset()
            else:
                self.filter.predict(dt)
        self.last_stamp = stamp
        if corners is not None:
            self.filter.update(corners_to_state(corners))
            self.last_detection = stamp

        if self.filter.x is not None:
            state = self.filter.state
            self.state_pub.publish(States(msg.header, msg.width, msg.height, *state))
            cv2.circle(image, (int(state[0]), int(state[1])), 4, (0, 0, 255), -1)
        if self.image_pub.get_num_connections():
            if corners is not None:
                cv2.polylines(image, [corners.astype(int)], True, (0, 255, 0), 2)
            self.image_pub.publish(self.bridge.cv2_to_imgmsg(image, "bgr8", msg.header))


if __name__ == "__main__":
    rospy.init_node("detector")
    DetectorNode()
    rospy.spin()
