#!/usr/bin/env python3

import rospy
import cv2
import numpy as np
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image

class HSVClickDetector:
    def __init__(self):
        self.bridge = CvBridge()
        self.image_sub = rospy.Subscriber("/usb_cam/image_raw", Image, self.image_callback)
        self.current_frame = None

        cv2.namedWindow("Camera Feed - Click to get HSV")
        cv2.setMouseCallback("Camera Feed - Click to get HSV", self.mouse_callback)

    def image_callback(self, data):
        try:
            frame = self.bridge.imgmsg_to_cv2(data, "bgr8")
            self.current_frame = frame
            cv2.imshow("Camera Feed - Click to get HSV", frame)
            cv2.waitKey(1)
        except CvBridgeError as e:
            rospy.logerr(e)

    def mouse_callback(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and self.current_frame is not None:
            hsv = cv2.cvtColor(self.current_frame, cv2.COLOR_BGR2HSV)
            pixel = hsv[y, x]
            rospy.loginfo("HSV at ({}, {}): {}".format(x, y, pixel))

if __name__ == "__main__":
    rospy.init_node('hsv_click_detector', anonymous=True)
    hsv_click_detector = HSVClickDetector()
    try:
        rospy.spin()
    except KeyboardInterrupt:
        print("Shutting down")
    cv2.destroyAllWindows()
