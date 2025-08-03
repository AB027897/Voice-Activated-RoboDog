#!/usr/bin/env python3
import rospy
import numpy as np
import cv2
from std_msgs.msg import String
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge, CvBridgeError
import math
import time

class ObjectDistance:
    def __init__(self, color_input=None):
        rospy.init_node('object_distance_node', anonymous=True)
        self.bridge = CvBridge()
        self.mode = rospy.Subscriber('/robot/mode', String, self.modeCallback) # Mode topic
        self.image_sub = None
        self.image_pub = rospy.Publisher('/detect_dist/image', Image, queue_size=10) # Processed image topic
        self.cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10) # Command velocity topic

        rospy.loginfo("Object Distance Node has been started.")

        self.target_distance = 0.15
        self.linear_speed = 3
        self.angular_speed = 3
        self.yaw_radians_x = 0.0
        self.yaw_radians_y = 0.0
        self.distance = 0.0
        self.frame_count = 0
        self.kp_angle = 0.5 # Proportional gain for angle control

        self.fx = 531.025 # Focal length in pixels (fx)
        self.fy = 538.458 # Focal length in pixels (fy)
        self.known_ball_size = 0.039  # meters diameter of the ball

        self.color_input = color_input
        self.now = time.time()
        self.last_command_time = 0

    def modeCallback(self, data):
        self.current_mode = data.data
        if self.current_mode == "fetch":
            self.image_sub = rospy.Subscriber('/usb_cam/image_raw', Image, self.imageCallback) # Camera raw image topic
        elif self.image_sub != None:
            self.image_sub.unregister() # Unregister the image subscriber if not in fetch mode

    def imageCallback(self, data):
        self.frame_count += 1
        if self.frame_count % 2 != 0:
            # Drop every 1 frames, only process every third frame
            return
        try:
            self.original = self.bridge.imgmsg_to_cv2(data, "bgr8") # Convert ROS image to OpenCV format
        except CvBridgeError as e:
            print(e)
            return
        
        if self.original is None:
            rospy.logwarn('Frame dropped, skipping detection.')
        else:
            self.detection_distance() # Call the detection and distance estimation function

    def estimate_distance(self, perceived_width_px, known_width_m, focal_length_px):
        return (known_width_m * focal_length_px) / perceived_width_px

    def undistort_image(self, image, K, D):
        h, w = image.shape[:2]
        new_K, roi = cv2.getOptimalNewCameraMatrix(K, D, (w, h), 1, (w, h))
        undistorted = cv2.undistort(image, K, D, None, new_K)
        return undistorted

    def detection_distance(self):
        frame = self.original

        # Load calibration data
        # calib_data = np.load("calibration_data.npz")
        # K = calib_data["K"]
        # D = calib_data["D"]

        # Color settings
        # red = (0, 0, 255)
        # green = (0, 255, 0)
        # blue = (255, 0, 0)
        # color = (255, 255, 255)
        clr_mask = None
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        current_twist = Twist() # Twist message for movement commands
        desired_twist = Twist() # Twist message for movement commands
        left_err = 11*math.pi/6 # 5.76
        right_err = math.pi/6 # 0.52

        # self.color_input = input("Enter Color of Ball (red/green/blue): ").strip().lower()
        if self.color_input == "red":
            lower_red1 = np.array([0, 40, 50])
            upper_red1 = np.array([5, 255, 255])
            lower_red2 = np.array([165, 40, 50])
            upper_red2 = np.array([185, 255, 255])

            clr_mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
            clr_mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
            clr_mask = cv2.bitwise_or(clr_mask1, clr_mask2)
        elif self.color_input == "green":
            lower_clr = np.array([35, 50, 40])
            upper_clr = np.array([80, 255, 255])
            clr_mask = cv2.inRange(hsv, lower_clr, upper_clr)
        elif self.color_input == "blue":
            lower_clr = np.array([90, 60, 0])
            upper_clr = np.array([130, 255, 255])
            clr_mask = cv2.inRange(hsv, lower_clr, upper_clr)
        else:
            rospy.logwarn("Invalid color entered, defaulting to white.")

        # ret, mask = cv2.threshold(frame[:,:,clr_ch], 0, 255, cv2.THRESH_BINARY)

        # mask3 = np.zeros_like(frame)
        # mask3[:,:,0] = mask
        # mask3[:,:,1] = mask
        # mask3[:,:,2] = mask

        # color_mask = cv2.bitwise_and(frame, mask3)

        # gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        # img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

        # gray = cv2.bitwise_and(img, 255 - mask3)

        # out = gray + color_mask

        color_mask = cv2.bitwise_and(frame, frame, mask=clr_mask)
        background = cv2.bitwise_and(frame, frame, mask=cv2.bitwise_not(clr_mask))

        # Step 4: Convert background to grayscale
        gray_background = cv2.cvtColor(background, cv2.COLOR_BGR2GRAY)
        gray_background = cv2.cvtColor(gray_background, cv2.COLOR_GRAY2BGR)

        # Step 5: Combine color part and gray background
        out = cv2.add(color_mask, gray_background)

        image_center_x = out.shape[1] // 2
        image_center_y = out.shape[0] // 2

        binary_mask = np.uint8(clr_mask) * 255

        contours, _ = cv2.findContours(binary_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if contours:
            largest_contour = max(contours, key=cv2.contourArea)
            ((x, y), radius) = cv2.minEnclosingCircle(largest_contour)

            dx_pixels = x - image_center_x
            dy_pixels = y - image_center_y

            if radius > 4:
                area = cv2.contourArea(largest_contour)
                perimeter = cv2.arcLength(largest_contour, True)
                if perimeter == 0:
                    return
                circularity = 4 * np.pi * area / (perimeter ** 2)

                if circularity > 0.15:
                    perceived_width_px = 2 * radius
                    self.distance = (self.known_ball_size * self.fx) / perceived_width_px

                    real_dx = (dx_pixels * self.distance) / self.fx
                    real_dy = (dy_pixels * self.distance) / self.fy

                    self.yaw_radians_x = math.atan((dx_pixels * self.distance) / (self.fx * self.distance))
                    # yaw_degrees_x = math.degrees(self.yaw_radians_x)

                    self.yaw_radians_y = math.atan((dy_pixels * self.distance) / (self.fy * self.distance))
                    # yaw_degrees_y = math.degrees(self.yaw_radians_y)

                    # Draw bounding box and info
                    cv2.circle(out, (int(x), int(y)), int(radius), (0,0,0), 2)
                    cv2.putText(out, f"{self.distance:.2f}m", (int(x), int(y)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,0,0), 2)
                    cv2.putText(out, f"dx: {real_dx:.2f}m", (int(x)+10, int(y)+30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 2)
                    cv2.putText(out, f"dy: {real_dy:.2f}m", (int(x)+10, int(y)+50),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 2)
                    cv2.putText(out, f"x degrees: {self.yaw_radians_x:.1f}", (10, 50),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 2)
                    cv2.putText(out, f"y degrees: {self.yaw_radians_y:.1f}", (10, 70),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 2)
                else:
                    self.distance = 0.0
                    self.yaw_radians_x = 0.0
                    self.yaw_radians_y = 0.0

        # If the target is to the left, turn left
        if self.yaw_radians_x < -0.3:
            rospy.loginfo(f"GO LEFT")
            desired_twist.angular.z = self.angular_speed
        # If the target is to the right, turn right
        elif self.yaw_radians_x > 0.3:
            rospy.loginfo(f"GO RIGHT")
            desired_twist.angular.z = -self.angular_speed
        # If the target is where we want it, dont rotate
        else:
            rospy.loginfo(f"NO TURN")
            desired_twist.angular.z = 0

        # If our target is too far, approach it
        if self.distance >= self.target_distance:
            rospy.loginfo(f"I am trying to move closer")
            desired_twist.linear.x = self.linear_speed
        else:
            desired_twist.linear.x = 0

        # Publish processed image
        ros_msg = self.bridge.cv2_to_imgmsg(out, encoding="bgr8")
        self.image_pub.publish(ros_msg)

        if self.now - self.last_command_time > 3:
            current_twist.linear.x = desired_twist.linear.x
            current_twist.angular.z = desired_twist.angular.z
            last_command_time = self.now

        # Movement commands
        #rate = rospy.Rate(10)
        self.cmd_pub.publish(current_twist)
        #rate.sleep()

if __name__ == '__main__':
    try:
        color_input = input("Enter Color of Ball (red/green/blue): ").strip().lower()
        node = ObjectDistance(color_input)
        rospy.spin()
    except rospy.ROSInterruptionException:
        pass
