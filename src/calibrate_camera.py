#!/usr/bin/env python3
import rospy
from std_msgs.msg import String
import cv2
import numpy as np
import glob
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image # Image is the message type
from geometry_msgs.msg import Twist

class CalibrateCamera():
    def __init__(self):
        rospy.init_node('calibrate', anonymous=False)
        self.bridge = CvBridge()
        self.subscription = rospy.Subscriber('/usb_cam/image_raw', Image, self.imageCallback)
        self.subscription # prevent unused variable warning
        self.publisher = rospy.Publisher('/usb_cam/detect', Image, queue_size=10)
        rospy.loginfo("Camera Calibration Node has been started.")
        self.original = None

    def imageCallback(self, data):
        rate = rospy.Rate(10) 
        while not rospy.is_shutdown():
            try:
                self.original = self.bridge.imgmsg_to_cv2(data, "bgr8")
                cv2.imshow("window", self.original)
            except CvBridgeError as e:
                rospy.loginfo(e)
            if self.original is None:
                rospy.loginfo('frame dropped, skipping detecting')
            else:       
                    k = cv2.waitKey(10)
                    if k == ord('s'):
                        rospy.loginfo("Saving image for calibration.")
                        self.take_image()
                    elif k == ord('c'):
                        rospy.loginfo("Calibrating camera.")
                        self.calibrate_camera()
                        rospy.loginfo("Camera calibration completed!")
                        break
        rate.sleep()
        self.publisher.publish(self.original)


    def take_image(self):
        frame = self.original
        cnt = 0

        while cnt <= 1:
            cv2.imshow("test", frame)
            k = cv2.waitKey(1)
            if k == 27: # ESC key to stop
                break
            if k == ord('s'): # 's' key to save image
                cv2.imwrite(f'/home/pi/puppy_pi/src/voice_commands/calibration_images/frame{cnt}.jpg', frame)
                rospy.loginfo("Image saved!")
                cnt += 1

    def calibrate_camera(self):
        CHECKERBOARD = (8, 6)
        SQUARE_SIZE_MM = 30

        objp = np.zeros((CHECKERBOARD[0] * CHECKERBOARD[1], 3), np.float32)
        objp[:, :2] = np.mgrid[0:CHECKERBOARD[0], 0:CHECKERBOARD[1]].T.reshape(-1, 2) * SQUARE_SIZE_MM

        objpoints = [] #3d
        imgpoints = [] #2d

        images = glob.glob("/home/pi/puppy_pi/src/voice_commands/calibration_images/*.jpg")
        if not images:
            rospy.loginfo("No calibration images found!")

        for fname in images:
            img = cv2.imread(fname)
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

            # find corners
            ret, corners = cv2.findChessboardCorners(gray,CHECKERBOARD,None)

            if ret == True:
                objpoints.append(objp)
                corners_refined = cv2.cornerSubPix(gray,corners,(11, 11),(-1, -1),(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
                )
                imgpoints.append(corners_refined)

                # draw corners
                cv2.drawChessboardCorners(img, CHECKERBOARD, corners_refined, ret)
                cv2.imshow("Corners", img)
                cv2.waitKey(500)

        cv2.destroyAllWindows()

        # calibrate
        ret, K, D, rvecs, tvecs = cv2.calibrateCamera(objpoints,imgpoints,gray.shape[::-1],None,None)

        rospy.loginfo("Camera Matrix (K):")
        rospy.loginfo(K)
        rospy.loginfo(f"\nFocal Length (fx, fy): ({K[0,0]:.2f}, {K[1,1]:.2f}) pixels")

        np.savez("/home/pi/puppy_pi/src/voice_commands/calibration_data.npz", K=K, D=D)
        rospy.loginfo("Calibration data saved to calibration_data.npz")

        # ----------------- PROJECTION ERROR -----------------
        mean_error = 0
        for i in range(len(objpoints)):
            imgpoints2, _ = cv2.projectPoints(objpoints[i], rvecs[i], tvecs[i], K, D)
            error = cv2.norm(imgpoints[i], imgpoints2, cv2.NORM_L2)/len(imgpoints2)
            mean_error += error
        
        rospy.loginfo( "total error: {}".format(mean_error/len(objpoints)) )

if __name__ == '__main__':
    cameraCalibration = CalibrateCamera()
    rospy.spin()
