#!/usr/bin/env python3
import rospy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from geometry_msgs.msg import Twist
import numpy as np
import math

class LidarFollower:
    def __init__(self):
        rospy.init_node('lidar_follower')

        self.cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        self.scan_sub = None
        self.mode_sub = rospy.Subscriber('/robot/mode', String, self.mode_callback)

        self.target_distance = 0.45
        self.linear_speed = 3
        self.angular_speed = 3

    def mode_callback(self, mode):
        if mode.data == "follow":
            self.scan_sub = rospy.Subscriber('/scan', LaserScan, self.scan_callback)
        elif self.scan_sub != None:
            self.scan_sub.unregister()

    def scan_callback(self, scan):
        # Convert the LaserScan into numpy
        ranges = np.array(scan.ranges)

        # Clean up the values
        valid_indices = np.isfinite(ranges)
        ranges = ranges[valid_indices]
        angles = np.linspace(scan.angle_min, scan.angle_max, len(scan.ranges))[valid_indices]

        if len(ranges) == 0:
            rospy.logwarn("No valid ranges found")
            return

        # Find the closest object
        min_index = np.argmin(ranges)
        min_distance = ranges[min_index]
        angle_to_target = angles[min_index]
        rospy.logwarn(f"Minimum distance is = {min_distance} at angle {angle_to_target}")

        twist = Twist();

        left_err = 11*math.pi/6
        right_err = math.pi/6

        # If the target is within our detection range, we can try to follow it
        if min_distance <= 1:

            # If the target is to the left, turn left
            if angle_to_target < left_err and angle_to_target > math.pi:
                rospy.loginfo(f"GO LEFT")
                twist.angular.z = -self.angular_speed
            # If the target is to the right, turn right
            elif angle_to_target > right_err and angle_to_target <= math.pi:
                rospy.loginfo(f"GO RIGHT")
                twist.angular.z = self.angular_speed
            # If the target is where we want it, dont rotate
            else:
                rospy.loginfo(f"NO TURN")
                twist.angular.z = 0

            # If our target is too far, approach it
            if min_distance >= self.target_distance + 0.15:
                rospy.loginfo(f"I am trying to move closer")
                twist.linear.x = self.linear_speed
            # If we are too close, back off
            elif min_distance < self.target_distance:
                rospy.loginfo(f"GO AWAY")
                twist.linear.x = -self.linear_speed
            # If we are at the right distance, stop moving
            else:
                twist.linear.x = 0
        

        self.cmd_pub.publish(twist)

if __name__ == "__main__":
    try:
        follower = LidarFollower()
        rospy.spin()
    except rospy.ROSInterruptionException:
        pass


