#!/usr/bin/env python3
import rospy
from std_msgs.msg import String
from puppy_control.msg import Pose
import math


class Sit:
    def __init__(self):
        rospy.init_node('sit', anonymous=False)
        self.mode = rospy.Subscriber('/robot/mode', String, self.mode_callback)
        self.pose = rospy.Publisher('/puppy_control/pose', Pose, queue_size=1) # Command pose topic
        rospy.loginfo("Sit node has started.")

    def mode_callback(self, msg):
        rospy.loginfo(msg.data)
        if msg.data == "down":
            rospy.loginfo("Proceeding with down")
            PuppyPose = {'roll':math.radians(0), 'pitch':math.radians(0), 'yaw':0.000, 'height':-5, 'x_shift':2, 'stance_x':0, 'stance_y':0}
            self.pose.publish(stance_x=PuppyPose['stance_x'], stance_y=PuppyPose['stance_y'], x_shift=PuppyPose['x_shift']
            ,height=PuppyPose['height'], roll=PuppyPose['roll'], pitch=PuppyPose['pitch'], yaw=PuppyPose['yaw'], run_time = 500)
        elif msg.data == "up":
            rospy.loginfo("Proceeding with up")
            PuppyPose = {'roll':math.radians(0), 'pitch':math.radians(0), 'yaw':0.000, 'height':-15, 'x_shift':0.0, 'stance_x':0, 'stance_y':0}
            self.pose.publish(stance_x=PuppyPose['stance_x'], stance_y=PuppyPose['stance_y'], x_shift=PuppyPose['x_shift']
            ,height=PuppyPose['height'], roll=PuppyPose['roll'], pitch=PuppyPose['pitch'], yaw=PuppyPose['yaw'], run_time = 500)
        elif msg.data == "sit":
            rospy.loginfo("Proceeding with sit")
            PuppyPose = {'roll':math.radians(0), 'pitch':math.radians(15), 'yaw':0.000, 'height':-10, 'x_shift':-0.3, 'stance_x':0, 'stance_y':0}
            self.pose.publish(stance_x=PuppyPose['stance_x'], stance_y=PuppyPose['stance_y'], x_shift=PuppyPose['x_shift']
            ,height=PuppyPose['height'], roll=PuppyPose['roll'], pitch=PuppyPose['pitch'], yaw=PuppyPose['yaw'], run_time = 500)

if __name__=="__main__":
    Sit()
    rospy.spin()
