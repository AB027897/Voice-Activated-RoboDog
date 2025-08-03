#!/usr/bin/env python3

# Import libraries
import rospy
from std_msgs.msg import String, Int64
import threading, os, subprocess
from collections import deque

# Description: Controls the robots actions according to inputs
#
# Subscribed Inputs: 
#   - /voice/command: String buffer from speech recognition node
#   - /action/id: Int64 id of currently running action node
#
# Output:
#   - /robot/mode: String of corresponding command
#

class CommandController():
    # Constant properties
    NAME_PHRASE = 'dog'
    COMMAND_LIST = ('fetch', 'follow', 'go', 'down', 'sit', 'up', 'stop', 'wait')

    """
    CommandController initialization routine
    """
    def __init__(self):
        # Initiate the Node class's constructor and give it a name
        rospy.init_node('CommandController')

        # Subscribed topics
        self.subscribed = {
            "voice_command": rospy.Subscriber("/voice/command", String, self.recvWordsCallback),
            "curr_action_id": rospy.Subscriber("/action/id", Int64, self.actionCtrlCallback),
        }
        # Published topics
        self.published = {
            "robot_mode": rospy.Publisher("/robot/mode", String, queue_size=1),
        }

        # Initialization fields   
        self.ctrlID = os.getpid()
        self.runningID = self.ctrlID
        self.runningProcess = None

        self.commandWaiting = False
        self.waitTimer = threading.Timer(10.0, self._timeoutTrigger)
        self.wordBuffer = deque()
        self.wordLock = threading.Lock()
    
    """
    Helper functions
    """
    def _timeoutTrigger(self):
            print("Command timeout triggered!")
            self.commandWaiting = False

    def _actionControl(self, action: str):
        signal = String()
        # Check if current published action is running
        if self.runningID != self.ctrlID:
            # Output stop signal
            signal.data = 'stop'
            self.published['robot_mode'].publish(signal)
            # Poll until runningID == ctrlID (i.e. wait for current action to stop)
            print(f"Waiting for current action with ID {self.runningID} to stop")
            while self.runningID != self.ctrlID:
                pass
        # Run action
        print(f"Signaling '{action}' node")
        signal.data = action
        self.published['robot_mode'].publish(signal)
        """if action == "follow":
            if self.runningProcess != None:
                self.runningProcess.terminate()
            self.runningProcess = subprocess.Popen(["rosrun", "voice_commands", "lidar_follower.py"], stdout=subprocess.PIPE)
        elif action == "fetch":
            if self.runningProcess != None:
                self.runningProcess.terminate()
            self.runningProcess = subprocess.Popen(["rosrun", "voice_commands", "object_follower.py"], stdout=subprocess.PIPE)
        elif action == "stop" and self.runningProcess != None:
            self.runningProcess.terminate()"""

    """
    /voice/command topic subscription callback function
    """
    def recvWordsCallback(self, newWords: String):
        print(f"{newWords}: type {type(newWords)}")
        newWords = newWords.data.split()
        print(f"{newWords}: type {type(newWords)}")
        # Attempt to acquire buffer lock
        self.wordLock.acquire()
        # Add received words to word buffer for processing
        for word in newWords:
            self.wordBuffer.append(word.strip().lower())
        # Parse word buffer
        for word in list(self.wordBuffer):
            if word == CommandController.NAME_PHRASE:
                print(f"Name '{word}' detected!")
                self.commandWaiting = True
                self.waitTimer.cancel() # In case it is still running
                self.waitTimer = threading.Timer(10.0, self._timeoutTrigger)
                self.waitTimer.start()
                self._actionControl('stop')
            elif self.commandWaiting:
                if word in CommandController.COMMAND_LIST:
                    print(f"Valid command sequence detected! - '{CommandController.NAME_PHRASE} {word}'")
                    self._actionControl(word)
                self.commandWaiting = False
            self.wordBuffer.popleft()
        # Release lock
        self.wordLock.release()

    """
    /action/id subscription callback function
    """
    def actionCtrlCallback(self, actionID: Int64):
        if actionID.data == 0:
            print("/action/id topic control released!")
            self.runningID = self.ctrlID
            self._actionControl('wait')
        else:
            print("/action/id topic control claimed!")
            self.runningID = actionID.data

if __name__ == '__main__':
    try:
        controller = CommandController()
        rospy.spin()
    except rospy.ROSInterruptException:
        print(f"[ERROR][PID: {os.getpid}] Failure in CommandController node creation and execution.")

