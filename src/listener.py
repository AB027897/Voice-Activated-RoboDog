#!/usr/bin/env python3
import rospy
from std_msgs.msg import String
import pyaudio
import json
from vosk import Model, KaldiRecognizer
import rospkg


class Listener:
    def __init__(self):
        rospy.init_node('listener', anonymous=False)
        self.publisher = rospy.Publisher('/voice/command', String, queue_size=10)
        rospy.loginfo("Listener has started.")

        # Load Vosk model
        rospack = rospkg.RosPack()
        # Modify the path to the Vosk model as per your setup
        package_path = rospack.get_path('RoboDog')
        rospy.loginfo(package_path)
        rospy.loginfo("Loading Vosk model...")
        self.model = Model(package_path+ "/src/vosk-model-small-en-us-0.15/vosk-model-small-en-us-0.15")
        self.recognizer = KaldiRecognizer(self.model, 16000)

        # Setup microphone
        self.p = pyaudio.PyAudio()
        self.stream = self.p.open(format=pyaudio.paInt16,
                                  channels=1,
                                  rate=16000,
                                  input=True,
                                  frames_per_buffer=8000)
        self.stream.start_stream()

    def get_audio(self):
        while not rospy.is_shutdown():
            data = self.stream.read(4000, exception_on_overflow=False)
            if self.recognizer.AcceptWaveform(data):
                result = json.loads(self.recognizer.Result())
                text = result.get('text', '')
                if text.strip() != "":
                    self.publisher.publish(text)
                    rospy.loginfo(f"{text}")

if __name__ == "__main__":
    listener = Listener()
    listener.get_audio()
    rospy.spin()