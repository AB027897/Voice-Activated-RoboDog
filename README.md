# PuppyPi Voice Command Robot

This project controls a robot dog ("PuppyPi") using voice commands, computer vision, and LIDAR. It is built as a ROS (Robot Operating System) package and includes nodes for speech recognition, command handling, camera calibration, object following, color detection, and LIDAR-based following.

## Features

- **Voice Command Control:** Uses Vosk speech recognition to interpret spoken commands and publish them to ROS topics.
- **Command Handler:** Listens for voice commands and manages robot modes and actions.
- **Camera Calibration:** Calibrates the robot's camera using chessboard images for accurate vision-based tasks.
- **Object Following:** Detects and follows colored balls using computer vision, estimating distance and direction.
- **Color Detection:** Allows interactive HSV color picking from camera feed for tuning object detection.
- **LIDAR Following:** Follows objects or people using LIDAR data for distance and angle estimation.
- **Sit/Stand/Sit Down:** Responds to posture commands to control the robot's pose.

## Directory Structure

```
calibration_data.npz           # Camera calibration data
CMakeLists.txt                 # ROS package build configuration
package.xml                    # ROS package manifest
README.md                      # Project documentation
calibration_images/            # Images for camera calibration
src/
  calibrate_camera.py          # Camera calibration node
  color.py                     # HSV color picker node
  command_handler.py           # Voice command handler node
  lidar_follower.py            # LIDAR-based following node
  listener.py                  # Speech recognition node
  object_follower.py           # Vision-based object following node
  sit.py                       # Pose control node
  vosk-model-small-en-us-0.15/ # Vosk speech recognition model
```

## ROS Nodes

### 1. `listener.py`
- Listens to microphone input, recognizes speech using Vosk, and publishes recognized commands to `/voice/command`.

### 2. `command_handler.py`
- Subscribes to `/voice/command` and `/action/id`.
- Publishes robot mode commands to `/robot/mode` based on recognized phrases.

### 3. `calibrate_camera.py`
- Captures calibration images and performs camera calibration using chessboard patterns.
- Saves calibration data to `calibration_data.npz`.

### 4. `object_follower.py`
- Detects colored balls (red/green/blue) in camera feed.
- Estimates distance and direction to the ball and publishes movement commands to `/cmd_vel`.

### 5. `color.py`
- Displays camera feed and allows clicking to get HSV values for color tuning.

### 6. `lidar_follower.py`
- Uses LIDAR data to follow the closest object.
- Publishes movement commands to `/cmd_vel`.

### 7. `sit.py`
- Controls the robot's pose (sit, stand, down) based on `/robot/mode` commands.

## Setup

1. **Install ROS** (e.g., Melodic, Noetic) and required dependencies:
   - `rospy`, `std_msgs`, `sensor_msgs`, `geometry_msgs`, `cv_bridge`, `vosk`, `pyaudio`, `numpy`, `opencv-python`, `rospkg`

2. **Download Vosk Model:**
   - Place the Vosk model in `src/vosk-model-small-en-us-0.15/vosk-model-small-en-us-0.15/`

3. **Camera Calibration:**
   - Run `calibrate_camera.py` to collect calibration images and calibrate the camera.

4. **Launch Nodes:**
   - Start the required nodes using `rosrun` or launch files.

## Example Usage

- Say "dog fetch" to start object following.
- Say "dog follow" to start LIDAR following.
- Say "dog sit", "dog up", or "dog down" to control the robot's posture.

## Customization

- Adjust color detection thresholds in [`object_follower.py`](src/object_follower.py).
- Tune HSV values interactively using [`color.py`](src/color.py).
- Update camera calibration by collecting new images and running [`calibrate_camera.py`](src/calibrate_camera.py).