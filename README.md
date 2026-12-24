# Don's Rasprover

ROS2 Jazzy workspace for my Waveshare Rasprover robot.

![Rasprover](images/20260719_212227.jpg)

## Packages

- **rasprover_msgs**: Custom messages and services (UpdateOLED service)
- **rasprover_bringup**: Core robot nodes (ESP32 bridge with OLED service, joystick teleop, Piper speech node)
- **rasprover_controller**: Encoder odometry and motion control
- **rasprover_description**: URDF models and STL meshes
- **rasprover_utils**: OLED display client, safety stop
- **rasprover_tools**: Joystick and keyboard teleoperation
- **rasprover_tracking**: OpenCV color tracking and follow controller (spoken state changes) 

## Hardware

- Waveshare Rasprover chassis (4-wheel skid-steer)
- Raspberry Pi 5
- ESP32 motor controller (UART communication)
- LD19 LIDAR
- USB camera
- USB audio adapter + speaker (JMTek, pinned as `USBAudio` by udev)
- Battery voltage monitoring (via ESP32)
- OLED display (via ESP32)
- IMU (via ESP32)

## Dependencies

### Third-party ROS2 Packages
```bash
cd ~/rasprover_ws/src
git clone https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2.git
```

### System Dependencies
```bash
sudo apt install ros-jazzy-twist-mux ros-jazzy-xacro ros-jazzy-joint-state-publisher \
  ros-jazzy-joy ros-jazzy-usb-cam ros-jazzy-web-video-server \
  python3-serial python3-smbus python3-venv espeak
```
(`espeak` is only needed if `tts_engine` is set to `espeak`.)

### Piper Text-to-Speech
Piper runs from its own venv, so it stays out of the system Python that ROS uses.
```bash
python3 -m venv ~/piper_venv
~/piper_venv/bin/pip install piper-tts
mkdir -p ~/piper_voices
~/piper_venv/bin/python -m piper.download_voices --data-dir ~/piper_voices en_US-lessac-medium
```
Test it:
```bash
~/piper_venv/bin/python -m piper --data-dir ~/piper_voices -m en_US-lessac-medium \
  --output-raw -- 'Hello, I am RasPRover' \
  | aplay -D plughw:USBAudio,0 -r 22050 -f S16_LE -c 1 -t raw
```

## Build
```bash
cd ~/rasprover_ws
colcon build
source install/setup.bash
```

## Usage

Launch the robot base system (includes joystick teleop and the speech node):
```bash
ros2 launch rasprover_bringup robot_base.launch.py
```

Launch color tracking and follow:
```bash
ros2 launch rasprover_tracking tracking.launch.py
```

Make the robot say something:
```bash
ros2 topic pub --once /speak std_msgs/msg/String "data: 'Hello'"
```

## Architecture

The system uses a service-based architecture for OLED updates:
- **ESP32 Bridge** (server): Owns serial port, provides `/update_oled` service, publishes `/voltage`, and publishes low-battery warnings to `/speak`
- **OLED Display** (client): Calls service to update display with status info

All speech goes through one node:
- **Speech Node**: Subscribes to `/speak` (`std_msgs/String`) and speaks each message in turn with Piper using the hfc-medium voice(or espeak as a fallback) through the USB audio device. Voice settings live under `speech_node` in `robot_params.yaml`.
- **Publishers**: ESP32 Bridge (low-battery warning), Follow Controller (target acquired / lost / search timed out)
