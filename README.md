# Torpedo ROV - Mission 1 software (Season 2027)

Laptop-side ROS 2 Jazzy software for **Mission 1 (manual maze navigation)**.
The operator drives the robot from a GUI, sees the FPV camera stream and the
sensor readings, and the software can optionally detect and identify the
colour of cubes.

Everything can be tested **without any hardware** using the included fake
ESP32 and a test camera.

## What it does

- Sends drive commands to the robot's ESP32 over Wi-Fi (UDP).
- Receives the ESP32 sensor data (distance) and shows it live.
- Receives and displays the FPV camera stream (phone stream, or test source).
- GUI with the FPV video, sensor reading, motion direction, robot status and
  detected cube. Each panel runs in its **own thread**.
- Keyboard driving from inside the GUI (W/A/S/D, arrows, space).
- Bonus: autonomous cube detection and colour identification (HSV).

## Architecture

```
 GUI (5 threads) --/cmd_vel--> esp_bridge_node --UDP "M,l,r"--> ESP32 (robot)
        ^                            |                               |
        |                            +<--------UDP "S,dist"----------+
        |
 camera_node --/fpv/image_raw--> cube_detector_node --/cube/detection-->  GUI
 (phone stream / test)                              --/cube/image_annotated-->
```

RQT graph of the running system:

![RQT graph](doc/rqt_graph.png)

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy (`ros-jazzy-desktop`)
- Extra packages:

```bash
sudo apt install -y python3-pyqt5 python3-opencv python3-numpy ros-dev-tools
# optional: ros-jazzy-joy (joystick), ros-jazzy-rqt-image-view, ros-jazzy-rqt-graph
```

## Build

```bash
mkdir -p ~/torpedo_ws/src
cd ~/torpedo_ws/src
git clone https://github.com/mohamed-sakr19/torpedo_robot.git
cd ~/torpedo_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Run `source ~/torpedo_ws/install/setup.bash` in every new terminal (or add it
to `~/.bashrc`).

## Quick test without hardware (simulation mode)

```bash
ros2 launch torpedo_robot mission1.launch.py
```

This starts the fake ESP32, the bridge, a test camera, the cube detector and
the GUI. Click inside the GUI window and press **W / A / S / D**.

Expected:

- The video shows a moving red square plus a green and a blue square, boxed
  and labelled by the detector.
- Distance shows random values (10-100 cm) and status is **CONNECTED**.
- Motion direction follows the keys: FORWARD, LEFT, RIGHT, BACKWARD, STOPPED.
- The terminal prints the commands the fake ESP32 receives, e.g. `M,153,153`.

## Controls (GUI window must be focused)

| Key | Action |
|---|---|
| W / Up | forward |
| S / Down | backward |
| A / Left | turn left |
| D / Right | turn right |
| Space | stop |

Movement is latched until another key is pressed. If the GUI window loses
focus the robot stops. The bridge also stops the robot if no command arrives
for 0.5 s.

## Using the real robot

```bash
ros2 launch torpedo_robot mission1.launch.py \
    esp_ip:=<ESP32_IP> \
    camera_source:="http://<PHONE_IP>:<PORT>/video" \
    fake_esp:=false
```

The laptop, the ESP32 and the phone must be on the same Wi-Fi network.

| Launch argument | Default | Meaning |
|---|---|---|
| `esp_ip` | `127.0.0.1` | IP address of the ESP32 |
| `camera_source` | `test` | `test`, a stream URL, a camera index (`0`) or a video file |
| `fake_esp` | `true` | start the built-in fake ESP32 (use `false` with real hardware) |
| `detect` | `true` | start the cube detector |

## ESP32 contract (for the firmware / hardware team)

UDP over Wi-Fi, port **4210** on the ESP32.

| Direction | Message | Meaning |
|---|---|---|
| laptop -> ESP32 | `M,<left>,<right>` | motor commands, each an integer -255..255, sent at 20 Hz |
| ESP32 -> laptop | `S,<distance_cm>` | distance reading (`-1` = invalid), about 10 Hz |

- The ESP32 learns the laptop's address from the first command it receives
  and sends sensor data back to that address.
- **Failsafe:** the ESP32 must stop both motors if no command arrives for
  500 ms.
- Mixing done on the laptop: `left = (forward - turn) * 255`,
  `right = (forward + turn) * 255`, clamped to -255..255.

The fake ESP32 (`ros2 run torpedo_robot fake_esp32`) implements this contract
and can be used to check the laptop side against any firmware change.

## Nodes and topics

| Node | Role | Topics |
|---|---|---|
| `esp_bridge_node` | UDP link to the ESP32 | sub `/cmd_vel`, pub `/sensors/distance` |
| `camera_node` | FPV camera source | pub `/fpv/image_raw` |
| `cube_detector_node` | HSV colour detection | sub `/fpv/image_raw`, pub `/cube/detection` (JSON), `/cube/image_annotated` |
| `gui_node` | Qt GUI, 5 worker threads (camera, sensor, direction, command, detection) | subscribes to all of the above, pub `/cmd_vel`, `/motion_direction` |
| `teleop_node` | standalone keyboard/joystick teleop (not started by the launch file) | pub `/cmd_vel`, `/motion_direction` |

## Cube detection

`cube_detector_node` converts each frame to HSV, thresholds red / green / blue
/ yellow, cleans the mask, and keeps square-ish blobs larger than `min_area`
(default 800 px). The GUI shows the largest cube's colour, position
(LEFT / CENTER / RIGHT) and size.

The HSV ranges are in `COLOR_RANGES` at the top of
`torpedo_robot/cube_detector_node.py`. **They are tuned for the synthetic test
colours and must be re-tuned with the real cubes and lighting.**

## Project structure

```
torpedo_robot/
  launch/mission1.launch.py       one-command startup
  torpedo_robot/
    esp_bridge_node.py            ESP32 UDP bridge
    camera_node.py                camera source
    cube_detector_node.py         cube detection
    gui_node.py                   GUI (threads per panel, keyboard control)
    teleop_node.py                standalone teleop
    fake_esp32.py                 fake ESP32 for testing
  doc/rqt_graph.png               RQT graph
```

## Troubleshooting

- **`No executable found` / `No module named torpedo_robot.xxx`**: rebuild
  (`colcon build --symlink-install`) and source `install/setup.bash`. A new
  file always needs a rebuild.
- **Keys do nothing**: click inside the GUI window first.
- **Duplicate node warning or ghost nodes**: stop old runs with Ctrl+C, then
  `ros2 daemon stop && ros2 daemon start`.
- **`NO DATA` status with the real robot**: check the ESP32 IP, that laptop
  and ESP32 share the same network, and that the firmware answers `S,...`.
- **No video from the phone**: open the stream URL in a browser on the laptop
  first to confirm it is reachable.

## Known limitations

- Tested only against the fake ESP32 and the synthetic camera so far; the real
  ESP32, the phone stream and real cubes are untested.
- HSV ranges need tuning on real cubes.
- Joystick (PS4) support exists in `teleop_node` (`input_mode:=joy`) but is
  untested, and it must not run together with the GUI keyboard control, since
  both publish `/cmd_vel`.
- Drive speeds (0.6 forward, 0.5 turn) are fixed in the code.