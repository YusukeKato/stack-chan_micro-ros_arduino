# stack-chan_micro-ros_arduino
Base firmware to use [M5Stack StackChan](https://docs.m5stack.com/en/StackChan) from ROS 2 via micro-ROS (Arduino).
It bridges the hardware (motors, camera, sensors, speaker, screen) to ROS 2 topics. The face is drawn on the device; apps that decide the expression, speech and behaviors run on the PC side.

<img width="320" height="240" alt="stack-chan_micro-ros_arduino_servo-motor" src="https://github.com/user-attachments/assets/99937d38-68b9-4965-a578-3f4c2f4793d5" />

## Topics
Node: `stackchan_node`

| Topic | Type | Direction | Rate | QoS |
|---|---|---|---|---|
| `/stackchan/joint_states` | `sensor_msgs/msg/JointState` | publish | 10 Hz | best effort |
| `/stackchan/joint_commands` | `sensor_msgs/msg/JointState` | subscribe | - | reliable |
| `/stackchan/camera/image/compressed` | `sensor_msgs/msg/CompressedImage` | publish | 5 Hz | reliable |
| `/stackchan/battery_state` | `sensor_msgs/msg/BatteryState` | publish | 1 Hz | best effort |
| `/stackchan/touch_intensities` | `std_msgs/msg/Int32MultiArray` | publish | 10 Hz | best effort |
| `/stackchan/imu` | `sensor_msgs/msg/Imu` | publish | 10 Hz | best effort |
| `/stackchan/tone` | `std_msgs/msg/Float32MultiArray` | subscribe | - | reliable |
| `/stackchan/face/expression` | `std_msgs/msg/String` | subscribe | - | reliable |
| `/stackchan/face/mouth` | `std_msgs/msg/Float32` | subscribe | - | best effort |
| `/stackchan/voice/play` | `std_msgs/msg/String` | subscribe | - | reliable |
| `/stackchan/mic/chunk` | `std_msgs/msg/UInt8MultiArray` | publish | on touch | reliable |
| `/stackchan/voice/chunk` | `std_msgs/msg/UInt8MultiArray` | subscribe | - | best effort |
| `/stackchan/voice/ack` | `std_msgs/msg/Int32MultiArray` | publish | while receiving | best effort |
| `/stackchan/talk/state` | `std_msgs/msg/String` | publish | on change | reliable |

Sensor topics are best effort so that publishing never waits for delivery. To subscribe from your own node, use a best effort QoS (e.g. `rclpy.qos.qos_profile_sensor_data`); a reliable subscriber receives nothing. `ros2 topic echo` / `hz` adapt automatically.
The camera stays reliable because a frame is larger than one UDP packet (best effort cannot split it).

Each feature can be turned on/off in `config.h`. The camera and the talk are off by default (`ENABLE_CAMERA`, `ENABLE_TALK`); the talk needs an OpenAI API key.

## Development Environment
Verified on the following versions.
Other versions (e.g. Ubuntu 26.04 / ROS 2 Lyrical, or newer board packages and libraries) may not work.

- Ubuntu 24.04 LTS
- ROS 2 Jazzy
- Docker 29.9.3
- Arduino IDE 2.3.9 / arduino-cli 1.6.0

| Type | Name | Version |
|---|---|---|
| Board package | M5Stack (`m5stack:esp32`) | 3.3.7 |
| Board | M5CoreS3 (`m5stack:esp32:m5stack_cores3`) | default options |
| Library | micro_ros_arduino | 3.0.0-iron |
| Library | M5StackChan | 1.0.1 |
| Library | M5Unified | 0.2.16 |
| Library | M5GFX | 0.2.22 |

References:
- [ROS 2 Jazzy Installation](https://docs.ros.org/en/jazzy/Installation.html)
- [StackChan Arduino Sample Program Build and Flash](https://docs.m5stack.com/en/arduino/stackchan/program)
- [micro-ROS/micro_ros_arduino](https://github.com/micro-ROS/micro_ros_arduino)

## Usage
The repository holds two parts that are used together:

- `firmware/`: the Arduino sketch written to StackChan. It has a `COLCON_IGNORE` file, so colcon skips it.
- `stackchan_ros2/`: a ROS 2 package (`ament_python`) for the PC: the conversation node and its launch file.

### ROS 2 workspace (PC)
1. Clone this repository into the `src` folder of a ROS 2 workspace and build it. Only `stackchan_ros2` is built.

```sh
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/YusukeKato/stack-chan_micro-ros_arduino.git
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Add `source ~/ros2_ws/install/setup.bash` to `~/.bashrc` to use it in every terminal. The firmware steps below run in `~/ros2_ws/src/stack-chan_micro-ros_arduino`.

### Firmware (StackChan)
1. Copy `firmware/config.h.example` to `firmware/config.h` and edit it (Wi-Fi, micro-ROS Agent address, feature on/off).

```sh
cp firmware/config.h.example firmware/config.h
```

2. micro_ros_arduino 3.0.0-iron has no prebuilt library for ESP32-S3 (CoreS3). Copy the ESP32 one, otherwise the build fails. Do this again after reinstalling or updating micro_ros_arduino.

```sh
mkdir -p ~/Arduino/libraries/micro_ros_arduino/src/esp32s3
cp ~/Arduino/libraries/micro_ros_arduino/src/esp32/libmicroros.a ~/Arduino/libraries/micro_ros_arduino/src/esp32s3/
```

3. Allow access to the serial port of your StackChan (e.g. `/dev/ttyACM0`). You can find the port with `arduino-cli board list`.

```sh
sudo chmod a+rw /dev/ttyACM0
```

The setting is reset when the StackChan is reconnected. To allow it permanently, add your user to the `dialout` group and log in again.

```sh
sudo usermod -aG dialout $USER
```

4. Upload the program to your StackChan with Arduino IDE (open `firmware/firmware.ino`), or with arduino-cli:

```sh
arduino-cli compile -b m5stack:esp32:m5stack_cores3 firmware
arduino-cli upload -b m5stack:esp32:m5stack_cores3 -p <PORT> firmware
```

Replace `<PORT>` with the serial port of your StackChan (e.g. `/dev/ttyACM0`).

The sketch folder (`firmware/`) has its own `partitions.csv` (apps 3 MB x2 and a 9.9 MB data area for the voice clips); the build uses it instead of the board's default layout. The upload size limit shown by arduino-cli is still the default 1.25 MB.

5. Write the voice clips to your StackChan (once, and again when you change `firmware/data/`). See [Voice](#voice).

```sh
firmware/tools/upload_voice.sh <PORT>
```

### Run
1. Start micro-ROS Agent.

```sh
docker run -it --rm --net=host microros/micro-ros-agent:jazzy udp4 --port 8888 -v6
```

2. Press the reset button on your StackChan to restart it.
3. To talk with StackChan, start the PC node too (see [Talk](#talk)). The launch file can also start the micro-ROS Agent and VOICEVOX with Docker:

```sh
ros2 launch stackchan_ros2 talk.launch.py agent:=true voicevox:=true
```

## Screen
With `ENABLE_FACE = true` (default), the screen shows the logs below until the micro-ROS Agent is connected and the ROS 2 setup is done, then switches to the face (see [Face](#face)). Logs keep going to Serial. With `ENABLE_FACE = false`, the screen keeps showing the logs.

- Lines 1-6 (fixed, updated in place; values are rounded to fit one line):
  - `Joint  yaw 12.3  pitch 45.0 deg`
  - `Battery  93%  4.21 V  charging`
  - `IMU accel  x -0.3  y 0.1  z 9.7 m/s^2`
  - `IMU gyro  x 0.1  y 0.1  z -0.0 rad/s`
  - `Touch  front 3  middle 0  back 1`
  - `Camera  1.6 KB  q22` (JPEG size and quality)
- Line 7 and below (scrolling): boot progress (Wi-Fi, micro-ROS Agent), ready features, received commands, and `[WARN]` / `[ERROR]` messages

The scrolling log is also printed to Serial (115200 baud). The fixed lines are screen only.

## Features
### Motor
Joint angles are in [rad].

| Joint | Range [rad] | Positive direction |
|---|---|---|
| `yaw_joint` | -2.23 to 2.23 (±128°) | left |
| `pitch_joint` | 0.0 to 1.57 (0° to 90°) | up |

Out-of-range angles are clamped. With `name`, only the named joints move. Without `name`, `position` is `[yaw, pitch]`.

```sh
ros2 topic pub --once /stackchan/joint_commands sensor_msgs/msg/JointState "{name: [yaw_joint, pitch_joint], position: [0.5, 0.3]}"
ros2 topic pub --once /stackchan/joint_commands sensor_msgs/msg/JointState "{name: [pitch_joint], position: [0.0]}"
ros2 topic pub --once /stackchan/joint_commands sensor_msgs/msg/JointState "{position: [0.0, 0.0]}"
ros2 topic echo /stackchan/joint_states
```

### Camera
Off by default: turn it on with `ENABLE_CAMERA = true` in `config.h`. JPEG, 160 x 120, 5 Hz. Settings are at the top of `firmware/src/camera.cpp`.
A frame must fit in one micro-ROS message (about 2 KB), and frames near that limit broke the micro-ROS Agent. The JPEG quality is adjusted per frame (5-30) to keep frames below 1700 bytes. The Camera line on the screen shows the size and quality.

```sh
ros2 topic hz /stackchan/camera/image/compressed
ros2 run rqt_image_view rqt_image_view
```

> **Note:**
> If `rqt_image_view` doesn't work properly on Wayland, please switch to Xorg.

<img width="333" height="306" alt="rqt_image_view stack-chan camera image topic" src="https://github.com/user-attachments/assets/4afe2943-41d6-4adb-8c30-17c6df6c2393" />

### Battery
`voltage` [V], `current` [A], `percentage` [0.0-1.0], `power_supply_status` (1: charging, 2: discharging).

```sh
ros2 topic echo /stackchan/battery_state
```

### Touch
`data` is `[front, middle, back]`. Each value is 0 (no touch) or 1-3 (intensity).

```sh
ros2 topic echo /stackchan/touch_intensities
```

<img width="341" height="192" alt="stack-chan_micro-ros_arduino_touch" src="https://github.com/user-attachments/assets/5ee1efc9-c074-4b66-aa36-51406f1d2235" />

### IMU
`linear_acceleration` [m/s^2] and `angular_velocity` [rad/s] in ROS axes (X: forward, Y: left, Z: up), `frame_id: imu_link`.

- At rest with the head level, `linear_acceleration.z` is about +9.8 (gravity is measured upward, as in REP-145).
- `orientation` is not estimated (`orientation_covariance[0] = -1`).
- The IMU is in the head (CoreS3), so `imu_link` moves with `yaw_joint` / `pitch_joint`.
- Conversion from M5Unified axes (looking at the screen: X right, Y up, Z out of the screen): ROS `(x, y, z)` = M5 `(z, x, y)`.

```sh
ros2 topic echo /stackchan/imu
```

### Speaker
Play a tone with `[frequency Hz, duration ms]` (non-blocking). Off while `ENABLE_TALK = true` (see [Talk](#talk)). The volume is set by `SPEAKER_VOLUME` in `config.h`.
Range: 0-20000 Hz, 0-10000 ms (out of range is ignored with `[WARN]`). Frequency `0` stops the sound.

```sh
ros2 topic pub --once /stackchan/tone std_msgs/msg/Float32MultiArray "{data: [440.0, 500.0]}"
```

### Face
A simple face drawn with M5GFX: eyes, eyebrows and a mouth on a black background. Turn it off with `ENABLE_FACE = false` in `config.h`.

- Expressions: `neutral` (default), `happy`, `sad`, `angry`, `surprised`, `sleepy`. An unknown name is ignored with `[WARN]`.
- The eyes blink every 2-6 s (not in `happy` / `surprised` / `sleepy`).
- Lip sync: send the mouth open level 0.0-1.0 (e.g. the normalized volume of the speech) at 20-30 Hz. Below 0.05 the mouth is closed; when no level arrives for 300 ms, the mouth closes. In `angry` the mouth opens wide and follows the level at once; in the other expressions it opens smaller and moves smoothly (about 0.3 s to open fully).

```sh
ros2 topic pub --once /stackchan/face/expression std_msgs/msg/String "{data: happy}"
ros2 topic pub -r 20 --qos-reliability best_effort /stackchan/face/mouth std_msgs/msg/Float32 "{data: 0.8}"
```

### Voice
Plays voice clips (WAV) stored in the flash (LittleFS). Turn it off with `ENABLE_VOICE = false` in `config.h`. The volume is `SPEAKER_VOLUME`.

- `boot` plays at power-on and `ready` when the ROS 2 setup is done.
- Send a clip name (file name without `.wav`) to play it. A new clip stops the current one. An unknown name is ignored with `[WARN]`.
- While a clip plays, the mouth of the face moves with its volume (lip sync on the device).

```sh
ros2 topic pub --once /stackchan/voice/play std_msgs/msg/String "{data: hello}"
ros2 topic pub --once /stackchan/voice/play std_msgs/msg/String "{data: 'yes'}"
```

Quote `yes` and `no` on the command line: YAML reads them as `True` / `False` otherwise. Nodes that publish from code are not affected.

| Name | Voice | Name | Voice |
|---|---|---|---|
| `boot` | 起動しました | `unknown` | わかりません |
| `ready` | 準備完了です | `disconnected` | 接続が切れました |
| `start` | 開始します | `reconnected` | 再接続しました |
| `end` | 終了します | `battery_low` | バッテリーが少なくなりました |
| `red` | あか | `charging` | 充電を開始します |
| `blue` | あお | `error` | エラーが発生しました |
| `green` | みどり | `yes` | はい |
| `black` | くろ | `no` | いいえ |
| `white` | しろ | `hello` | こんにちは |
| `yellow` | きいろ | `thanks` | ありがとう |
| `found` | 見つけました | `success` | 成功しました |
| `failure` | 失敗しました | | |

Add or change clips:
1. Edit `VOICES` in `firmware/tools/generate_voice.py` (name -> text) and run it with the [VOICEVOX](https://voicevox.hiroshiba.jp/) engine. Any WAV can also be put in `firmware/data/voice/` by hand; 16 kHz / 16 bit / mono is recommended (lip sync works only with 16 bit mono).

```sh
docker run --rm -p 50021:50021 voicevox/voicevox_engine:cpu-latest
python3 firmware/tools/generate_voice.py
```

2. Write them with `firmware/tools/upload_voice.sh <PORT>`. Only the data partition is written; the firmware stays. The data area holds about 5 minutes of 16 kHz audio.

#### Voice clip license
The voice clips in `firmware/data/voice/` were made with VOICEVOX:春日部つむぎ.

- They follow the [VOICEVOX terms of use](https://voicevox.hiroshiba.jp/term/) and the [VOICEVOX「春日部つむぎ」terms of use](https://tsumugi-official.studio.site/rule): they can be used for commercial and non-commercial purposes with the credit `VOICEVOX:春日部つむぎ` shown somewhere (e.g. in a video or its description).
- The license of this repository (MIT) does not apply to the voice clips.
- If you use or redistribute the voice clips, or voices you generate with `firmware/tools/generate_voice.py`, you must follow these terms yourself. Another VOICEVOX voice has its own terms.

### Talk
Touch the head and speak (up to 8 s); StackChan answers with its voice. Off by default: set `ENABLE_TALK = true` in `config.h`. While it is on, the tone topic (`/stackchan/tone`) is off (micro-ROS allows only 5 subscriptions).

1. Recording starts on a touch (red dot on the face) and stops 1 s after you stop speaking. With no speech in 4 s, it is canceled (`unknown` is played).
2. The recording goes to the PC node, which makes a short reply with the OpenAI API and reads it with VOICEVOX ("..." on the face while waiting).
3. StackChan plays the reply with lip sync.

The chunk format and the protocol are described in `firmware/src/talk.h`.

PC node (needs an [OpenAI API key](https://platform.openai.com/api-keys), billed separately from ChatGPT):

```sh
docker run --rm -p 50021:50021 voicevox/voicevox_engine:cpu-latest
```

```sh
source ~/ros2_ws/install/setup.bash
export OPENAI_API_KEY=sk-...
ros2 run stackchan_ros2 stackchan_talk
```

Or with the launch file (`agent:=true` / `voicevox:=true` also start the micro-ROS Agent / VOICEVOX with Docker; `engine`, `speaker`, `chat_model`, `stt_model` and `no_body` set the options below):

```sh
ros2 launch stackchan_ros2 talk.launch.py voicevox:=true
```

Main options of `stackchan_talk`: `--chat-model` (default `gpt-5.4-mini`), `--stt-model` (`gpt-4o-mini-transcribe`), `--system-prompt`, `--speaker` (VOICEVOX style id, `8`: 春日部つむぎ). See `--help` for all.

StackChan also moves when asked (OpenAI function calling): look at an angle (e.g. 「右を向いて」「上を向いて」; left / right as seen from StackChan), nod, shake its head, change the expression. The face goes back to neutral 2 s after the reply (`--reset-delay`); the head keeps its angle until told otherwise (e.g. 「正面を向いて」). Nods and head shakes start and end at the front. The node publishes to `/stackchan/joint_commands` and `/stackchan/face/expression`; turn it off with `--no-body`.

Talk by text (skips speech recognition), or read any text aloud (no OpenAI needed):

```sh
ros2 topic pub --once /stackchan/talk/text std_msgs/msg/String "{data: 左を向いて}"
ros2 topic pub --once /stackchan/talk/say std_msgs/msg/String "{data: こんにちは}"
```

The replies use VOICEVOX:春日部つむぎ (see [Voice clip license](#voice-clip-license)).

## License
The source code is under the [MIT License](LICENSE). The voice clips in `firmware/data/voice/` are not: see [Voice clip license](#voice-clip-license).

## File Structure
```
firmware/                           # Arduino sketch (COLCON_IGNORE: skipped by colcon)
  firmware.ino                      # main: Wi-Fi, micro-ROS node, executor
  config.h.example                  # copy to config.h
  partitions.csv                    # flash layout (apps + LittleFS data)
  data/voice/                       # voice clips (written with tools/upload_voice.sh)
  tools/                            # generate_voice.py (VOICEVOX), upload_voice.sh
  src/
    motor.h/.cpp        # joint_states, joint_commands
    camera.h/.cpp       # camera/image/compressed
    battery.h/.cpp      # battery_state
    touch.h/.cpp        # touch_intensities
    imu.h/.cpp          # imu
    speaker.h/.cpp      # tone
    face.h/.cpp         # face/expression, face/mouth (face drawn on the screen)
    voice.h/.cpp        # voice/play (WAV clips in LittleFS, lip sync)
    talk.h/.cpp         # mic/chunk, voice/chunk, talk/state (conversation)
    display_log.h/.cpp  # logs to Serial and the screen
    ros_utils.h/.cpp    # stamp, string, publish and check helpers
    wifi_transport.h/.cpp  # Wi-Fi UDP transport to the micro-ROS Agent
stackchan_ros2/                     # ROS 2 package for the PC (ament_python)
  package.xml, setup.py, setup.cfg
  stackchan_ros2/talk.py            # stackchan_talk node (PC side of the conversation)
  launch/talk.launch.py             # stackchan_talk (+ micro-ROS Agent, VOICEVOX with Docker)
```

## Format
```sh
clang-format -i -style=file firmware/*.ino firmware/src/*.cpp firmware/src/*.h
```
