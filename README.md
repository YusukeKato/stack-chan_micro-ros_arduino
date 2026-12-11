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
1. Clone this repository.

```sh
git clone https://github.com/YusukeKato/stack-chan_micro-ros_arduino.git
```

2. Copy `config.h.example` to `config.h` and edit it (Wi-Fi, micro-ROS Agent address, feature on/off).
3. micro_ros_arduino 3.0.0-iron has no prebuilt library for ESP32-S3 (CoreS3). Copy the ESP32 one, otherwise the build fails. Do this again after reinstalling or updating micro_ros_arduino.

```sh
mkdir -p ~/Arduino/libraries/micro_ros_arduino/src/esp32s3
cp ~/Arduino/libraries/micro_ros_arduino/src/esp32/libmicroros.a ~/Arduino/libraries/micro_ros_arduino/src/esp32s3/
```

4. Allow access to the serial port of your StackChan (e.g. `/dev/ttyACM0`). You can find the port with `arduino-cli board list`.

```sh
sudo chmod a+rw /dev/ttyACM0
```

The setting is reset when the StackChan is reconnected. To allow it permanently, add your user to the `dialout` group and log in again.

```sh
sudo usermod -aG dialout $USER
```

5. Upload the program to your StackChan with Arduino IDE, or with arduino-cli:

```sh
arduino-cli compile -b m5stack:esp32:m5stack_cores3 .
arduino-cli upload -b m5stack:esp32:m5stack_cores3 -p <PORT> .
```

Replace `<PORT>` with the serial port of your StackChan (e.g. `/dev/ttyACM0`).

The sketch folder has its own `partitions.csv` (apps 3 MB x2 and a 9.9 MB data area for the voice clips); the build uses it instead of the board's default layout. The upload size limit shown by arduino-cli is still the default 1.25 MB.

6. Write the voice clips to your StackChan (once, and again when you change `data/`). See [Voice](#voice).

```sh
tools/voice/upload_voice.sh <PORT>
```

7. Start micro-ROS Agent.

```sh
docker run -it --rm --net=host microros/micro-ros-agent:jazzy udp4 --port 8888 -v6
```

8. Press the reset button on your StackChan to restart it.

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
Off by default: turn it on with `ENABLE_CAMERA = true` in `config.h`. JPEG, 160 x 120, 5 Hz. Settings are at the top of `src/camera.cpp`.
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
1. Edit `VOICES` in `tools/voice/generate_voice.py` (name -> text) and run it with the [VOICEVOX](https://voicevox.hiroshiba.jp/) engine. Any WAV can also be put in `data/voice/` by hand; 16 kHz / 16 bit / mono is recommended (lip sync works only with 16 bit mono).

```sh
docker run --rm -p 50021:50021 voicevox/voicevox_engine:cpu-latest
python3 tools/voice/generate_voice.py
```

2. Write them with `tools/voice/upload_voice.sh <PORT>`. Only the data partition is written; the firmware stays. The data area holds about 5 minutes of 16 kHz audio.

#### Voice clip license
The voice clips in `data/voice/` were made with VOICEVOX:春日部つむぎ.

- They follow the [VOICEVOX terms of use](https://voicevox.hiroshiba.jp/term/) and the [VOICEVOX「春日部つむぎ」terms of use](https://tsumugi-official.studio.site/rule): they can be used for commercial and non-commercial purposes with the credit `VOICEVOX:春日部つむぎ` shown somewhere (e.g. in a video or its description).
- The license of this repository (MIT) does not apply to the voice clips.
- If you use or redistribute the voice clips, or voices you generate with `tools/voice/generate_voice.py`, you must follow these terms yourself. Another VOICEVOX voice has its own terms.

### Talk
Talk with StackChan: touch the head, speak for up to 8 seconds, and StackChan answers with its voice. Off by default: turn it on with `ENABLE_TALK = true` in `config.h` (it needs an OpenAI API key on the PC).

micro_ros_arduino allows only 5 subscriptions, so the tone topic (`/stackchan/tone`, [Speaker](#speaker)) is off while `ENABLE_TALK = true`.

1. Touching the head sensor (front, middle or back) starts recording (16 kHz / 16 bit / mono). A red dot is shown on the face while recording. Recording stops 1 s after you stop speaking, or after `TALK_RECORD_MS` (8 s by default). The first 0.5 s (the touch noise) is ignored and speech means 0.3 s of loud sound in a row. When no speech is heard in the first 4 s, it is canceled and StackChan says `unknown`. The thresholds are at the top of `src/talk.cpp`; the log line `Talk: end of speech at ... (speech ... ms, block rms ...)` helps to tune them.
2. The recording is sent to the PC as a WAV file in 1 KB chunks on `/stackchan/mic/chunk`. "..." is shown on the face until the reply arrives.
3. The PC node `tools/talk/stackchan_talk.py` turns it into text (OpenAI speech to text), makes a short reply (OpenAI chat, 1-2 sentences) and reads it with VOICEVOX.
4. The reply WAV comes back in chunks on `/stackchan/voice/chunk` and is played with lip sync.

A chunk (`data` of `UInt8MultiArray`) is a 6 byte header (utterance id, chunk index from 0, number of chunks; uint16 little endian each) followed by a piece of the WAV file: 1000 bytes on `/stackchan/mic/chunk` (reliable), 400 bytes on `/stackchan/voice/chunk` (best effort, one UDP packet). Reply chunks can be lost on the way, so StackChan reports its progress on `/stackchan/voice/ack` (`[reply id, first missing chunk, received chunks, number of chunks, bitmap]`; bit i of the bitmap = chunk "first missing + 1 + i" received). The PC node sends a window of `--window` chunks from the first missing one and resends only the missing chunks. (Reliable chunks were tried first: they piled up in the micro-ROS Agent's queue and arrived late.)
`/stackchan/talk/state` is one of `idle`, `listening`, `sending`, `thinking`, `receiving`, `speaking`.
Any WAV (16 kHz / 16 bit / mono, up to 1 MB) sent on `/stackchan/voice/chunk` is played, so other nodes can make StackChan speak too.

#### PC node
You need an [OpenAI API key](https://platform.openai.com/api-keys) (the API is billed separately from ChatGPT subscriptions) and the VOICEVOX engine. No pip packages are needed.

```sh
docker run --rm -p 50021:50021 voicevox/voicevox_engine:cpu-latest
```

```sh
source /opt/ros/jazzy/setup.bash
export OPENAI_API_KEY=sk-...
python3 tools/talk/stackchan_talk.py
```

| Option | Default | |
|---|---|---|
| `--stt-model` | `gpt-4o-mini-transcribe` | speech to text model |
| `--chat-model` | `gpt-5.4-mini` | reply model |
| `--system-prompt` | (Japanese, 1-2 sentences) | character and reply length |
| `--history` | `5` | turns remembered for the next reply |
| `--speaker` | `8` | VOICEVOX style id (8: 春日部つむぎ) |
| `--speed` | `1.0` | VOICEVOX speed |
| `--window` | `16` | chunks sent ahead of StackChan's ack |
| `--chunk-interval` | `0.01` | wait between chunks sent to StackChan [s] |
| `--resend-timeout` | `0.3` | resend a chunk still missing after this long [s] |
| `--save-dir` | (none) | save the recorded WAVs (to check the mic) |

The node also reads any text aloud without OpenAI, and publishes what it heard and replied:

```sh
ros2 topic pub --once /stackchan/talk/say std_msgs/msg/String "{data: こんにちは、スタックチャンです}"
ros2 topic echo /stackchan/talk/heard
ros2 topic echo /stackchan/talk/reply
ros2 topic echo /stackchan/talk/state
```

When the speech is not recognized, StackChan says `unknown` (わかりません); on an API or network error, `error`. The replies use VOICEVOX:春日部つむぎ (see [Voice clip license](#voice-clip-license) for the credit).

## License
The source code is under the [MIT License](LICENSE). The voice clips in `data/voice/` are not: see [Voice clip license](#voice-clip-license).

## File Structure
```
stack-chan_micro-ros_arduino.ino  # main: Wi-Fi, micro-ROS node, executor
config.h.example                  # copy to config.h
partitions.csv                    # flash layout (apps + LittleFS data)
data/voice/                       # voice clips (written with tools/voice/upload_voice.sh)
tools/voice/                      # generate_voice.py (VOICEVOX), upload_voice.sh
tools/talk/                       # stackchan_talk.py (PC side of the conversation)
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
```

## Format
```sh
clang-format -i -style=file *.ino src/*.cpp src/*.h
```
