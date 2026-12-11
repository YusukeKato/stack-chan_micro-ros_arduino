#include <Arduino.h>
#include <M5StackChan.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>

#include "config.h"  // include only here: it defines variables
#include "src/battery.h"
#include "src/camera.h"
#include "src/display_log.h"
#include "src/face.h"
#include "src/imu.h"
#include "src/motor.h"
#include "src/ros_utils.h"
#include "src/speaker.h"
#include "src/talk.h"
#include "src/touch.h"
#include "src/voice.h"
#include "src/wifi_transport.h"

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

unsigned int num_handles = 0;

void setup() {
  // serial setup
  Serial.begin(115200);
  delay(2000);
  Serial.println("\n--- StackChan Booting ---");

  // init stack-chan
  M5StackChan.begin();
  display_log_init(ENABLE_DISPLAY_LOG);
  display_log("StackChan micro-ROS booting");
  M5StackChan.Motion.goHome();
  if (ENABLE_VOICE && init_voice(SPEAKER_VOLUME)) play_voice("boot");
  delay(1000);

  if (ENABLE_CAMERA) init_camera_hardware();  // logs the result

  display_log("Wi-Fi: connecting to %s", ssid);
  set_wifi_transport(ssid, password, agent_ip_address, agent_port);
  display_log("Wi-Fi: connected, IP %s", WiFi.localIP().toString().c_str());
  delay(2000);

  display_log("Agent: waiting %s:%u", agent_ip_address, (unsigned)agent_port);
  while (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) {
    M5StackChan.update();
    delay(100);
  }
  display_log("Agent: connected");

  // init micro-ROS core
  allocator = rcl_get_default_allocator();
  rclc_support_init(&support, 0, NULL, &allocator);
  rmw_uros_sync_session(1000);  // time sync
  rclc_node_init_default(&node, "stackchan_node", "", &support);

  // micro_ros_arduino allows only 5 subscriptions: the conversation takes the one of the tone
  bool enable_speaker = ENABLE_SPEAKER && !ENABLE_TALK;
  if (ENABLE_SPEAKER && ENABLE_TALK) display_log("[WARN] Speaker: tone is off (ENABLE_TALK)");

  // executor only handles subscriptions; publishers are driven by update_*() in loop()
  // (rcl timers are not used: micro-ROS has only 4 guard conditions, one per timer)
  if (ENABLE_MOTOR) num_handles += 1;    // joint_commands
  if (enable_speaker) num_handles += 1;  // tone
  if (ENABLE_FACE) num_handles += 2;     // face expression, mouth
  if (ENABLE_VOICE) num_handles += 1;    // voice play
  if (ENABLE_TALK) num_handles += 1;     // voice chunk
  if (num_handles > 0) {
    rcl_ret_t ret = rclc_executor_init(&executor, &support.context, num_handles, &allocator);
    if (!check(ret, "Executor init")) num_handles = 0;
  }

  if (ENABLE_MOTOR) setup_motor(&node, &executor);
  if (ENABLE_CAMERA) setup_camera(&node);
  if (ENABLE_BATTERY) setup_battery(&node);
  if (ENABLE_TOUCH) setup_touch(&node);
  if (ENABLE_IMU) setup_imu(&node);
  if (enable_speaker) setup_speaker(&node, &executor, SPEAKER_VOLUME);
  if (ENABLE_VOICE) setup_voice(&node, &executor);
  if (ENABLE_TALK) setup_talk(&node, &executor, TALK_RECORD_MS, SPEAKER_VOLUME);

  display_log("ROS 2 ready! (node: stackchan_node)");

  // last: the face takes over the screen from the logs
  if (ENABLE_FACE) setup_face(&node, &executor);
  if (ENABLE_VOICE) play_voice("ready");
}

void loop() {
  M5StackChan.update();
  if (num_handles > 0) {
    // timeout 0: with any non-zero timeout, the micro-XRCE session loop ran until the next
    // second boundary (about 1 s per call), so every topic dropped to 1 Hz
    // while a reply is arriving, read more often: one spin reads at most one UDP packet
    int spins = (ENABLE_TALK && talk_expects_data()) ? 8 : 1;
    for (int i = 0; i < spins; i++) {
      rcl_ret_t ret = rclc_executor_spin_some(&executor, 0);
      if (ret != RCL_RET_OK && ret != RCL_RET_TIMEOUT) {
        static uint32_t last_error_ms = 0;
        if (every_ms(&last_error_ms, 1000))
          display_log("[ERROR] Executor spin failed: %d", (int)ret);
        break;
      }
    }
  }
  delay(1);
  if (ENABLE_MOTOR) update_motor();
  if (ENABLE_CAMERA && !(ENABLE_TALK && talk_busy())) update_camera();
  if (ENABLE_BATTERY) update_battery();
  if (ENABLE_TOUCH) update_touch();
  if (ENABLE_IMU) update_imu();
  if (ENABLE_TALK) update_talk();
  if (ENABLE_VOICE || ENABLE_TALK) update_voice();  // before update_face(): sets the mouth level
  if (ENABLE_FACE) update_face();
}
