#ifndef STACKCHAN_FACE_H
#define STACKCHAN_FACE_H

#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>

// Simple face drawn with M5GFX only.
//   /stackchan/face/expression (std_msgs/String) : neutral, happy, sad, angry, surprised, sleepy
//   /stackchan/face/mouth      (std_msgs/Float32): mouth open level 0.0-1.0 (lip sync)
// Uses 2 executor handles. Call after the ROS 2 setup is done: it takes over the screen
// (logs keep going to Serial).
void setup_face(rcl_node_t *node, rclc_executor_t *executor);

// Call every loop(): blinks, closes the mouth when no level arrives, redraws when changed.
void update_face();

#endif  // STACKCHAN_FACE_H
