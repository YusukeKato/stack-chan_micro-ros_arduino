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

// Set the mouth open level 0.0-1.0 from the device (same as /stackchan/face/mouth).
// The mouth closes when no level is set for 300 ms. Used for lip sync of voice clips.
void face_set_mouth(float level);

// Small mark drawn over the face to show what the robot is doing (used by the conversation).
enum FaceMark {
  FACE_MARK_NONE,
  FACE_MARK_LISTENING,  // red dot at the upper left (recording)
  FACE_MARK_THINKING,   // animated "..." at the upper right (waiting for the reply)
};
void face_set_mark(FaceMark mark);

#endif  // STACKCHAN_FACE_H
