#ifndef STACKCHAN_TALK_H
#define STACKCHAN_TALK_H

#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>

// Conversation: record the voice when the head is touched and exchange WAV files with the PC.
//   /stackchan/mic/chunk   (std_msgs/UInt8MultiArray, publish)  : recorded WAV, split
//   /stackchan/voice/chunk (std_msgs/UInt8MultiArray, subscribe): WAV to play, split
//   /stackchan/voice/ack   (std_msgs/Int32MultiArray, publish)  : reception progress
//                            [reply id, first missing chunk, received chunks, number of chunks]
//   /stackchan/talk/state  (std_msgs/String, publish)           : idle, listening, sending,
//                                                                 thinking, receiving, speaking
// A chunk is a 6 byte header + up to TALK_CHUNK_BYTES of the WAV file. Header (little endian,
// uint16 each): utterance id, chunk index (0-based), number of chunks.
// The PC side is tools/talk/stackchan_talk.py (speech recognition, reply, VOICEVOX).

static const size_t TALK_HEADER_BYTES = 6;
static const size_t TALK_CHUNK_BYTES = 1000;

// Create the publishers and the subscriber (1 executor handle). Uses the speaker and the mic
// (they share I2S: the speaker is stopped while recording).
// record_ms: recording length after a touch. volume: speaker volume (0-255).
void setup_talk(rcl_node_t *node, rclc_executor_t *executor, uint32_t record_ms, uint8_t volume);

// Call every loop(): touch detection, recording, sending, timeouts and the face mark.
void update_talk();

// True from the touch until the reply is played. The camera pauses then: its frames share the
// reliable output stream (about 2 KB) with the mic chunks and would fill it.
bool talk_busy();

// True while a reply is expected or arriving: spin the executor more often then.
bool talk_expects_data();

#endif  // STACKCHAN_TALK_H
