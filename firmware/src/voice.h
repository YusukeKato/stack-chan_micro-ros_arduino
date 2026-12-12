#ifndef STACKCHAN_VOICE_H
#define STACKCHAN_VOICE_H

#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>

// Voice clips (WAV) stored in LittleFS under /voice/<name>.wav (see data/voice/).
//   /stackchan/voice/play (std_msgs/String): clip name without .wav, e.g. "red"
// A clip is read from the flash into PSRAM when it is played (one clip at a time;
// a new clip stops the current one).

// Mount LittleFS. Call once after M5StackChan.begin(), before play_voice().
// volume: speaker volume (0-255). Returns false if no voice data is written.
bool init_voice(uint8_t volume);

// Play /voice/<name>.wav (non-blocking). Returns false if not found.
bool play_voice(const char *name);

// Play a WAV that is already in memory (non-blocking), e.g. a reply received from the PC.
// Takes ownership of data (allocated with malloc / ps_malloc; freed when done or on failure).
// label is only for the log. Works without LittleFS. Returns false if it cannot be played.
bool play_voice_data(uint8_t *data, size_t size, const char *label);

// True while a clip is playing.
bool voice_is_playing();

// Stop the current clip (if any).
void stop_voice();

// Add the play subscriber to the executor (1 handle).
void setup_voice(rcl_node_t *node, rclc_executor_t *executor);

// Call every loop(): sends the mouth level to the face while a clip is playing.
void update_voice();

#endif  // STACKCHAN_VOICE_H
