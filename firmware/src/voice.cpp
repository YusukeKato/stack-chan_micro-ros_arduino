#include "voice.h"

#include <LittleFS.h>
#include <M5StackChan.h>
#include <std_msgs/msg/string.h>

#include "display_log.h"
#include "face.h"
#include "ros_utils.h"

static const int VOICE_CHANNEL = 1;            // speaker virtual channel (tone uses another one)
static const size_t MAX_NAME = 32;             // clip name length
static const size_t MAX_CLIP_BYTES = 1 << 20;  // 1 MB (about 30 s at 16 kHz / 16 bit / mono)
static const uint32_t MOUTH_WINDOW_MS = 40;    // lip sync: RMS window
static const float MOUTH_FULL_RMS = 6000.0f;   // lip sync: RMS for a fully open mouth

static bool fs_ok = false;
static uint8_t *clip = nullptr;  // WAV file in PSRAM, kept while playing
static size_t clip_size = 0;

// for lip sync
static const int16_t *pcm = nullptr;  // 16 bit mono samples in clip
static size_t pcm_count = 0;
static uint32_t pcm_rate = 0;
static uint32_t play_start_ms = 0;
static bool lip_sync = false;

static rcl_subscription_t play_sub;
static std_msgs__msg__String play_msg;
static char play_data[MAX_NAME + 1];

static uint32_t read_le(const uint8_t *p, int bytes) {
  uint32_t v = 0;
  for (int i = bytes - 1; i >= 0; i--) v = (v << 8) | p[i];
  return v;
}

// Find the 16 bit mono PCM data of a WAV for lip sync. Other formats play without lip sync.
static void find_pcm() {
  pcm = nullptr;
  pcm_count = 0;
  if (clip_size < 12 || memcmp(clip, "RIFF", 4) != 0 || memcmp(clip + 8, "WAVE", 4) != 0) return;
  uint16_t channels = 0, bits = 0;
  size_t pos = 12;
  while (pos + 8 <= clip_size) {
    const uint8_t *chunk = clip + pos;
    uint32_t size = read_le(chunk + 4, 4);
    if (memcmp(chunk, "fmt ", 4) == 0 && size >= 16 && pos + 8 + 16 <= clip_size) {
      channels = read_le(chunk + 10, 2);
      pcm_rate = read_le(chunk + 12, 4);
      bits = read_le(chunk + 22, 2);
    } else if (memcmp(chunk, "data", 4) == 0) {
      if (channels == 1 && bits == 16 && pcm_rate > 0) {
        size_t bytes = min((size_t)size, clip_size - pos - 8);
        pcm = (const int16_t *)(chunk + 8);
        pcm_count = bytes / 2;
      }
      return;
    }
    pos += 8 + size + (size & 1);
  }
}

// Free the clip buffer (stops it first if it is still playing).
static void release_clip() {
  if (clip == nullptr) return;
  if (M5.Speaker.isPlaying(VOICE_CHANNEL)) {
    M5.Speaker.stop(VOICE_CHANNEL);
    delay(20);  // the speaker task may still be reading the current block of the buffer
  }
  free(clip);
  clip = nullptr;
  clip_size = 0;
  pcm = nullptr;
  lip_sync = false;
}

static bool valid_name(const char *name) {
  size_t len = strlen(name);
  if (len == 0 || len > MAX_NAME) return false;
  for (size_t i = 0; i < len; i++) {
    char c = name[i];
    if (!(isalnum((unsigned char)c) || c == '_' || c == '-')) return false;
  }
  return true;
}

bool init_voice(uint8_t volume) {
  M5.Speaker.setVolume(volume);
  // label "spiffs": the data partition in partitions.csv (formatted as LittleFS)
  fs_ok = LittleFS.begin(false, "/littlefs", 5, "spiffs");
  if (!fs_ok) {
    display_log("[WARN] Voice: no LittleFS data (write it with firmware/tools/upload_voice.sh)");
    return false;
  }
  int count = 0;
  File dir = LittleFS.open("/voice");
  if (dir && dir.isDirectory()) {
    for (File f = dir.openNextFile(); f; f = dir.openNextFile()) count++;
  }
  display_log("Voice: %d clips, %u / %u KB used", count, (unsigned)(LittleFS.usedBytes() / 1024),
              (unsigned)(LittleFS.totalBytes() / 1024));
  return true;
}

bool play_voice(const char *name) {
  if (!fs_ok) return false;
  if (!valid_name(name)) {
    display_log("[WARN] Voice: invalid name '%s' (a-z, 0-9, _ and - only)", name);
    return false;
  }
  char path[MAX_NAME + 16];
  snprintf(path, sizeof(path), "/voice/%s.wav", name);
  File f = LittleFS.open(path, "r");
  if (!f) {
    display_log("[WARN] Voice: %s not found", path);
    return false;
  }
  size_t size = f.size();
  if (size == 0 || size > MAX_CLIP_BYTES) {
    display_log("[WARN] Voice: %s size %u B is out of range", path, (unsigned)size);
    return false;
  }
  uint8_t *data = (uint8_t *)ps_malloc(size);
  if (data == nullptr) {
    display_log("[WARN] Voice: no memory for %s (%u B)", path, (unsigned)size);
    return false;
  }
  size_t read = f.read(data, size);
  f.close();
  return play_voice_data(data, read, name);
}

bool play_voice_data(uint8_t *data, size_t size, const char *label) {
  release_clip();
  clip = data;
  clip_size = size;
  find_pcm();
  if (!M5.Speaker.playWav(clip, clip_size, 1, VOICE_CHANNEL, true)) {
    display_log("[WARN] Voice: cannot play %s (not a supported WAV?)", label);
    release_clip();
    return false;
  }
  play_start_ms = millis();
  lip_sync = pcm != nullptr;
  display_log("Voice: %s", label);
  return true;
}

bool voice_is_playing() { return clip != nullptr; }

void stop_voice() { release_clip(); }

void update_voice() {
  if (clip == nullptr) return;
  if (!M5.Speaker.isPlaying(VOICE_CHANNEL)) {
    release_clip();  // done: free the buffer
    return;
  }
  if (!lip_sync) return;
  // RMS of the samples being played now -> mouth open level
  size_t center = (size_t)((uint64_t)(millis() - play_start_ms) * pcm_rate / 1000);
  size_t half = pcm_rate * MOUTH_WINDOW_MS / 2000;
  if (center >= pcm_count) return;
  size_t begin = center > half ? center - half : 0;
  size_t end = min(center + half, pcm_count);
  float sum = 0.0f;
  for (size_t i = begin; i < end; i++) sum += (float)pcm[i] * pcm[i];
  float rms = end > begin ? sqrtf(sum / (end - begin)) : 0.0f;
  face_set_mouth(min(rms / MOUTH_FULL_RMS, 1.0f));
}

static void play_callback(const void *msgin) {
  const std_msgs__msg__String *msg = (const std_msgs__msg__String *)msgin;
  char name[MAX_NAME + 1];
  size_t len = min(msg->data.size, MAX_NAME);
  memcpy(name, msg->data.data, len);
  name[len] = '\0';
  play_voice(name);
}

void setup_voice(rcl_node_t *node, rclc_executor_t *executor) {
  rcl_ret_t ret = rclc_subscription_init_default(
      &play_sub, node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "stackchan/voice/play");
  if (!check(ret, "Voice subscriber")) return;
  play_msg.data.data = play_data;
  play_msg.data.size = 0;
  play_msg.data.capacity = sizeof(play_data);
  ret = rclc_executor_add_subscription(executor, &play_sub, &play_msg, &play_callback, ON_NEW_DATA);
  if (!check(ret, "Voice executor")) return;
  display_log("Voice: ready");
}
