#include "talk.h"

#include <M5StackChan.h>
#include <std_msgs/msg/int32_multi_array.h>
#include <std_msgs/msg/string.h>
#include <std_msgs/msg/u_int8_multi_array.h>

#include "display_log.h"
#include "face.h"
#include "ros_utils.h"
#include "voice.h"

// Tuning
static const uint32_t MIC_RATE = 16000;             // [Hz] 16 bit mono
static const size_t MIC_BLOCK_SAMPLES = 1600;       // 0.1 s per M5.Mic.record() call
static const uint32_t TOUCH_PERIOD_MS = 50;         // touch sensor read interval
static const uint32_t TOUCH_COOLDOWN_MS = 1000;     // ignore touches right after a conversation
static const uint32_t THINKING_TIMEOUT_MS = 30000;  // give up waiting for the reply
static const uint32_t RECEIVE_TIMEOUT_MS = 5000;    // give up when no chunk arrives
static const uint32_t CHUNK_RETRY_MS = 2000;        // retry an unconfirmed chunk this long
static const size_t MAX_REPLY_BYTES = 1 << 20;      // 1 MB (about 30 s at 16 kHz)
static const size_t WAV_HEADER_BYTES = 44;
static const uint32_t ACK_PERIOD_MS = 100;  // ack also periodically while receiving
// end of speech: stop recording early when the voice has stopped for SILENCE_END_MS
// (RMS of each 0.1 s block, 16 bit full scale = 32768)
static const float SPEECH_RMS = 800.0f;         // a block louder than this is speech
static const float SILENCE_RMS = 400.0f;        // a block quieter than this is silence
static const uint32_t MIN_SPEECH_MS = 300;      // speech needed before the end is detected
static const uint32_t SILENCE_END_MS = 1000;    // silence after speech -> stop
static const uint32_t NO_SPEECH_MS = 4000;      // no speech at all -> cancel (nothing is sent)
static const uint32_t TOUCH_NOISE_MS = 500;     // ignore the start: the touch itself is loud
static const int SPEECH_RUN_BLOCKS = 3;         // speech = this many loud blocks in a row
static const size_t MIC_MARGIN_SAMPLES = 4800;  // analyze 0.3 s behind real time (written)
static const uint8_t MIC_MAGNIFICATION = 8;     // CoreS3 default 2: too quiet, 32: clipped

enum TalkState { IDLE, LISTENING, SENDING, THINKING, RECEIVING, SPEAKING };
static const char *STATE_NAMES[] = {"idle",     "listening", "sending",
                                    "thinking", "receiving", "speaking"};

static TalkState state = IDLE;
static uint32_t state_ms = 0;  // when the state started
static uint8_t speaker_volume = 128;

// recording (WAV file in PSRAM: header + samples)
static uint8_t *rec_buf = nullptr;
static size_t rec_samples = 0;   // samples to record
static size_t rec_queued = 0;    // samples queued to M5.Mic.record()
static size_t rec_len = 0;       // samples in the recording (shorter when stopped early)
static size_t rec_analyzed = 0;  // samples checked for speech / silence
static uint32_t rec_start_ms = 0;
static uint32_t speech_ms = 0;   // total speech so far
static uint32_t silence_ms = 0;  // silence since the last speech block
static int loud_run = 0;         // loud blocks in a row
static float max_rms = 0.0f, min_rms = 1e9f;
static bool touch_prev = false;
static uint32_t last_touch_read_ms = 0;
static uint32_t idle_since_ms = 0;
static int last_yaw = 0, last_pitch = 0;  // [0.1 deg], to detect head motion
static uint32_t last_move_ms = 0;
static const uint32_t MOVE_IGNORE_MS = 1000;  // the servo motion triggers the touch sensor

// sending
static rcl_publisher_t mic_pub;
static std_msgs__msg__UInt8MultiArray mic_msg;
static uint8_t mic_data[TALK_HEADER_BYTES + TALK_CHUNK_BYTES];
static uint16_t utterance_id = 0;
static uint16_t send_index = 0;
static uint16_t send_count = 0;
static uint32_t chunk_start_ms = 0;  // first try of the current chunk
static int send_failures = 0;        // publishes not confirmed (for the log)

// receiving
static rcl_subscription_t voice_sub;
static std_msgs__msg__UInt8MultiArray voice_msg;
static uint8_t voice_data[TALK_HEADER_BYTES + TALK_VOICE_CHUNK_BYTES];
static uint8_t *rx_buf = nullptr;    // WAV being received (PSRAM)
static uint8_t *rx_flags = nullptr;  // 1 per received chunk
static uint16_t rx_id = 0;
static int32_t rx_done_id = -1;  // last reply received completely
static uint16_t rx_done_count = 0;
static uint16_t rx_count = 0;
static uint16_t rx_got = 0;
static uint16_t rx_next = 0;   // first chunk not received yet (all before it are received)
static uint16_t rx_acked = 0;  // rx_got when the last ack was sent
static size_t rx_size = 0;
static uint32_t rx_start_ms = 0;
static uint32_t rx_last_ms = 0;
static uint32_t rx_ack_ms = 0;

// ack (best effort): [reply id, first missing chunk, received chunks, number of chunks, bitmap]
static const uint16_t ACK_EVERY = 4;  // chunks
static rcl_publisher_t ack_pub;
static std_msgs__msg__Int32MultiArray ack_msg;
static int32_t ack_data[5];

static rcl_publisher_t state_pub;
static std_msgs__msg__String state_msg;
static bool ready = false;

static void put_le(uint8_t *p, uint32_t v, int bytes) {
  for (int i = 0; i < bytes; i++) p[i] = (v >> (8 * i)) & 0xFF;
}

static uint16_t get_le16(const uint8_t *p) { return p[0] | (p[1] << 8); }

static void set_state(TalkState s) {
  state = s;
  state_ms = millis();
  if (s == IDLE) idle_since_ms = state_ms;
  face_set_mark(s == LISTENING                                      ? FACE_MARK_LISTENING
                : (s == SENDING || s == THINKING || s == RECEIVING) ? FACE_MARK_THINKING
                                                                    : FACE_MARK_NONE);
  set_string(&state_msg.data, STATE_NAMES[s]);
  publish(&state_pub, &state_msg);
}

static void write_wav_header(uint8_t *h, size_t data_bytes) {
  memcpy(h, "RIFF", 4);
  put_le(h + 4, 36 + data_bytes, 4);
  memcpy(h + 8, "WAVEfmt ", 8);
  put_le(h + 16, 16, 4);            // fmt size
  put_le(h + 20, 1, 2);             // PCM
  put_le(h + 22, 1, 2);             // mono
  put_le(h + 24, MIC_RATE, 4);      // sample rate
  put_le(h + 28, MIC_RATE * 2, 4);  // byte rate
  put_le(h + 32, 2, 2);             // block align
  put_le(h + 34, 16, 2);            // bits
  memcpy(h + 36, "data", 4);
  put_le(h + 40, data_bytes, 4);
}

static void free_rx() {
  free(rx_buf);
  free(rx_flags);
  rx_buf = nullptr;
  rx_flags = nullptr;
  rx_count = 0;
  rx_got = 0;
  rx_next = 0;
  rx_acked = 0;
}

// Tell the PC how far the reply has arrived: it sends the next chunks (window) and resends
// only the missing ones (bitmap of the 32 chunks after the first missing one).
static void send_ack(uint16_t id, uint16_t next, uint16_t got, uint16_t count) {
  uint32_t bits = 0;
  for (int i = 0; i < 32 && rx_flags != nullptr && next + 1 + i < rx_count; i++) {
    if (rx_flags[next + 1 + i]) bits |= 1u << i;
  }
  ack_data[0] = id;
  ack_data[1] = next;
  ack_data[2] = got;
  ack_data[3] = count;
  ack_data[4] = (int32_t)bits;
  publish(&ack_pub, &ack_msg);
  rx_ack_ms = millis();
}

// ---- recording ----

static void start_listening() {
  stop_voice();
  free_rx();
  M5.Speaker.end();  // the mic and the speaker share I2S
  if (!M5.Mic.begin()) {
    display_log("[WARN] Talk: mic init failed");
    M5.Speaker.begin();
    M5.Speaker.setVolume(speaker_volume);
    set_state(IDLE);
    return;
  }
  rec_queued = 0;
  rec_analyzed = 0;
  speech_ms = silence_ms = 0;
  loud_run = 0;
  max_rms = 0.0f;
  min_rms = 1e9f;
  memset(rec_buf + WAV_HEADER_BYTES, 0, rec_samples * 2);  // unwritten blocks read as silence
  rec_start_ms = millis();
  display_log("Talk: listening %u ms", (unsigned)(rec_samples * 1000 / MIC_RATE));
  set_state(LISTENING);
}

static void update_listening() {
  int16_t *samples = (int16_t *)(rec_buf + WAV_HEADER_BYTES);
  // keep the mic queue filled (isRecording() == 2: queue full)
  while (rec_queued < rec_samples && M5.Mic.isRecording() < 2) {
    size_t n = min(MIC_BLOCK_SAMPLES, rec_samples - rec_queued);
    if (!M5.Mic.record(samples + rec_queued, n, MIC_RATE)) break;
    rec_queued += n;
  }
  // speech / silence of the blocks already written (time based: the mic fills them in order)
  size_t written = (size_t)((uint64_t)(millis() - rec_start_ms) * MIC_RATE / 1000);
  written = written > MIC_MARGIN_SAMPLES ? min(written - MIC_MARGIN_SAMPLES, rec_queued) : 0;
  bool stop = false, cancel = false;
  while (rec_analyzed + MIC_BLOCK_SAMPLES <= written && !stop) {
    float sum = 0.0f;
    for (size_t i = 0; i < MIC_BLOCK_SAMPLES; i++) {
      float v = samples[rec_analyzed + i];
      sum += v * v;
    }
    float rms = sqrtf(sum / MIC_BLOCK_SAMPLES);
    max_rms = max(max_rms, rms);
    min_rms = min(min_rms, rms);
    rec_analyzed += MIC_BLOCK_SAMPLES;
    uint32_t block_ms = MIC_BLOCK_SAMPLES * 1000 / MIC_RATE;
    uint32_t at_ms = rec_analyzed * 1000 / MIC_RATE;
    if (at_ms <= TOUCH_NOISE_MS) continue;
    if (rms > SPEECH_RMS) {
      // short noises (1-2 blocks) are not speech
      if (++loud_run == SPEECH_RUN_BLOCKS) speech_ms += block_ms * SPEECH_RUN_BLOCKS;
      if (loud_run > SPEECH_RUN_BLOCKS) speech_ms += block_ms;
      silence_ms = 0;
    } else {
      loud_run = 0;
      if (rms < SILENCE_RMS) silence_ms += block_ms;
    }
    if (speech_ms >= MIN_SPEECH_MS && silence_ms >= SILENCE_END_MS) stop = true;
    if (speech_ms < MIN_SPEECH_MS && at_ms >= NO_SPEECH_MS) stop = cancel = true;
  }
  bool full = rec_queued >= rec_samples && !M5.Mic.isRecording();
  if (!stop && !full) return;
  M5.Mic.end();  // also drops the blocks still queued
  M5.Speaker.begin();
  M5.Speaker.setVolume(speaker_volume);
  rec_len = stop ? rec_analyzed : rec_samples;
  display_log("Talk: %s at %u ms (speech %lu ms, block rms %.0f-%.0f)",
              cancel ? "no speech, canceled"
              : stop ? "end of speech"
                     : "time up",
              (unsigned)(rec_len * 1000 / MIC_RATE), (unsigned long)speech_ms, min_rms, max_rms);
  if (cancel) {
    play_voice("unknown");  // わかりません (if the voice clips are written)
    set_state(IDLE);
    return;
  }
  size_t bytes = WAV_HEADER_BYTES + rec_len * 2;
  write_wav_header(rec_buf, rec_len * 2);
  utterance_id++;
  send_index = 0;
  send_count = (bytes + TALK_CHUNK_BYTES - 1) / TALK_CHUNK_BYTES;
  send_failures = 0;
  chunk_start_ms = millis();
  display_log("Talk: sending #%u (%u KB, %u chunks)", (unsigned)utterance_id,
              (unsigned)(bytes / 1024), (unsigned)send_count);
  set_state(SENDING);
}

// ---- sending (one chunk per loop, reliable: waits for the agent's acknowledgement) ----

static void update_sending() {
  size_t bytes = WAV_HEADER_BYTES + rec_len * 2;
  size_t offset = (size_t)send_index * TALK_CHUNK_BYTES;
  size_t len = min(TALK_CHUNK_BYTES, bytes - offset);
  put_le(mic_data, utterance_id, 2);
  put_le(mic_data + 2, send_index, 2);
  put_le(mic_data + 4, send_count, 2);
  memcpy(mic_data + TALK_HEADER_BYTES, rec_buf + offset, len);
  mic_msg.data.size = TALK_HEADER_BYTES + len;
  // false: not confirmed within the publish timeout (e.g. the reliable stream is full).
  // Try again in the next loop; the PC drops duplicates.
  if (!publish(&mic_pub, &mic_msg)) {
    send_failures++;
    if (millis() - chunk_start_ms < CHUNK_RETRY_MS) return;
    display_log("[WARN] Talk: chunk %u not confirmed", (unsigned)send_index);
  }
  chunk_start_ms = millis();
  if (++send_index < send_count) return;
  uint32_t ms = millis() - state_ms;
  display_log("Talk: sent in %lu ms (%.1f KB/s, %d retries)", (unsigned long)ms,
              ms > 0 ? bytes / 1.024f / ms : 0.0f, send_failures);
  set_state(THINKING);
}

// ---- receiving ----

static void voice_callback(const void *msgin) {
  const std_msgs__msg__UInt8MultiArray *msg = (const std_msgs__msg__UInt8MultiArray *)msgin;
  if (msg->data.size < TALK_HEADER_BYTES) return;
  const uint8_t *d = msg->data.data;
  uint16_t id = get_le16(d), index = get_le16(d + 2), count = get_le16(d + 4);
  size_t len = msg->data.size - TALK_HEADER_BYTES;
  if (count == 0 || index >= count || (size_t)count * TALK_VOICE_CHUNK_BYTES > MAX_REPLY_BYTES ||
      len > TALK_VOICE_CHUNK_BYTES || (index < count - 1 && len != TALK_VOICE_CHUNK_BYTES)) {
    display_log("[WARN] Talk: bad chunk %u/%u (%u B)", (unsigned)index, (unsigned)count,
                (unsigned)len);
    return;
  }
  if (state == LISTENING || state == SENDING) {  // the speaker is off / busy recording
    if (index == 0) display_log("[WARN] Talk: reply #%u ignored while recording", (unsigned)id);
    return;
  }
  if (id == rx_done_id && count == rx_done_count) {  // resent: our last ack was lost
    send_ack(id, count, count, count);
    return;
  }
  if (rx_buf == nullptr || id != rx_id || count != rx_count) {
    // a new reply starts only with its first chunk: drop leftovers of an older one
    if (index != 0) return;
    free_rx();
    rx_buf = (uint8_t *)ps_malloc((size_t)count * TALK_VOICE_CHUNK_BYTES);
    rx_flags = (uint8_t *)calloc(count, 1);
    if (rx_buf == nullptr || rx_flags == nullptr) {
      display_log("[WARN] Talk: no memory for a reply of %u chunks", (unsigned)count);
      free_rx();
      return;
    }
    rx_id = id;
    rx_count = count;
    rx_size = (size_t)count * TALK_VOICE_CHUNK_BYTES;
    rx_start_ms = millis();
    set_state(RECEIVING);
  }
  rx_last_ms = millis();
  if (!rx_flags[index]) {
    rx_flags[index] = 1;
    rx_got++;
    memcpy(rx_buf + (size_t)index * TALK_VOICE_CHUNK_BYTES, d + TALK_HEADER_BYTES, len);
    if (index == count - 1) rx_size = (size_t)index * TALK_VOICE_CHUNK_BYTES + len;
    while (rx_next < rx_count && rx_flags[rx_next]) rx_next++;
  }
  // ack every few chunks, on a gap or a duplicate (the PC is resending), and at the end
  if (rx_got - rx_acked >= ACK_EVERY || index != rx_next - 1 || rx_got == rx_count) {
    rx_acked = rx_got;
    send_ack(rx_id, rx_next, rx_got, rx_count);
  }
  if (rx_got < rx_count) return;

  uint32_t ms = millis() - rx_start_ms;
  display_log("Talk: received #%u (%u KB) in %lu ms (%.1f KB/s)", (unsigned)rx_id,
              (unsigned)(rx_size / 1024), (unsigned long)ms, ms > 0 ? rx_size / 1.024f / ms : 0.0f);
  rx_done_id = rx_id;
  rx_done_count = rx_count;
  uint8_t *wav = rx_buf;
  size_t size = rx_size;
  rx_buf = nullptr;  // play_voice_data() takes it
  free_rx();
  set_state(play_voice_data(wav, size, "reply") ? SPEAKING : IDLE);
}

// ---- public ----

bool talk_busy() { return ready && state != IDLE; }

bool talk_expects_data() { return ready && (state == THINKING || state == RECEIVING); }

void update_talk() {
  if (!ready) return;
  uint32_t now = millis();
  switch (state) {
    case IDLE: {
      if (now - last_touch_read_ms < TOUCH_PERIOD_MS) break;
      last_touch_read_ms = now;
      auto intensities = M5StackChan.TouchSensor.getIntensities();
      bool touched = intensities[0] > 0 || intensities[1] > 0 || intensities[2] > 0;
      bool rising = touched && !touch_prev;
      touch_prev = touched;
      // ignore touches while the head moves and shortly after (false touches from the servos)
      int yaw = M5StackChan.Motion.getCurrentYawAngle();
      int pitch = M5StackChan.Motion.getCurrentPitchAngle();
      if (abs(yaw - last_yaw) > 5 || abs(pitch - last_pitch) > 5) last_move_ms = now;
      last_yaw = yaw;
      last_pitch = pitch;
      if (rising && now - idle_since_ms > TOUCH_COOLDOWN_MS &&
          now - last_move_ms > MOVE_IGNORE_MS) {
        start_listening();
      }
      break;
    }
    case LISTENING:
      update_listening();
      break;
    case SENDING:
      update_sending();
      break;
    case THINKING:
      if (voice_is_playing()) {  // e.g. the PC played a clip ("unknown") instead of a reply
        set_state(SPEAKING);
      } else if (now - state_ms > THINKING_TIMEOUT_MS) {
        display_log("[WARN] Talk: no reply in %lu s", (unsigned long)(THINKING_TIMEOUT_MS / 1000));
        set_state(IDLE);
      }
      break;
    case RECEIVING:
      if (now - rx_ack_ms > ACK_PERIOD_MS) send_ack(rx_id, rx_next, rx_got, rx_count);
      if (now - rx_last_ms > RECEIVE_TIMEOUT_MS) {
        display_log("[WARN] Talk: reply #%u incomplete (%u / %u chunks)", (unsigned)rx_id,
                    (unsigned)rx_got, (unsigned)rx_count);
        free_rx();
        set_state(IDLE);
      }
      break;
    case SPEAKING:
      if (!voice_is_playing()) set_state(IDLE);
      break;
  }
}

void setup_talk(rcl_node_t *node, rclc_executor_t *executor, uint32_t record_ms, uint8_t volume) {
  speaker_volume = volume;
  M5.Speaker.setVolume(volume);
  rec_samples = (size_t)record_ms * MIC_RATE / 1000;
  auto mic_cfg = M5.Mic.config();
  mic_cfg.magnification = MIC_MAGNIFICATION;
  M5.Mic.config(mic_cfg);
  rec_buf = (uint8_t *)ps_malloc(WAV_HEADER_BYTES + rec_samples * 2);
  if (rec_buf == nullptr) {
    display_log("[ERROR] Talk: no memory for %lu ms of recording", (unsigned long)record_ms);
    return;
  }

  // reliable: a lost chunk breaks the WAV. A chunk (1 KB) fits in the reliable stream (~2 KB).
  rcl_ret_t ret = rclc_publisher_init_default(
      &mic_pub, node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8MultiArray),
      "stackchan/mic/chunk");
  if (!check(ret, "Talk mic publisher")) return;
  mic_msg.layout.dim.data = nullptr;
  mic_msg.layout.dim.size = 0;
  mic_msg.layout.dim.capacity = 0;
  mic_msg.layout.data_offset = 0;
  mic_msg.data.data = mic_data;
  mic_msg.data.size = 0;
  mic_msg.data.capacity = sizeof(mic_data);

  ret = rclc_publisher_init_default(
      &state_pub, node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "stackchan/talk/state");
  if (!check(ret, "Talk state publisher")) return;

  // best effort: small and frequent, must not block the reception
  ret = rclc_publisher_init_best_effort(&ack_pub, node,
                                        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray),
                                        "stackchan/voice/ack");
  if (!check(ret, "Talk ack publisher")) return;
  ack_msg.layout.dim.data = nullptr;
  ack_msg.layout.dim.size = 0;
  ack_msg.layout.dim.capacity = 0;
  ack_msg.data.data = ack_data;
  ack_msg.data.size = 5;
  ack_msg.data.capacity = 5;

  // best effort: one chunk per UDP packet, no queue in the agent; lost chunks are resent by the
  // PC (selective, from voice/ack)
  ret = rclc_subscription_init_best_effort(
      &voice_sub, node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8MultiArray),
      "stackchan/voice/chunk");
  if (!check(ret, "Talk voice subscriber")) return;
  voice_msg.layout.dim.data = nullptr;
  voice_msg.layout.dim.size = 0;
  voice_msg.layout.dim.capacity = 0;
  voice_msg.data.data = voice_data;
  voice_msg.data.size = 0;
  voice_msg.data.capacity = sizeof(voice_data);
  ret = rclc_executor_add_subscription(executor, &voice_sub, &voice_msg, &voice_callback,
                                       ON_NEW_DATA);
  if (!check(ret, "Talk executor")) return;

  ready = true;
  set_state(IDLE);
  display_log("Talk: ready (touch the head to talk, %lu ms)", (unsigned long)record_ms);
}
