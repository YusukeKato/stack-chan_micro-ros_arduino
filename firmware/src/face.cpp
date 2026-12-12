#include "face.h"

#include <Arduino.h>
#include <M5StackChan.h>
#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/string.h>

#include "display_log.h"
#include "ros_utils.h"

enum Expression { NEUTRAL, HAPPY, SAD, ANGRY, SURPRISED, SLEEPY, EXPRESSION_COUNT };
static const char *EXPRESSION_NAMES[EXPRESSION_COUNT] = {"neutral", "happy",     "sad",
                                                         "angry",   "surprised", "sleepy"};

static const uint16_t BG_COLOR = TFT_BLACK;
static const uint16_t FG_COLOR = TFT_WHITE;

static const uint32_t FRAME_MS = 33;        // redraw at most ~30 fps
static const uint32_t BLINK_MS = 150;       // eyes closed during a blink
static const uint32_t BLINK_MIN_MS = 2000;  // blink interval (random)
static const uint32_t BLINK_MAX_MS = 6000;
static const uint32_t MOUTH_TIMEOUT_MS = 300;  // close the mouth when no level arrives
static const int MOUTH_STEPS = 20;             // mouth level resolution (redraw only on change)
// angry: the mouth follows the level at once and opens fully.
// other expressions: smaller (MOUTH_SOFT_RY) and slower (at most MOUTH_SOFT_STEP per frame)
static const int MOUTH_SOFT_RY = 16;   // max extra height [px] (angry: 26)
static const int MOUTH_SOFT_STEP = 2;  // level change per frame (~0.3 s to open fully)

// layout (320x240)
static const int EYE_Y = 100;
static const int EYE_DX = 70;  // from the center
static const int EYE_R = 18;
static const int BROW_Y = 66;
static const int MOUTH_Y = 172;
static const int MOUTH_W = 80;

static M5Canvas canvas(&M5.Display);
static bool canvas_ok = false;

static rcl_subscription_t expression_sub;
static rcl_subscription_t mouth_sub;
static std_msgs__msg__String expression_msg;
static char expression_data[32];
static std_msgs__msg__Float32 mouth_msg;

static Expression expression = NEUTRAL;
static int mouth_level = 0;   // 0..MOUTH_STEPS, drawn
static int mouth_target = 0;  // 0..MOUTH_STEPS, received
static uint32_t last_mouth_ms = 0;
static bool blinking = false;
static uint32_t next_blink_ms = 0;
static uint32_t blink_end_ms = 0;
static bool dirty = true;
static uint32_t last_draw_ms = 0;
static FaceMark mark = FACE_MARK_NONE;
static int mark_phase = 0;  // animation step of the mark
static uint32_t next_mark_ms = 0;

static const uint32_t MARK_STEP_MS = 400;        // mark animation step
static const uint16_t LISTENING_COLOR = 0xF8A0;  // red

// ---- drawing ----

static void draw_eye(int x, int sign) {  // sign: -1 left, +1 right (mirrored)
  if (blinking) {
    canvas.fillRect(x - EYE_R, EYE_Y - 2, EYE_R * 2, 2.5f, FG_COLOR);
    return;
  }
  int outer = x + sign * (EYE_R + 4);  // outer edge (away from the center)
  int inner = x - sign * (EYE_R + 4);
  switch (expression) {
    case HAPPY:  // upward arc "^"
      canvas.fillArc(x, EYE_Y + 8, EYE_R + 4, EYE_R - 3, 200, 340, FG_COLOR);
      break;
    case SURPRISED:  // big round eyes
      canvas.fillCircle(x, EYE_Y, EYE_R + 6, FG_COLOR);
      break;
    case ANGRY:  // glaring: cut the top along a line that slopes down to the inner side
      canvas.fillCircle(x, EYE_Y, EYE_R + 2, FG_COLOR);
      canvas.fillTriangle(outer, EYE_Y - EYE_R - 6, inner, EYE_Y - EYE_R - 6, inner, EYE_Y + 2,
                          BG_COLOR);
      canvas.fillTriangle(outer, EYE_Y - EYE_R - 6, inner, EYE_Y + 2, outer, EYE_Y - EYE_R + 4,
                          BG_COLOR);
      break;
    case SLEEPY:  // closed, relaxed: downward arc (not a half-closed eye, which looks sad)
      canvas.fillArc(x, EYE_Y - 12, EYE_R + 2, EYE_R - 2, 25, 155, FG_COLOR);
      break;
    default:
      canvas.fillCircle(x, EYE_Y, EYE_R, FG_COLOR);
      break;
  }
}

static void draw_brow(int x, int sign) {  // sign: -1 left, +1 right (mirrored)
  int outer = x + sign * 24;              // outer end (away from the center)
  int inner = x - sign * 24;
  // drawWideLine takes a radius: 2.5 = 5 px wide
  switch (expression) {
    case SAD:  // inner ends up
      canvas.drawWideLine(outer, BROW_Y + 6, inner, BROW_Y - 6, 2.5f, FG_COLOR);
      break;
    case ANGRY:  // inner ends down, steep
      canvas.drawWideLine(outer, BROW_Y - 12, inner + sign * 6, BROW_Y + 14, 3.0f, FG_COLOR);
      break;
    case NEUTRAL:  // short, gently arched
      canvas.fillArc(x, BROW_Y + 10, 16, 12, 235, 305, FG_COLOR);
      break;
    case HAPPY:  // short straight line, high and thin: keeps a clear gap from the "^" eyes
      canvas.drawWideLine(x - 11, BROW_Y - 8, x + 11, BROW_Y - 8, 2.0f, FG_COLOR);
      break;
    case SLEEPY:  // flat and a little lowered: relaxed, drowsy
      canvas.drawWideLine(x - 9, BROW_Y + 4, x + 9, BROW_Y + 4, 2.0f, FG_COLOR);
      break;
    case SURPRISED:  // short, raised high
      canvas.fillArc(x, BROW_Y - 2, 16, 12, 230, 310, FG_COLOR);
      break;
    default:
      break;  // no brows
  }
}

static void draw_mouth(int cx) {
  if (mouth_level > 0) {  // talking: open ellipse
    bool soft = expression != ANGRY;
    int ry = 4 + (soft ? MOUTH_SOFT_RY : 26) * mouth_level / MOUTH_STEPS;
    canvas.fillEllipse(cx, MOUTH_Y, soft ? MOUTH_W / 2 - 16 : MOUTH_W / 2 - 10, ry, FG_COLOR);
    return;
  }
  switch (expression) {
    case HAPPY:  // smile (lower arc)
      canvas.fillArc(cx, MOUTH_Y - 20, 34, 28, 30, 150, FG_COLOR);
      break;
    case SAD:  // frown (upper arc)
      canvas.fillArc(cx, MOUTH_Y + 22, 34, 28, 210, 330, FG_COLOR);
      break;
    case ANGRY:  // jagged zigzag line
      for (int i = 0; i < 6; i++) {
        int x0 = cx - 30 + i * 10;
        int y0 = MOUTH_Y + (i % 2 ? -6 : 6);
        canvas.drawWideLine(x0, y0, x0 + 10, MOUTH_Y + (i % 2 ? 6 : -6), 2.5f, FG_COLOR);
      }
      break;
    case SLEEPY:  // small yawn
      canvas.fillEllipse(cx, MOUTH_Y, 9, 12, FG_COLOR);
      break;
    case SURPRISED:  // small "o"
      canvas.fillEllipse(cx, MOUTH_Y - 4, 8, 10, FG_COLOR);
      break;
    default:
      canvas.fillRect(cx - MOUTH_W / 2, MOUTH_Y - 3, MOUTH_W, 6, FG_COLOR);
      break;
  }
}

static void draw_mark(int cx) {
  if (mark == FACE_MARK_LISTENING) {  // red dot, blinking slowly
    if (mark_phase % 2 == 0) canvas.fillCircle(24, 24, 10, LISTENING_COLOR);
    canvas.drawCircle(24, 24, 14, LISTENING_COLOR);
  } else if (mark == FACE_MARK_THINKING) {  // "." ".." "..." at the upper right
    int dots = mark_phase % 3 + 1;
    for (int i = 0; i < dots; i++) canvas.fillCircle(cx + 100 + i * 18, 28, 5, FG_COLOR);
  }
}

static void draw_face() {
  int cx = canvas.width() / 2;
  canvas.fillScreen(BG_COLOR);
  draw_brow(cx - EYE_DX, -1);
  draw_brow(cx + EYE_DX, +1);
  draw_eye(cx - EYE_DX, -1);
  draw_eye(cx + EYE_DX, +1);
  draw_mouth(cx);
  if (expression == SLEEPY) {  // "z Z" at the upper right
    canvas.setTextColor(FG_COLOR);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font4);
    canvas.drawString("z", cx + 100, 52);
    canvas.setTextSize(2);
    canvas.drawString("Z", cx + 130, 28);
    canvas.setTextSize(1);
  } else if (expression == SURPRISED) {  // "!" at the upper right
    canvas.setTextColor(FG_COLOR);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font4);
    canvas.setTextSize(2);
    canvas.drawString("!", cx + 128, 36);
    canvas.setTextSize(1);
  }
  draw_mark(cx);
  canvas.pushSprite(0, 0);
}

// ---- subscriptions ----

static void expression_callback(const void *msgin) {
  const std_msgs__msg__String *msg = (const std_msgs__msg__String *)msgin;
  for (int i = 0; i < EXPRESSION_COUNT; i++) {
    if (msg->data.size == strlen(EXPRESSION_NAMES[i]) &&
        strncmp(msg->data.data, EXPRESSION_NAMES[i], msg->data.size) == 0) {
      if (expression != (Expression)i) {
        expression = (Expression)i;
        dirty = true;
      }
      display_log("Face: %s", EXPRESSION_NAMES[i]);
      return;
    }
  }
  display_log("[WARN] Face: unknown expression '%.*s'", (int)msg->data.size, msg->data.data);
}

static void mouth_callback(const void *msgin) {
  const std_msgs__msg__Float32 *msg = (const std_msgs__msg__Float32 *)msgin;
  face_set_mouth(msg->data);
}

// ---- public ----

void face_set_mouth(float level_in) {
  float v = constrain(level_in, 0.0f, 1.0f);
  int level = (int)lroundf(v * MOUTH_STEPS);
  if (level <= 1) level = 0;  // below ~0.05: closed
  last_mouth_ms = millis();
  mouth_target = level;  // update_face() moves mouth_level toward it
}

void face_set_mark(FaceMark new_mark) {
  if (mark == new_mark) return;
  mark = new_mark;
  mark_phase = 0;
  next_mark_ms = millis() + MARK_STEP_MS;
  dirty = true;
}

void update_face() {
  if (!canvas_ok) return;
  uint32_t now = millis();

  bool can_blink = expression != HAPPY && expression != SLEEPY && expression != SURPRISED;
  if (blinking && now >= blink_end_ms) {
    blinking = false;
    dirty = true;
  } else if (!blinking && can_blink && now >= next_blink_ms) {
    blinking = true;
    blink_end_ms = now + BLINK_MS;
    next_blink_ms = now + random(BLINK_MIN_MS, BLINK_MAX_MS);
    dirty = true;
  }

  if (mark != FACE_MARK_NONE && now >= next_mark_ms) {
    mark_phase++;
    next_mark_ms = now + MARK_STEP_MS;
    dirty = true;
  }

  if (mouth_target > 0 && now - last_mouth_ms > MOUTH_TIMEOUT_MS) mouth_target = 0;
  if (mouth_level != mouth_target) dirty = true;

  if (!dirty || now - last_draw_ms < FRAME_MS) return;
  last_draw_ms = now;
  if (expression == ANGRY) {
    mouth_level = mouth_target;
  } else {  // limited per frame: smaller, slower movement
    mouth_level += constrain(mouth_target - mouth_level, -MOUTH_SOFT_STEP, MOUTH_SOFT_STEP);
  }
  dirty = false;
  uint32_t start = micros();
  draw_face();
  static bool logged = false;
  if (!logged) {
    logged = true;
    display_log("Face: first frame drawn in %lu us", (unsigned long)(micros() - start));
  }
}

void setup_face(rcl_node_t *node, rclc_executor_t *executor) {
  rcl_ret_t ret = rclc_subscription_init_default(&expression_sub, node,
                                                 ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
                                                 "stackchan/face/expression");
  if (check(ret, "Face expression subscriber")) {
    expression_msg.data.data = expression_data;
    expression_msg.data.size = 0;
    expression_msg.data.capacity = sizeof(expression_data);
    ret = rclc_executor_add_subscription(executor, &expression_sub, &expression_msg,
                                         &expression_callback, ON_NEW_DATA);
    check(ret, "Face expression executor");
  }

  // best effort: sent at a high rate for lip sync, a lost sample does not matter
  ret = rclc_subscription_init_best_effort(&mouth_sub, node,
                                           ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
                                           "stackchan/face/mouth");
  if (check(ret, "Face mouth subscriber")) {
    ret = rclc_executor_add_subscription(executor, &mouth_sub, &mouth_msg, &mouth_callback,
                                         ON_NEW_DATA);
    check(ret, "Face mouth executor");
  }

  // full-screen canvas in PSRAM (double buffer: no flicker)
  canvas.setPsram(true);
  canvas.setColorDepth(16);
  canvas_ok = canvas.createSprite(M5.Display.width(), M5.Display.height()) != nullptr;
  if (!canvas_ok) {
    display_log("[WARN] Face: canvas allocation failed, keep showing logs");
    return;
  }
  display_log("Face: ready (screen switches to the face)");
  display_log_screen_off();  // logs go to Serial only from here
  randomSeed(esp_random());
  next_blink_ms = millis() + BLINK_MIN_MS;
  dirty = true;
  update_face();
}
