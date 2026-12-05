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
static int mouth_level = 0;  // 0..MOUTH_STEPS
static uint32_t last_mouth_ms = 0;
static bool blinking = false;
static uint32_t next_blink_ms = 0;
static uint32_t blink_end_ms = 0;
static bool dirty = true;
static uint32_t last_draw_ms = 0;

// ---- drawing ----

static void draw_eye(int x) {
  if (blinking) {
    canvas.fillRect(x - EYE_R, EYE_Y - 2, EYE_R * 2, 2.5f, FG_COLOR);
    return;
  }
  switch (expression) {
    case HAPPY:  // upward arc "^"
      canvas.fillArc(x, EYE_Y + 8, EYE_R + 4, EYE_R - 3, 200, 340, FG_COLOR);
      break;
    case SURPRISED:
      canvas.fillCircle(x, EYE_Y, EYE_R + 6, FG_COLOR);
      break;
    case SLEEPY:  // lower half: half-closed
      canvas.fillArc(x, EYE_Y, EYE_R, 0, 0, 180, FG_COLOR);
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
    case ANGRY:  // inner ends down
      canvas.drawWideLine(outer, BROW_Y - 8, inner, BROW_Y + 6, 2.5f, FG_COLOR);
      break;
    case SURPRISED:  // raised
      canvas.drawWideLine(outer, BROW_Y - 14, inner, BROW_Y - 14, 2.5f, FG_COLOR);
      break;
    default:
      break;  // no brows
  }
}

static void draw_mouth(int cx) {
  if (mouth_level > 0) {  // talking: open ellipse
    int ry = 4 + 26 * mouth_level / MOUTH_STEPS;
    canvas.fillEllipse(cx, MOUTH_Y, MOUTH_W / 2 - 10, ry, FG_COLOR);
    return;
  }
  switch (expression) {
    case HAPPY:  // smile (lower arc)
      canvas.fillArc(cx, MOUTH_Y - 20, 34, 28, 30, 150, FG_COLOR);
      break;
    case SAD:  // frown (upper arc)
      canvas.fillArc(cx, MOUTH_Y + 22, 34, 28, 210, 330, FG_COLOR);
      break;
    case ANGRY:
      canvas.fillRect(cx - 25, MOUTH_Y - 3, 50, 6, FG_COLOR);
      break;
    case SURPRISED:
      canvas.fillCircle(cx, MOUTH_Y, 12, FG_COLOR);
      break;
    default:
      canvas.fillRect(cx - MOUTH_W / 2, MOUTH_Y - 3, MOUTH_W, 6, FG_COLOR);
      break;
  }
}

static void draw_face() {
  int cx = canvas.width() / 2;
  canvas.fillScreen(BG_COLOR);
  draw_brow(cx - EYE_DX, -1);
  draw_brow(cx + EYE_DX, +1);
  draw_eye(cx - EYE_DX);
  draw_eye(cx + EYE_DX);
  draw_mouth(cx);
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
  float v = constrain(msg->data, 0.0f, 1.0f);
  int level = (int)lroundf(v * MOUTH_STEPS);
  if (level <= 1) level = 0;  // below ~0.05: closed
  last_mouth_ms = millis();
  if (level != mouth_level) {
    mouth_level = level;
    dirty = true;
  }
}

// ---- public ----

void update_face() {
  if (!canvas_ok) return;
  uint32_t now = millis();

  bool can_blink = expression != HAPPY && expression != SLEEPY;
  if (blinking && now >= blink_end_ms) {
    blinking = false;
    dirty = true;
  } else if (!blinking && can_blink && now >= next_blink_ms) {
    blinking = true;
    blink_end_ms = now + BLINK_MS;
    next_blink_ms = now + random(BLINK_MIN_MS, BLINK_MAX_MS);
    dirty = true;
  }

  if (mouth_level > 0 && now - last_mouth_ms > MOUTH_TIMEOUT_MS) {
    mouth_level = 0;
    dirty = true;
  }

  if (!dirty || now - last_draw_ms < FRAME_MS) return;
  last_draw_ms = now;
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
