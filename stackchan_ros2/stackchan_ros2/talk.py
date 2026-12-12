"""Conversation node for StackChan (PC side).

StackChan records your voice when its head is touched and sends it here as WAV chunks.
This node turns it into text (OpenAI speech to text), makes a short reply (OpenAI chat),
reads it with VOICEVOX and sends the WAV back to StackChan.

Topics (chunk = 6 byte header + WAV bytes, see firmware/src/talk.h):
  /stackchan/mic/chunk   (std_msgs/UInt8MultiArray, subscribe): recorded voice
  /stackchan/voice/chunk (std_msgs/UInt8MultiArray, publish)  : voice to play
  /stackchan/voice/ack   (std_msgs/Int32MultiArray, subscribe): StackChan's reception progress
  /stackchan/talk/say    (std_msgs/String, subscribe): read this text aloud (no OpenAI needed)
  /stackchan/talk/text   (std_msgs/String, subscribe): talk by text (skips speech recognition)
  /stackchan/talk/heard  (std_msgs/String, publish)  : recognized text
  /stackchan/talk/reply  (std_msgs/String, publish)  : reply text

Requirements: ROS 2 (rclpy), the VOICEVOX engine and OPENAI_API_KEY. No pip packages.
  docker run --rm -p 50021:50021 voicevox/voicevox_engine:cpu-latest
  export OPENAI_API_KEY=sk-...
  ros2 run stackchan_ros2 stackchan_talk
  (or ros2 launch stackchan_ros2 talk.launch.py)
"""

import argparse
import array
import io
import json
import math
import os
import queue
import random
import signal
import struct
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid
import wave

import rclpy
import rclpy.utilities
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32MultiArray, String, UInt8MultiArray

HEADER = struct.Struct("<HHH")  # utterance id, chunk index, number of chunks
VOICE_CHUNK_BYTES = 400  # WAV bytes per reply chunk, one UDP packet (TALK_VOICE_CHUNK_BYTES)
MAX_REPLY_BYTES = 1 << 20  # StackChan accepts up to 1 MB (about 30 s at 16 kHz)
SAMPLE_RATE = 16000

OPENAI_URL = "https://api.openai.com/v1"
SYSTEM_PROMPT = (
    "あなたは机の上にいる小さなロボット「スタックチャン」です。"
    "相手の話に、やさしく親しみやすい話し言葉で答えてください。"
    "返答は音声で読み上げるので、1〜2文、60文字以内にしてください。"
    "絵文字、記号、箇条書き、URLは使わないでください。"
    "首を動かしたり表情を変えたりするよう頼まれたら、関数を使って体を動かしてください。"
    "会話に合わせて、ときどき自分から表情を変えたりうなずいたりしてもかまいません。"
)

# ---- body (function calling) ----

YAW_LIMIT = 120.0  # [deg] the servo allows 128
PITCH_MIN, PITCH_MAX = 0.0, 90.0  # [deg]
EXPRESSIONS = ["neutral", "happy", "sad", "angry", "surprised", "sleepy"]
STEP_SEC = 0.55  # wait between the poses of a gesture (0.4 s: the servos turned back early)

TOOLS = [
    {
        "type": "function",
        "function": {
            "name": "look",
            "description": (
                "首を指定した角度に向ける。角度は度で、正面が yaw=0, pitch=0。"
                "左右は、スタックチャン自身から見た向き。"
                f"yaw は右が正、左が負({-YAW_LIMIT:.0f}〜{YAW_LIMIT:.0f})。"
                f"pitch は上が正({PITCH_MIN:.0f}〜{PITCH_MAX:.0f}、正面より下は向けない)。"
                "省略した軸は今の角度のまま。向いた角度は、次に指示されるまでそのまま保つ。"
                "目安: 正面は yaw=0 と pitch=0 の両方を指定する。右は yaw=40、左は yaw=-40、"
                "上は pitch=30、右上は yaw=40 pitch=30、左上は yaw=-40 pitch=30。"
                "「少し」「もう少し」は今の角度から10〜15度、「もっと」「思いきり」は30度以上動かす。"
                "相対的な指示は今の角度(システムメッセージに書いてある)から計算する。"
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "yaw_deg": {"type": "number", "description": "スタックチャンから見て右が正、左が負 [度]"},
                    "pitch_deg": {"type": "number", "description": "上が正、0が正面 [度]"},
                },
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "nod",
            "description": "うなずく(首を縦に振る)。同意や返事のときに使う。正面に戻ってから行い、終わると正面を向く。",
            "parameters": {
                "type": "object",
                "properties": {"times": {"type": "integer", "description": "回数 1〜5、既定 2"}},
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "shake_head",
            "description": "首を横に振る。否定や「いやいや」のときに使う。正面に戻ってから行い、終わると正面を向く。",
            "parameters": {
                "type": "object",
                "properties": {"times": {"type": "integer", "description": "往復回数 1〜5、既定 2"}},
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "set_expression",
            "description": "顔の表情を変える。返事を話し終えると普通の顔に戻る。",
            "parameters": {
                "type": "object",
                "properties": {"expression": {"type": "string", "enum": EXPRESSIONS}},
                "required": ["expression"],
            },
        },
    },
]


# ---- OpenAI (urllib only) ----


def openai_request(path, api_key, body, content_type, timeout=60):
    req = urllib.request.Request(
        OPENAI_URL + path,
        data=body,
        headers={"Authorization": f"Bearer {api_key}", "Content-Type": content_type},
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as res:
            return json.loads(res.read())
    except urllib.error.HTTPError as e:
        raise RuntimeError(f"OpenAI {path}: HTTP {e.code} {e.read().decode(errors='replace')}")


def transcribe(api_key, model, wav_bytes, language="ja"):
    boundary = uuid.uuid4().hex
    parts = []
    for name, value in (("model", model), ("language", language), ("response_format", "json")):
        parts.append(
            f'--{boundary}\r\nContent-Disposition: form-data; name="{name}"\r\n\r\n{value}\r\n'.encode()
        )
    parts.append(
        f'--{boundary}\r\nContent-Disposition: form-data; name="file"; filename="voice.wav"\r\n'
        "Content-Type: audio/wav\r\n\r\n".encode()
        + wav_bytes
        + b"\r\n"
    )
    parts.append(f"--{boundary}--\r\n".encode())
    res = openai_request(
        "/audio/transcriptions", api_key, b"".join(parts), f"multipart/form-data; boundary={boundary}"
    )
    return res.get("text", "").strip()


def chat(api_key, model, messages, tools=None, max_tokens=300):
    """Returns the assistant message (dict with "content" and maybe "tool_calls")."""
    req = {"model": model, "messages": messages, "max_completion_tokens": max_tokens}
    if tools:
        req["tools"] = tools
    res = openai_request("/chat/completions", api_key, json.dumps(req).encode(), "application/json")
    return res["choices"][0]["message"]


# ---- VOICEVOX ----


def voicevox(engine, text, speaker, speed=1.0, peak_dbfs=-1.0):
    def post(url, body=None):
        headers = {"Content-Type": "application/json"} if body is not None else {}
        req = urllib.request.Request(url, data=body, headers=headers, method="POST")
        with urllib.request.urlopen(req, timeout=60) as res:
            return res.read()

    q = json.loads(
        post(f"{engine}/audio_query?" + urllib.parse.urlencode({"text": text, "speaker": speaker}))
    )
    q["outputSamplingRate"] = SAMPLE_RATE
    q["outputStereo"] = False
    q["speedScale"] = speed
    q["prePhonemeLength"] = 0.05
    q["postPhonemeLength"] = 0.1
    wav_bytes = post(f"{engine}/synthesis?speaker={speaker}", json.dumps(q).encode())
    return normalize(wav_bytes, peak_dbfs)


def normalize(wav_bytes, peak_dbfs):
    """Peak-normalize a 16 bit mono WAV (the speaker is small) and drop extra chunks."""
    with wave.open(io.BytesIO(wav_bytes)) as w:
        if w.getsampwidth() != 2 or w.getnchannels() != 1:
            return wav_bytes
        rate = w.getframerate()
        samples = array.array("h", w.readframes(w.getnframes()))
    if sys.byteorder == "big":
        samples.byteswap()
    peak = max((abs(s) for s in samples), default=0)
    if peak > 0:
        gain = 32767 * 10 ** (peak_dbfs / 20) / peak
        samples = array.array("h", (max(-32768, min(32767, round(s * gain))) for s in samples))
    if sys.byteorder == "big":
        samples.byteswap()
    out = io.BytesIO()
    with wave.open(out, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(samples.tobytes())
    return out.getvalue()


def wav_info(wav_bytes):
    """(seconds, peak 0-1) of a 16 bit mono WAV, for the log."""
    with wave.open(io.BytesIO(wav_bytes)) as w:
        n = w.getnframes()
        samples = array.array("h", w.readframes(n))
        sec = n / w.getframerate()
    if sys.byteorder == "big":
        samples.byteswap()
    return sec, max((abs(s) for s in samples), default=0) / 32768


def split_chunks(utterance_id, data, size=VOICE_CHUNK_BYTES):
    count = (len(data) + size - 1) // size
    for i in range(count):
        yield HEADER.pack(utterance_id, i, count) + data[i * size : (i + 1) * size]


class Assembler:
    """Collects the chunks of one utterance."""

    def __init__(self, count):
        self.count = count
        self.chunks = {}
        self.start = self.last = time.monotonic()

    def add(self, index, payload):
        self.chunks[index] = payload
        self.last = time.monotonic()
        return len(self.chunks) == self.count

    def data(self):
        return b"".join(self.chunks[i] for i in range(self.count))


# ---- node ----


class TalkNode(Node):
    def __init__(self, args):
        super().__init__("stackchan_talk")
        self.args = args
        self.api_key = os.environ.get("OPENAI_API_KEY", "")
        if not self.api_key:
            self.get_logger().warn("OPENAI_API_KEY is not set: only /stackchan/talk/say works")
        self.history = []  # [{"role": ..., "content": ...}], last args.history turns
        self.assemblers = {}
        self.reply_id = random.randrange(65536)  # differs from the last run
        self.jobs = queue.Queue()
        self.ack = (-1, 0, 0)  # (reply id, first missing chunk, bitmap of the next 32)
        self.ack_event = threading.Event()

        # mic: reliable with a deep queue (a whole utterance, about 160 chunks, comes in a burst)
        mic_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1200
        )
        self.create_subscription(
            UInt8MultiArray, "/stackchan/mic/chunk", self.on_mic_chunk, mic_qos
        )
        # reply: best effort (StackChan subscribes best effort); lost chunks are resent
        best_effort = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=50)
        self.chunk_pub = self.create_publisher(
            UInt8MultiArray, "/stackchan/voice/chunk", best_effort
        )
        self.create_subscription(
            Int32MultiArray,
            "/stackchan/voice/ack",
            self.on_ack,
            best_effort,
        )
        self.create_subscription(String, "/stackchan/talk/say", self.on_say, 10)
        self.create_subscription(String, "/stackchan/talk/text", self.on_text, 10)
        self.joint = [0.0, 0.0]  # current [yaw, pitch] [deg]
        self.create_subscription(JointState, "/stackchan/joint_states", self.on_joint, best_effort)
        self.joint_pub = self.create_publisher(JointState, "/stackchan/joint_commands", 10)
        self.expression_pub = self.create_publisher(String, "/stackchan/face/expression", 10)
        self.gesture_lock = threading.Lock()
        # the face goes back to neutral after the reply has been spoken (the head stays)
        self.expression_changed = False
        self.reset_timer = None
        self.create_subscription(String, "/stackchan/talk/state", self.on_state, 10)
        self.play_pub = self.create_publisher(String, "/stackchan/voice/play", 10)
        self.heard_pub = self.create_publisher(String, "/stackchan/talk/heard", 10)
        self.reply_pub = self.create_publisher(String, "/stackchan/talk/reply", 10)
        self.create_timer(1.0, self.drop_stale)
        threading.Thread(target=self.worker, daemon=True).start()
        self.get_logger().info(
            f"ready: stt={args.stt_model} chat={args.chat_model} "
            f"voicevox={args.engine} speaker={args.speaker}"
        )

    # -- receiving --

    def on_mic_chunk(self, msg):
        data = bytes(msg.data)
        if len(data) < HEADER.size:
            return
        uid, index, count = HEADER.unpack_from(data)
        if count == 0 or index >= count:
            self.get_logger().warn(f"bad chunk {index}/{count}")
            return
        asm = self.assemblers.get(uid)
        if asm is None or asm.count != count:
            asm = self.assemblers[uid] = Assembler(count)
        if asm.add(index, data[HEADER.size :]):
            del self.assemblers[uid]
            wav_bytes = asm.data()
            sec = time.monotonic() - asm.start
            self.get_logger().info(
                f"voice #{uid}: {len(wav_bytes) / 1024:.0f} KB in {sec:.2f} s "
                f"({len(wav_bytes) / 1024 / max(sec, 1e-3):.0f} KB/s)"
            )
            self.jobs.put(("talk", wav_bytes))

    def drop_stale(self):
        now = time.monotonic()
        for uid, asm in list(self.assemblers.items()):
            if now - asm.last > 5.0:
                missing = sorted(set(range(asm.count)) - set(asm.chunks))
                self.get_logger().warn(
                    f"voice #{uid} incomplete: {len(asm.chunks)}/{asm.count} chunks, "
                    f"missing {missing[:10]}{'...' if len(missing) > 10 else ''}"
                )
                del self.assemblers[uid]
                self.play("unknown")

    def on_ack(self, msg):
        if len(msg.data) >= 5:
            self.ack = (msg.data[0], msg.data[1], msg.data[4] & 0xFFFFFFFF)
            self.ack_event.set()

    def on_joint(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if name == "yaw_joint":
                self.joint[0] = -math.degrees(pos)  # right positive, as in look()
            elif name == "pitch_joint":
                self.joint[1] = math.degrees(pos)

    def on_state(self, msg):
        if msg.data == "idle" and self.expression_changed:
            self.schedule_reset()

    def schedule_reset(self, extra=0.0):
        """Reset the face reset_delay (+ extra) seconds from now (replaces a pending reset)."""
        if self.args.reset_delay < 0:
            return
        if self.reset_timer:
            self.reset_timer.cancel()
        self.reset_timer = threading.Timer(self.args.reset_delay + extra, self.reset_body)
        self.reset_timer.start()

    def reset_body(self):
        self.reset_timer = None
        if not self.expression_changed:
            return
        self.expression_changed = False
        self.expression_pub.publish(String(data="neutral"))
        self.get_logger().info("face reset: neutral")

    def on_text(self, msg):
        self.jobs.put(("text", msg.data))

    def on_say(self, msg):
        self.jobs.put(("say", msg.data))

    # -- processing (worker thread: the API calls take seconds) --

    def worker(self):
        while True:
            kind, payload = self.jobs.get()
            try:
                if kind == "talk":
                    self.talk(payload)
                elif kind == "text":
                    self.reply_to(payload)
                else:
                    self.say(payload)
            except Exception as e:  # keep running after network / API errors
                self.get_logger().error(f"{kind} failed: {e}")
                self.play("error")

    def talk(self, wav_bytes):
        sec, peak = wav_info(wav_bytes)
        self.get_logger().info(f"recorded {sec:.1f} s, peak {peak:.2f}")
        if self.args.save_dir:
            os.makedirs(self.args.save_dir, exist_ok=True)
            path = os.path.join(self.args.save_dir, time.strftime("mic_%Y%m%d_%H%M%S.wav"))
            with open(path, "wb") as f:
                f.write(wav_bytes)
        if not self.api_key:
            self.get_logger().error("OPENAI_API_KEY is not set")
            self.play("error")
            return
        if peak < 0.003:
            self.get_logger().warn("almost silent: check the mic (peak < 0.003)")
        wav_bytes = normalize(wav_bytes, -3.0)  # the mic is quiet: helps speech recognition
        t0 = time.monotonic()
        text = transcribe(self.api_key, self.args.stt_model, wav_bytes)
        t1 = time.monotonic()
        self.get_logger().info(f"heard ({t1 - t0:.1f} s): {text!r}")
        if not text:
            self.play("unknown")
            return
        self.heard_pub.publish(String(data=text))
        self.reply_to(text)

    def reply_to(self, text):
        t0 = time.monotonic()
        yaw, pitch = self.joint
        system = self.args.system_prompt + f"\n今の首の角度: yaw {yaw:.0f}度, pitch {pitch:.0f}度"
        messages = [{"role": "system", "content": system}]
        messages += self.history + [{"role": "user", "content": text}]
        tools = None if self.args.no_body else TOOLS
        msg = chat(self.api_key, self.args.chat_model, messages, tools)
        reply = (msg.get("content") or "").strip()
        calls = msg.get("tool_calls") or []
        if calls:
            results = [self.run_tool(c) for c in calls]
            if not reply:  # the model moved without words: ask once more for the words
                messages.append({"role": "assistant", "content": msg.get("content"), "tool_calls": calls})
                for c, r in zip(calls, results):
                    messages.append({"role": "tool", "tool_call_id": c["id"], "content": r})
                reply = (chat(self.api_key, self.args.chat_model, messages).get("content") or "").strip()
        self.get_logger().info(f"reply ({time.monotonic() - t0:.1f} s): {reply!r}")
        if not reply:
            if calls and self.expression_changed:
                self.schedule_reset()  # nothing to speak: no "idle" after speaking comes
            else:
                self.play("unknown")
            return
        self.history += [{"role": "user", "content": text}, {"role": "assistant", "content": reply}]
        self.history = self.history[-2 * self.args.history :]
        self.reply_pub.publish(String(data=reply))
        self.say(reply)

    # -- body --

    def run_tool(self, call):
        """Start a body action (gestures run in the background while StackChan speaks)."""
        name = call["function"]["name"]
        try:
            args = json.loads(call["function"].get("arguments") or "{}")
        except json.JSONDecodeError:
            args = {}
        self.get_logger().info(f"tool: {name} {args}")
        if name == "look":
            yaw = args.get("yaw_deg", self.joint[0])
            pitch = args.get("pitch_deg", self.joint[1])
            yaw, pitch = self.move(yaw, pitch)
            return f"yaw {yaw:.0f}度, pitch {pitch:.0f}度を向いた"
        if name in ("nod", "shake_head"):
            times = max(1, min(5, int(args.get("times") or 2)))
            threading.Thread(target=self.gesture, args=(name, times), daemon=True).start()
            return "ok"
        if name == "set_expression":
            expression = args.get("expression")
            if expression not in EXPRESSIONS:
                return f"unknown expression: {expression}"
            if self.reset_timer:  # a new expression: do not reset it with the old timer
                self.reset_timer.cancel()
                self.reset_timer = None
            self.expression_pub.publish(String(data=expression))
            self.expression_changed = expression != "neutral"
            return "ok"
        return f"unknown function: {name}"

    def move(self, yaw, pitch):
        """yaw: StackChan's own right is positive (yaw_joint is positive to the left, REP-103,
        so the sign is flipped). pitch: up is positive. [deg]"""
        yaw = max(-YAW_LIMIT, min(YAW_LIMIT, float(yaw)))
        pitch = max(PITCH_MIN, min(PITCH_MAX, float(pitch)))
        msg = JointState()
        msg.name = ["yaw_joint", "pitch_joint"]
        msg.position = [math.radians(-yaw), math.radians(pitch)]
        self.joint_pub.publish(msg)
        return yaw, pitch

    def gesture(self, name, times):
        with self.gesture_lock:
            if name == "nod":  # from the front: a little up, then down to the front
                poses = [(0.0, 15.0)] + [(0.0, 0.0), (0.0, 15.0)] * times
            else:  # from the front: right and left
                poses = [(0.0, 0.0)] + [(30.0, 0.0), (-30.0, 0.0)] * times
            for y, p in poses + [(0.0, 0.0)]:
                self.move(y, p)
                time.sleep(self.args.gesture_step)

    def say(self, text):
        t0 = time.monotonic()
        wav_bytes = voicevox(self.args.engine, text, self.args.speaker, self.args.speed)
        sec, _ = wav_info(wav_bytes)
        self.get_logger().info(
            f"voicevox ({time.monotonic() - t0:.1f} s): {sec:.1f} s, {len(wav_bytes) / 1024:.0f} KB"
        )
        if len(wav_bytes) > MAX_REPLY_BYTES:
            self.get_logger().warn("reply too long for StackChan (max 1 MB), not sent")
            self.play("error")
            return
        self.send(wav_bytes)
        if self.expression_changed:
            # also without the "idle" state (e.g. lost, or the reply was dropped while recording)
            self.schedule_reset(extra=sec)

    def send(self, wav_bytes):
        """Selective repeat: send the chunks in a window from the first chunk StackChan is
        missing, and resend a chunk only when the acks say it is still missing after
        --resend-timeout."""
        self.reply_id = (self.reply_id + 1) % 65536
        rid = self.reply_id
        chunks = list(split_chunks(rid, wav_bytes))
        count = len(chunks)
        received = [False] * count
        sent_at = [0.0] * count  # last send time (0: never)
        base = 0  # first chunk StackChan is missing
        sent = 0
        t0 = time.monotonic()
        while base < count:
            now = time.monotonic()
            for i in range(base, min(count, base + self.args.window)):
                if received[i] or (sent_at[i] and now - sent_at[i] < self.args.resend_timeout):
                    continue
                self.chunk_pub.publish(UInt8MultiArray(data=chunks[i]))
                sent_at[i] = time.monotonic()
                sent += 1
                if self.args.chunk_interval > 0:
                    time.sleep(self.args.chunk_interval)
            self.ack_event.wait(0.02)
            self.ack_event.clear()
            aid, first_missing, bits = self.ack
            if aid == rid:
                for i in range(base, min(first_missing, count)):
                    received[i] = True
                for b in range(32):
                    if bits >> b & 1 and first_missing + 1 + b < count:
                        received[first_missing + 1 + b] = True
                base = max(base, first_missing)
            if time.monotonic() - t0 > 30.0:
                self.get_logger().warn(f"reply #{rid}: gave up at {base}/{count} chunks")
                return
        sec = time.monotonic() - t0
        self.get_logger().info(
            f"sent reply #{rid}: {count} chunks ({len(wav_bytes) / 1024:.0f} KB) in {sec:.2f} s "
            f"({len(wav_bytes) / 1024 / max(sec, 1e-3):.0f} KB/s), {sent - count} resent"
        )

    def play(self, name):
        self.play_pub.publish(String(data=name))


def main():
    parser = argparse.ArgumentParser(description="StackChan conversation node")
    parser.add_argument("--engine", default="http://localhost:50021", help="VOICEVOX engine URL")
    parser.add_argument("--speaker", type=int, default=8, help="VOICEVOX style id (8: 春日部つむぎ)")
    parser.add_argument("--speed", type=float, default=1.0, help="VOICEVOX speed scale")
    parser.add_argument("--stt-model", default="gpt-4o-mini-transcribe")
    parser.add_argument("--chat-model", default="gpt-5.4-mini")
    parser.add_argument("--system-prompt", default=SYSTEM_PROMPT)
    parser.add_argument("--history", type=int, default=5, help="conversation turns to remember")
    parser.add_argument(
        "--window", type=int, default=16, help="chunks sent ahead of StackChan's ack"
    )
    parser.add_argument(
        "--chunk-interval", type=float, default=0.01, help="wait between chunks sent [s]"
    )
    parser.add_argument(
        "--resend-timeout", type=float, default=0.3, help="resend when no ack progress [s]"
    )
    parser.add_argument("--save-dir", default="", help="save recorded WAVs here (debug)")
    parser.add_argument("--no-body", action="store_true", help="do not move the head or the face")
    parser.add_argument(
        "--reset-delay",
        type=float,
        default=2.0,
        help="back to the neutral face this long after speaking [s] (negative: never)",
    )
    parser.add_argument(
        "--gesture-step", type=float, default=STEP_SEC, help="wait between gesture poses [s]"
    )
    # ros2 run / ros2 launch add ROS arguments (--ros-args ...): leave them to rclpy
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init(args=sys.argv)
    node = TalkNode(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl+C in ros2 launch sends SIGINT twice (terminal and launch): ignore the second
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
