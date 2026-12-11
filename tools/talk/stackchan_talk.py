#!/usr/bin/env python3
"""Conversation node for StackChan (PC side).

StackChan records your voice when its head is touched and sends it here as WAV chunks.
This node turns it into text (OpenAI speech to text), makes a short reply (OpenAI chat),
reads it with VOICEVOX and sends the WAV back to StackChan.

Topics (chunk = 6 byte header + WAV bytes, see src/talk.h):
  /stackchan/mic/chunk   (std_msgs/UInt8MultiArray, subscribe): recorded voice
  /stackchan/voice/chunk (std_msgs/UInt8MultiArray, publish)  : voice to play
  /stackchan/voice/ack   (std_msgs/Int32MultiArray, subscribe): StackChan's reception progress
  /stackchan/talk/say    (std_msgs/String, subscribe): read this text aloud (no OpenAI needed)
  /stackchan/talk/heard  (std_msgs/String, publish)  : recognized text
  /stackchan/talk/reply  (std_msgs/String, publish)  : reply text

Requirements: ROS 2 (rclpy), the VOICEVOX engine and OPENAI_API_KEY. No pip packages.
  docker run --rm -p 50021:50021 voicevox/voicevox_engine:cpu-latest
  export OPENAI_API_KEY=sk-...
  python3 tools/talk/stackchan_talk.py
"""

import argparse
import array
import io
import json
import os
import queue
import random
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
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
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
)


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


def chat(api_key, model, messages, max_tokens=300):
    body = json.dumps(
        {"model": model, "messages": messages, "max_completion_tokens": max_tokens}
    ).encode()
    res = openai_request("/chat/completions", api_key, body, "application/json")
    return res["choices"][0]["message"]["content"].strip()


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

    def on_say(self, msg):
        self.jobs.put(("say", msg.data))

    # -- processing (worker thread: the API calls take seconds) --

    def worker(self):
        while True:
            kind, payload = self.jobs.get()
            try:
                if kind == "talk":
                    self.talk(payload)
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
        messages = [{"role": "system", "content": self.args.system_prompt}]
        messages += self.history + [{"role": "user", "content": text}]
        reply = chat(self.api_key, self.args.chat_model, messages)
        t2 = time.monotonic()
        self.get_logger().info(f"reply ({t2 - t1:.1f} s): {reply!r}")
        if not reply:
            self.play("unknown")
            return
        self.history += [{"role": "user", "content": text}, {"role": "assistant", "content": reply}]
        self.history = self.history[-2 * self.args.history :]
        self.reply_pub.publish(String(data=reply))
        self.say(reply)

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
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = TalkNode(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
