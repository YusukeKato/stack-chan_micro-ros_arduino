#!/usr/bin/env python3
"""Generate the voice clips in firmware/data/voice/ with the VOICEVOX engine.

Start the engine first (CPU version):
  docker run --rm -p 50021:50021 voicevox/voicevox_engine:cpu-latest

Then run (from anywhere):
  python3 firmware/tools/generate_voice.py

Output: 16 kHz / 16 bit / mono WAV, peak-normalized to -1 dBFS (the speaker is small).
Voice: VOICEVOX:春日部つむぎ (credit required, see README).
"""

import argparse
import array
import io
import json
import os
import sys
import urllib.parse
import urllib.request
import wave

# file name (without .wav) -> text. The file name is what you send to /stackchan/voice/play.
# Write kana when the reading of kanji is ambiguous.
VOICES = {
    "boot": "起動しました",
    "ready": "準備完了です",
    "start": "開始します",
    "end": "終了します",
    "red": "あか",
    "blue": "あお",
    "green": "みどり",
    "black": "くろ",
    "white": "しろ",
    "yellow": "きいろ",
    "unknown": "わかりません",
    "disconnected": "接続が切れました",
    "reconnected": "再接続しました",
    "battery_low": "バッテリーが少なくなりました",
    "charging": "充電を開始します",
    "error": "エラーが発生しました",
    "yes": "はい",
    "no": "いいえ",
    "hello": "こんにちは",
    "thanks": "ありがとう",
    "found": "見つけました",
    "success": "成功しました",
    "failure": "失敗しました",
}

DEFAULT_OUT = os.path.normpath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "data", "voice")
)  # firmware/data/voice
SPEAKER_ID = 8  # 春日部つむぎ (ノーマル)
SAMPLE_RATE = 16000
PEAK_DBFS = -1.0


def post(url, body=None):
    headers = {"Content-Type": "application/json"} if body is not None else {}
    req = urllib.request.Request(url, data=body, headers=headers, method="POST")
    with urllib.request.urlopen(req) as res:
        return res.read()


def synthesize(engine, text, speaker):
    query = json.loads(
        post(f"{engine}/audio_query?" + urllib.parse.urlencode({"text": text, "speaker": speaker}))
    )
    query["outputSamplingRate"] = SAMPLE_RATE
    query["outputStereo"] = False
    query["prePhonemeLength"] = 0.05  # short silence before / after the voice
    query["postPhonemeLength"] = 0.05
    return post(f"{engine}/synthesis?speaker={speaker}", json.dumps(query).encode())


def normalize(wav_bytes):
    with wave.open(io.BytesIO(wav_bytes)) as w:
        assert w.getsampwidth() == 2 and w.getnchannels() == 1
        rate = w.getframerate()
        samples = array.array("h", w.readframes(w.getnframes()))
    if sys.byteorder == "big":
        samples.byteswap()
    peak = max((abs(s) for s in samples), default=0)
    if peak > 0:
        gain = 32767 * 10 ** (PEAK_DBFS / 20) / peak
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


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--engine", default="http://localhost:50021", help="VOICEVOX engine URL")
    parser.add_argument("--speaker", type=int, default=SPEAKER_ID, help="VOICEVOX style id")
    parser.add_argument("--out", default=DEFAULT_OUT, help="output directory")
    args = parser.parse_args()

    os.makedirs(args.out, exist_ok=True)
    for name, text in VOICES.items():
        path = os.path.join(args.out, name + ".wav")
        with open(path, "wb") as f:
            f.write(normalize(synthesize(args.engine, text, args.speaker)))
        print(f"{path}: {text} ({os.path.getsize(path)} bytes)")


if __name__ == "__main__":
    main()
