#!/usr/bin/env python3
"""Generate wake word audio "小飞小飞" using Kokoro TTS.

Uses the Kokoro ONNX model to synthesize Chinese speech, then converts
to 48kHz stereo WAV for playback on the C-Media USB speaker.

Usage:
    /home/shirox/.openclaw/workspace/.venv-kokoro/bin/python3 generate_wake_word.py
"""

import subprocess
import numpy as np
from kokoro_onnx import Kokoro

MODEL_PATH = "/home/shirox/.openclaw/workspace/kokoro-v1.0.onnx"
VOICES_PATH = "/home/shirox/.openclaw/workspace/voices-v1.0.bin"
OUTPUT_RAW = "/tmp/wake_word_raw.wav"
OUTPUT_FINAL = "/tmp/wake_word_xiaofei.wav"
VOICE = "zf_xiaoxiao"  # Chinese female voice
LANG = "cmn"  # Mandarin Chinese


def main():
    print(f"Loading Kokoro model...")
    kokoro = Kokoro(MODEL_PATH, VOICES_PATH)

    print(f"Generating '小飞小飞' with voice={VOICE}, lang={LANG}...")
    audio, sample_rate = kokoro.create("小飞小飞", voice=VOICE, speed=0.9, lang=LANG)

    print(f"Generated {len(audio)} samples at {sample_rate}Hz ({len(audio)/sample_rate:.2f}s)")

    # Save raw WAV
    import wave
    audio_int16 = (audio * 32767).astype(np.int16)
    with wave.open(OUTPUT_RAW, "w") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(sample_rate)
        wf.writeframes(audio_int16.tobytes())
    print(f"Saved raw WAV: {OUTPUT_RAW}")

    # Convert to 48kHz stereo for C-Media speaker using ffmpeg
    print("Converting to 48kHz stereo...")
    subprocess.run([
        "ffmpeg", "-y",
        "-i", OUTPUT_RAW,
        "-ar", "48000",
        "-ac", "2",
        "-sample_fmt", "s16",
        OUTPUT_FINAL,
    ], check=True, capture_output=True)
    print(f"Final WAV: {OUTPUT_FINAL}")
    print("Play with: pw-play /tmp/wake_word_xiaofei.wav")


if __name__ == "__main__":
    main()
