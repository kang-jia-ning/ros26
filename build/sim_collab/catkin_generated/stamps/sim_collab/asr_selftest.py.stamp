#!/usr/bin/env python3
"""Test one microphone/WAV utterance or validate an iFLYTEK IAT handshake."""

import argparse
import sys
import time
from pathlib import Path

# Catkin’s devel executable is a relay with a different sys.path[0].
sys.path.insert(0, str(Path(__file__).resolve().parent))
from asr import AsrError, DEFAULT_MODEL_DIR, build_backend


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=("vosk", "xun", "xfyun"), default="vosk")
    parser.add_argument("--model-dir", default=DEFAULT_MODEL_DIR)
    parser.add_argument("--mic-device", default="default")
    parser.add_argument("--xfyun-config")
    parser.add_argument("--wav", help="与 Vosk 配合使用，读取现有 16 kHz / 16-bit / 单声道 WAV")
    args = parser.parse_args()
    if args.wav and args.backend != "vosk":
        parser.error("--wav 仅支持 Vosk")

    backend = build_backend(args.backend, args.model_dir, args.mic_device, args.xfyun_config)
    try:
        backend.start()
        started = time.monotonic()
        if args.backend == "vosk":
            if not args.wav:
                print("请说话（最多录音 5 秒）", flush=True)
            text = backend.recognize_wav(args.wav) if args.wav else backend.listen_once(timeout=5)
            print("识别原文：{}".format(repr(text) if text else "（无）"))
        else:
            print("讯飞服务端返回码：{}".format(backend.probe()))
        print("耗时：{:.3f} 秒".format(time.monotonic() - started))
        return 0
    except AsrError as exc:
        print(exc, file=sys.stderr)
        return 1
    finally:
        backend.stop()


if __name__ == "__main__":
    sys.exit(main())
