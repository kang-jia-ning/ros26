"""Offline command recognition with one shared grammar for microphone and WAV."""

import audioop
import json
import time
import wave
from contextlib import closing
from pathlib import Path

from .base import AsrBackend, AsrError, FRAME_BYTES, FRAME_MS, RATE, SAMPLE_BYTES, Recorder

DEFAULT_MODEL_DIR = "~/voice/vosk-model"
SILENCE_MS = 800
MIN_SPEECH_RMS = 50
COMMAND_GRAMMAR = (
    "小车 把 食品 电子 日用品 送到 仓库 送一下",
    "小车 把 食品 送到 仓库",
    "小车 把 电子 产品 送 过去",
    "小车 把 日用品 送 一下",
    "小车 把 食品 和 电子 都 送 过去",
    "实车 把 食品 送到 仓库",
    "真车 把 食品 送到 仓库",
    "把 食品 送到 仓库",
    "送 一下",
    "小车", "开始", "送货",
    "食品", "食物", "吃 的", "水果", "粮食",
    "电子", "电子 产品", "电脑", "电器",
    "日用品", "生活 用品", "毛巾", "纸巾",
    "实车", "真车",
    "[unk]",
)


def _grammar(model):
    # Vosk's small Chinese model mixes words and individual Han characters.
    find_word = getattr(model, "vosk_model_find_word", None)
    if find_word is None:
        return json.dumps(COMMAND_GRAMMAR, ensure_ascii=False)

    def tokens(word):
        if word == "[unk]" or find_word(word) >= 0:
            return [word]
        # Prefer the longest model word when a compound is absent.
        parts = []
        while word:
            size = next((n for n in range(len(word), 0, -1) if find_word(word[:n]) >= 0), 0)
            if not size:
                return ["[unk]"]
            parts.append(word[:size])
            word = word[size:]
        return parts

    phrases = (" ".join(part for word in phrase.split() for part in tokens(word))
               for phrase in COMMAND_GRAMMAR)
    return json.dumps(list(dict.fromkeys(phrases)), ensure_ascii=False)


class VoskBackend(AsrBackend):
    def __init__(self, model_dir=DEFAULT_MODEL_DIR, mic_device="default"):
        self.model_dir = Path(model_dir).expanduser()
        self.recorder = Recorder(mic_device)
        self._model = None
        self._recognizer = None
        self._grammar = None

    def start(self):
        if self._model is None:
            try:
                from vosk import KaldiRecognizer, Model, SetLogLevel
            except ImportError:
                raise AsrError("未安装 Vosk，请运行 python3 -m pip install vosk") from None
            if not self.model_dir.is_dir():
                raise AsrError("找不到 Vosk 模型目录 {}".format(self.model_dir))
            try:
                SetLogLevel(-1)
                model = Model(str(self.model_dir))
                self._grammar = _grammar(model)
                self._recognizer = KaldiRecognizer
                self._model = model
            except Exception:
                raise AsrError("Vosk 无法加载模型 {}".format(self.model_dir)) from None
        self.recorder.start()

    def stop(self):
        self.recorder.stop()

    def listen_once(self, timeout=10):
        with closing(self.recorder.frames(time.monotonic() + timeout)) as frames:
            return self._recognize(frames)

    def recognize_wav(self, path):
        """Decode an existing 16-kHz mono PCM wave file without using ALSA."""
        try:
            with wave.open(str(path), "rb") as wav:
                pcm_format = (wav.getframerate(), wav.getnchannels(), wav.getsampwidth(), wav.getcomptype())
                if pcm_format != (RATE, 1, SAMPLE_BYTES, "NONE"):
                    raise AsrError("WAV 格式必须是 16 kHz、16 bit、单声道 PCM")
                frames = iter(lambda: wav.readframes(FRAME_BYTES // SAMPLE_BYTES), b"")
                return self._recognize(frames)
        except (OSError, wave.Error, EOFError):
            raise AsrError("无法读取 WAV 文件 {}".format(path)) from None

    def _recognize(self, frames):
        if self._model is None:
            raise AsrError("Vosk 尚未启动")
        recognizer = self._recognizer(self._model, RATE, self._grammar)
        heard_audio = False
        silence_ms = 0
        for frame in frames:
            if audioop.rms(frame, SAMPLE_BYTES) >= MIN_SPEECH_RMS:
                heard_audio = True
                silence_ms = 0
            elif heard_audio:
                silence_ms += len(frame) * FRAME_MS / FRAME_BYTES

            if recognizer.AcceptWaveform(frame):
                text = self._text(recognizer.Result())
                if heard_audio and text:
                    return text
            if silence_ms >= SILENCE_MS:
                break
        text = self._text(recognizer.FinalResult())
        return text if heard_audio and text else None

    @staticmethod
    def _text(result):
        return json.loads(result).get("text", "").strip()
