"""Single-utterance interfaces and the shared PCM recorder."""

import os
import selectors
import subprocess
import threading
import time
from abc import ABC, abstractmethod
from typing import Optional

RATE = 16000
SAMPLE_BYTES = 2
FRAME_MS = 40
FRAME_BYTES = RATE * SAMPLE_BYTES * FRAME_MS // 1000


class AsrError(RuntimeError):
    """An ASR failure that can be shown to the operator."""


class AsrBackend(ABC):
    @abstractmethod
    def start(self):
        """Load and validate the backend before listening."""

    @abstractmethod
    def stop(self):
        """Cancel listening and release audio resources."""

    @abstractmethod
    def listen_once(self, timeout=10) -> Optional[str]:
        """Return the recognized utterance, or None for silence/cancellation."""


class Recorder:
    """Run arecord per utterance, with a wall-clock deadline and cancellation."""

    def __init__(self, device="default"):
        self.device = device or "default"
        self._lock = threading.Lock()
        self._process = None
        self._stopped = True

    def start(self):
        with self._lock:
            self._stopped = False

    def stop(self):
        with self._lock:
            self._stopped = True
            process, self._process = self._process, None
        if process is not None:
            self._terminate(process)

    def frames(self, deadline):
        with self._lock:
            if self._stopped:
                return
            if self._process is not None:
                raise AsrError("录音设备已有会话")
            try:
                process = subprocess.Popen(
                    ["arecord", "-q", "-D", self.device, "-t", "raw", "-f",
                     "S16_LE", "-r", str(RATE), "-c", "1"],
                    stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                )
            except OSError as exc:
                raise AsrError("无法启动 arecord：{}".format(exc.strerror)) from None
            self._process = process

        try:
            with process.stdout, selectors.DefaultSelector() as selector:
                selector.register(process.stdout, selectors.EVENT_READ)
                pending = bytearray()
                while time.monotonic() < deadline:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0 or not selector.select(remaining):
                        break
                    chunk = os.read(process.stdout.fileno(), FRAME_BYTES - len(pending))
                    if not chunk:
                        with self._lock:
                            if self._stopped:
                                break
                        raise AsrError("arecord 提前结束，请检查录音设备 {}".format(self.device))
                    pending.extend(chunk)
                    if len(pending) == FRAME_BYTES:
                        yield bytes(pending)
                        pending.clear()
        finally:
            with self._lock:
                owns_process = self._process is process
                if owns_process:
                    self._process = None
            if owns_process:
                self._terminate(process)

    @staticmethod
    def _terminate(process):
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=0.5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
