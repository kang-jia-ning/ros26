"""iFLYTEK streaming IAT client with per-utterance signed WebSocket sessions."""

import audioop
import base64
import hashlib
import hmac
import json
import os
import stat
import threading
import time
from collections import deque
from contextlib import closing
from email.utils import formatdate
from pathlib import Path
from urllib.parse import urlencode, urlsplit, urlunsplit

from .base import AsrBackend, AsrError, FRAME_BYTES, FRAME_MS, SAMPLE_BYTES, Recorder

DEFAULT_CONFIG = "~/.config/voice/xfyun.yaml"
DEFAULT_URL = "wss://iat-api.xfyun.cn/v2/iat"
MISSING_KEYS = "未配置讯飞密钥，请填写 ~/.config/voice/xfyun.yaml"


class XfyunServerError(AsrError):
    def __init__(self, code, http_status=None):
        self.code = code
        self.http_status = http_status
        message = "讯飞服务端返回码：{}".format(code) if code is not None else "讯飞升级握手失败"
        if http_status is not None:
            message += "（HTTP {}）".format(http_status)
        super().__init__(message)


def _load_config(path):
    import yaml

    try:
        descriptor = os.open(str(path), os.O_RDONLY | os.O_NOFOLLOW)
        with os.fdopen(descriptor, encoding="utf-8") as config_file:
            info = os.fstat(config_file.fileno())
            if not stat.S_ISREG(info.st_mode) or stat.S_IMODE(info.st_mode) != 0o600:
                raise AsrError("讯飞配置文件权限须为 600：{}".format(path))
            config = yaml.safe_load(config_file)
    except FileNotFoundError:
        raise AsrError(MISSING_KEYS) from None
    except (OSError, UnicodeError, yaml.YAMLError):
        raise AsrError("无法读取讯飞配置文件 {}".format(path)) from None

    if not isinstance(config, dict) or any(
        not isinstance(config.get(key), str) or not config[key].strip()
        for key in ("appid", "api_key", "api_secret")
    ):
        raise AsrError(MISSING_KEYS)
    return config


def _signed_url(config, date=None):
    try:
        endpoint = urlsplit(config.get("iat_url", DEFAULT_URL))
    except (TypeError, ValueError):
        raise AsrError("讯飞 iat_url 须为无查询参数的 wss 地址") from None
    if (endpoint.scheme != "wss" or not endpoint.hostname or not endpoint.path
            or endpoint.username is not None or endpoint.query or endpoint.fragment):
        raise AsrError("讯飞 iat_url 须为无查询参数的 wss 地址")

    host = endpoint.netloc
    date = date or formatdate(usegmt=True)
    source = "host: {}\ndate: {}\nGET {} HTTP/1.1".format(host, date, endpoint.path)
    digest = hmac.new(config["api_secret"].encode(), source.encode(), hashlib.sha256).digest()
    signature = base64.b64encode(digest).decode("ascii")
    auth = 'api_key="{}",algorithm="hmac-sha256",headers="host date request-line",signature="{}"'.format(
        config["api_key"], signature
    )
    query = urlencode({"authorization": base64.b64encode(auth.encode()).decode("ascii"),
                       "date": date, "host": host})
    return urlunsplit((endpoint.scheme, host, endpoint.path, query, ""))


def _audio_message(config, frame, status):
    payload = {"data": {"status": status, "format": "audio/L16;rate=16000",
                        "encoding": "raw", "audio": base64.b64encode(frame).decode("ascii")}}
    if status == 0:
        payload["common"] = {"app_id": config["appid"]}
        payload["business"] = {"language": config.get("language", "zh_cn"),
                               "domain": config.get("domain", "iat"),
                               "accent": config.get("accent", "mandarin"), "vad_eos": 2000}
    return json.dumps(payload)


def _read_result(data, segments):
    result = data.get("result")
    if result is None:
        return
    if result.get("pgs") == "rpl":
        start, end = result["rg"]
        for sn in list(segments):
            if start <= sn <= end:
                del segments[sn]
    segments[result["sn"]] = "".join(token["cw"][0]["w"] for token in result["ws"] if token.get("cw"))


class XfyunBackend(AsrBackend):
    def __init__(self, mic_device="default", config_path=None):
        self.config_path = Path(config_path or DEFAULT_CONFIG).expanduser()
        self.recorder = Recorder(mic_device)
        self._config = None
        self._websocket = None
        self._stopped = threading.Event()
        self._stopped.set()

    def start(self):
        self._config = _load_config(self.config_path)
        try:
            import websocket
        except ImportError:
            raise AsrError("未安装 websocket-client，请运行 python3 -m pip install websocket-client") from None
        self._websocket = websocket
        self._stopped.clear()
        self.recorder.start()

    def stop(self):
        self._stopped.set()
        self.recorder.stop()

    def listen_once(self, timeout=10):
        # Give speech that starts near the end of the idle window time to finish.
        onset_deadline = time.monotonic() + timeout
        with closing(self.recorder.frames(onset_deadline + 10)) as frames:
            for frame in frames:
                if time.monotonic() >= onset_deadline:
                    break
                if audioop.rms(frame, SAMPLE_BYTES) >= 50:
                    with closing(self._utterance(frames, frame)) as utterance:
                        return self._exchange(utterance)[0]
        return None

    def probe(self):
        """Ask the IAT API to finish a short silent PCM stream without opening a microphone."""
        _, code = self._exchange(bytes(FRAME_BYTES) for _ in range(15))
        return code

    @staticmethod
    def _utterance(frames, first_frame):
        recent = deque(maxlen=800 // FRAME_MS)
        yield first_frame
        for frame in frames:
            recent.append(audioop.rms(frame, SAMPLE_BYTES) < 50)
            yield frame
            if len(recent) == recent.maxlen and all(recent):
                return

    def _exchange(self, frames):
        if self._websocket is None or self._stopped.is_set():
            raise AsrError("讯飞后端尚未启动")

        websocket = self._websocket
        url = _signed_url(self._config)
        try:
            connection = websocket.create_connection(url, timeout=5, enable_multithread=True)
        except websocket.WebSocketBadStatusException as exc:
            try:
                code = json.loads(exc.resp_body or "{}").get("code")
            except (TypeError, ValueError, AttributeError):
                code = None
            raise XfyunServerError(code, exc.status_code) from None
        except (OSError, websocket.WebSocketException):
            raise AsrError("无法连接讯飞 WebSocket，请检查网络和代理") from None

        done = threading.Event()
        segments = {}
        errors = []
        codes = []
        connection.settimeout(0.5)
        receiver = threading.Thread(
            target=self._receive, args=(connection, done, segments, errors, codes), daemon=True
        )
        receiver.start()
        try:
            for index, frame in enumerate(frames):
                if done.is_set() or self._stopped.is_set():
                    break
                sent_at = time.monotonic()
                connection.send(_audio_message(self._config, frame, 0 if index == 0 else 1))
                done.wait(max(0, FRAME_MS / 1000 - (time.monotonic() - sent_at)))
            if not done.is_set() and not self._stopped.is_set():
                connection.send(_audio_message(self._config, b"", 2))
                deadline = time.monotonic() + 5
                while not self._stopped.is_set() and not done.wait(0.1):
                    if time.monotonic() >= deadline:
                        break
        except (OSError, websocket.WebSocketException):
            if not done.is_set():
                raise AsrError("讯飞音频发送中断") from None
        finally:
            done.set()
            receiver.join(timeout=0.75)
            connection.close(timeout=0.5)
        if self._stopped.is_set():
            return None, None
        if errors:
            raise errors[0]
        if not codes:
            raise AsrError("讯飞识别会话未收到结束帧")
        text = "".join(segments[sn] for sn in sorted(segments)).strip()
        return text or None, codes[-1]

    def _receive(self, connection, done, segments, errors, codes):
        try:
            while not self._stopped.is_set() and not done.is_set():
                try:
                    message = connection.recv()
                except self._websocket.WebSocketTimeoutException:
                    continue
                if not message:
                    return
                json_result = json.loads(message)
                code = json_result["code"]
                if code != 0:
                    errors.append(XfyunServerError(code))
                    return
                data = json_result.get("data") or {}
                _read_result(data, segments)
                if data.get("status") == 2:
                    codes.append(code)
                    return
        except (OSError, self._websocket.WebSocketException):
            errors.append(AsrError("讯飞 WebSocket 连接中断"))
        except (TypeError, ValueError, KeyError, AttributeError):
            errors.append(AsrError("讯飞返回了无效的识别响应"))
        finally:
            done.set()
