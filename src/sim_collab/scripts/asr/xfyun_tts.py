"""iFLYTEK online synthesis for the simulation's speech queue."""

import base64
from contextlib import closing
import json
from pathlib import Path
import subprocess
import time
import wave
from io import BytesIO

from .xfyun_backend import DEFAULT_CONFIG, AsrError, XfyunServerError, _load_config, _signed_url


TTS_URL = 'wss://tts-api.xfyun.cn/v2/tts'
SAMPLE_RATE = 16000


class XfyunSpeech:
    def __init__(self, config_path=DEFAULT_CONFIG, voice='xiaoyan'):
        self.config_path = Path(config_path).expanduser()
        self.voice = voice

    def play(self, text):
        pcm = self.synthesize(text)
        audio = BytesIO()
        with wave.open(audio, 'wb') as wav:
            wav.setparams((1, 2, SAMPLE_RATE, 0, 'NONE', 'not compressed'))
            wav.writeframes(pcm)
        subprocess.run(['aplay', '-q'], input=audio.getvalue(), check=True,
                       timeout=len(pcm) / (2 * SAMPLE_RATE) + 10)

    def synthesize(self, text):
        try:
            import websocket
        except ImportError:
            raise AsrError('未安装 websocket-client') from None
        config = _load_config(self.config_path)
        config['iat_url'] = TTS_URL
        url = _signed_url(config)
        request = {
            'common': {'app_id': config['appid']},
            'business': {'aue': 'raw', 'auf': 'audio/L16;rate=16000', 'vcn': self.voice,
                         'tte': 'utf8', 'speed': 50},
            'data': {'status': 2, 'text': base64.b64encode(text.encode('utf8')).decode('ascii')},
        }
        audio = bytearray()
        deadline = time.monotonic() + 15
        try:
            with closing(websocket.create_connection(url, timeout=5)) as connection:
                connection.send(json.dumps(request))
                while True:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise AsrError('讯飞合成超时')
                    connection.settimeout(min(5, remaining))
                    reply = json.loads(connection.recv())
                    if reply['code'] != 0:
                        raise XfyunServerError(int(reply['code']))
                    data = reply.get('data') or {}
                    audio.extend(base64.b64decode(data.get('audio', ''), validate=True))
                    if data.get('status') == 2:
                        if not audio or len(audio) % 2:
                            raise AsrError('讯飞返回了无效的 PCM 音频')
                        return bytes(audio)
        except websocket.WebSocketBadStatusException as exc:
            raise XfyunServerError(None, exc.status_code) from None
        except websocket.WebSocketTimeoutException:
            raise AsrError('讯飞合成超时') from None
        except (OSError, websocket.WebSocketException):
            raise AsrError('讯飞合成连接失败') from None
        except (AttributeError, TypeError, ValueError, KeyError):
            raise AsrError('讯飞返回了无效的合成响应') from None
