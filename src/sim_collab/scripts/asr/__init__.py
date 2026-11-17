"""Backend construction for the simulation speech publisher."""

from .base import AsrBackend, AsrError
from .vosk_backend import DEFAULT_MODEL_DIR, VoskBackend


def build_backend(name, model_dir=DEFAULT_MODEL_DIR, mic_device="default", xfyun_config=None):
    name = name.strip().lower()
    if name == "vosk":
        return VoskBackend(model_dir, mic_device)
    if name in ("xfyun", "xun"):
        from .xfyun_backend import XfyunBackend

        return XfyunBackend(mic_device, xfyun_config)
    raise AsrError("未知识别后端 {}，请选择 vosk 或 xfyun".format(name))
