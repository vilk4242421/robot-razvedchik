import threading
import time
from typing import Optional, Tuple

import config
from modules.base import RobotModule

FRESH_S = 3.0
RECONNECT_S = 5.0


def _content_type(data: bytes) -> str:
    if data[:2] == b"\xff\xd8":
        return "image/jpeg"
    if data[:4] == b"\x89PNG":
        return "image/png"
    if data[:4] == b"RIFF":
        return "image/webp"
    return "application/octet-stream"


class CameraModule(RobotModule):
    name = "camera"
    use_thread = True

    def __init__(self, drive):
        super().__init__(drive)
        self._lock = threading.Lock()
        self._frame: Optional[bytes] = None
        self._ctype = "image/jpeg"
        self._frame_time = 0.0
        self._frame_id = 0
        self._fps = 0.0
        self._fps_count = 0
        self._fps_t0 = time.monotonic()
        self._info = "запуск…"
        self._warned_type = False

    def _on_image(self, values) -> None:
        try:
            data = bytes(values[1].value)
        except Exception as e:
            self.log.debug("Странный кадр: %s", e)
            return
        if not data:
            return
        ctype = _content_type(data)
        if ctype == "application/octet-stream" and not self._warned_type:
            self.log.warning("Камера прислала кадр неизвестного формата (%d байт)", len(data))
            self._warned_type = True
        now = time.monotonic()
        with self._lock:
            self._frame = data
            self._ctype = ctype
            self._frame_time = now
            self._frame_id += 1
            self._fps_count += 1
            if now - self._fps_t0 >= 2.0:
                self._fps = self._fps_count / (now - self._fps_t0)
                self._fps_count = 0
                self._fps_t0 = now

    def run_thread(self) -> None:
        try:
            import motorcortex
        except ImportError:
            self._info = "не установлена библиотека: pip install motorcortex-python"
            self.log.warning("Камера: %s", self._info)
            return

        while self.running:
            req = sub = None
            try:
                self._info = f"подключаюсь к {config.CAMERA_URL}…"
                kwargs = dict(timeout_ms=2000, login=config.CAMERA_LOGIN,
                              password=config.CAMERA_PASSWORD)
                if config.CAMERA_CERT:
                    kwargs["certificate"] = config.CAMERA_CERT
                req, sub = motorcortex.connect(config.CAMERA_URL, motorcortex.MessageTypes(),
                                               motorcortex.ParameterTree(), **kwargs)
                subscription = sub.subscribe(
                    ["root/Comm_task/utilization_max", "root/Processing/image"],
                    "robot_camera", config.CAMERA_FRQ_DIVIDER)
                subscription.get()
                subscription.notify(self._on_image)
                self.log.info("Камера подключена: %s", config.CAMERA_URL)
                self._info = "подключена, жду кадры…"

                started = time.monotonic()
                while self.running:
                    time.sleep(1)
                    if self.fresh():
                        self._info = f"{self._fps:.0f} кадр/с"
                    elif time.monotonic() - max(self._frame_time, started) > 10:
                        self._info = "кадры не приходят, переподключаюсь"
                        break
            except Exception as e:
                self._info = "нет связи с камерой"
                self.log.warning("Камера: %s: %s", type(e).__name__, e)
            finally:
                for c in (sub, req):
                    try:
                        if c is not None:
                            c.close()
                    except Exception:
                        pass
            if self.running:
                time.sleep(RECONNECT_S)

    def fresh(self) -> bool:
        return self._frame is not None and time.monotonic() - self._frame_time < FRESH_S

    def latest(self) -> Optional[Tuple[int, bytes, str]]:
        with self._lock:
            if not self.fresh():
                return None
            return self._frame_id, self._frame, self._ctype

    def status(self) -> dict:
        return {"ok": self.fresh(), "info": self._info}
