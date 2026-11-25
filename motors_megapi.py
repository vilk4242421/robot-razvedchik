import logging
import struct
import threading
import time
from typing import Optional

import config
from motors import BaseMotorDriver

log = logging.getLogger("megapi")

try:
    import serial
    import serial.tools.list_ports
    _HAS_SERIAL = True
except ImportError:
    serial = None
    _HAS_SERIAL = False

KEEPALIVE_S = 0.2
RECONNECT_S = 2.0
BOOT_WAIT_S = 3.0
CH340_VID = 0x1A86

STOCK_REPLY = b"\xff\x55\r\n"


def find_megapi_port() -> Optional[str]:
    for p in serial.tools.list_ports.comports():
        if p.vid == CH340_VID:
            return p.device
    return None


def _stock_one(slot: int, pwm: int) -> bytes:
    return bytes([0xFF, 0x55, 0x07, 0x00, 0x02, 62, 0x03, slot]) + struct.pack("<h", pwm)


def stock_packet(left: int, right: int) -> bytes:
    left_slot, right_slot = config.MEGAPI_SLOTS
    return _stock_one(left_slot, left) + _stock_one(right_slot, -right)


class MegaPiDriver(BaseMotorDriver):
    def __init__(self):
        self._lock = threading.Lock()
        self._ser = None
        self.firmware = None
        self._left = 0
        self._right = 0
        self._running = True
        self._last_try = 0.0

        if not _HAS_SERIAL:
            log.warning("pyserial не установлен — MOCK-режим (pip install pyserial)")
            return

        self._connect()
        self._thread = threading.Thread(target=self._keepalive_loop, name="megapi", daemon=True)
        self._thread.start()

    def _connect(self) -> None:
        self._last_try = time.monotonic()
        port = config.MEGAPI_PORT
        if port == "auto":
            port = find_megapi_port()
            if port is None:
                log.warning("MegaPi не найдена по USB — пробую снова каждые %.0f с", RECONNECT_S)
                return
        try:
            ser = serial.Serial(port, config.MEGAPI_BAUD, timeout=0.1, write_timeout=0.5)
        except (serial.SerialException, OSError) as e:
            log.warning("Не удалось открыть %s: %s", port, e)
            return

        wanted = config.MEGAPI_FIRMWARE
        seen = b""
        deadline = time.monotonic() + BOOT_WAIT_S
        while time.monotonic() < deadline:
            seen += ser.read(64)
            if b"READY" in seen:
                break
            if wanted == "stock" and time.monotonic() > deadline - 0.2:
                break
        fw = wanted
        if wanted == "auto":
            fw = "custom" if b"READY" in seen else "stock"
        elif wanted == "custom" and b"READY" not in seen:
            log.warning("Ждали нашу прошивку, но READY нет — залита ли она? Продолжаю.")

        if fw == "stock":
            ser.reset_input_buffer()
            try:
                ser.write(stock_packet(0, 0))
                reply = ser.read(16)
            except (serial.SerialException, OSError) as e:
                log.warning("Ошибка связи с %s: %s", port, e)
                ser.close()
                return
            if STOCK_REPLY in reply:
                log.info("MegaPi подключена: %s, заводская прошивка (ответила)", port)
            else:
                log.warning("MegaPi на %s не ответила на команду заводской прошивки. "
                            "Возможно, на плате другая прошивка — запустите "
                            "tools/check_megapi.py или залейте нашу из firmware/ (см. README).", port)
        else:
            log.info("MegaPi подключена: %s, наша прошивка (READY)", port)

        ser.reset_input_buffer()
        with self._lock:
            self.firmware = fw
            self._ser = ser
            self._send_locked()

    def _packet(self) -> bytes:
        if self.firmware == "custom":
            return f"M {self._left} {self._right}\n".encode()
        return stock_packet(self._left, self._right)

    def _stop_packet(self) -> bytes:
        return b"S\n" if self.firmware == "custom" else stock_packet(0, 0)

    def _send_locked(self) -> None:
        if self._ser is None:
            return
        try:
            self._ser.write(self._packet())
        except (serial.SerialException, OSError) as e:
            log.error("Связь с MegaPi потеряна: %s", e)
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None

    def _keepalive_loop(self) -> None:
        while self._running:
            time.sleep(KEEPALIVE_S)
            if self._ser is None:
                if time.monotonic() - self._last_try >= RECONNECT_S:
                    self._connect()
                continue
            with self._lock:
                self._send_locked()
                try:
                    if self._ser and self._ser.in_waiting:
                        self._ser.reset_input_buffer()
                except (serial.SerialException, OSError):
                    pass

    @staticmethod
    def _to_pwm(percent: float, inverted: bool) -> int:
        percent = max(-100.0, min(100.0, float(percent)))
        if inverted:
            percent = -percent
        return int(round(percent * 255 / 100))

    def set_speeds(self, left: float, right: float) -> None:
        with self._lock:
            self._left = self._to_pwm(left, config.LEFT_INVERTED)
            self._right = self._to_pwm(right, config.RIGHT_INVERTED)
            if self._ser is None:
                log.debug("[MOCK] left=%d right=%d", self._left, self._right)
            self._send_locked()

    def status(self) -> dict:
        if not _HAS_SERIAL:
            return {"ok": False, "info": "не установлен pyserial"}
        ser = self._ser
        if ser is None:
            return {"ok": False, "info": "не найдена по USB"}
        fw = {"stock": "заводская прошивка", "custom": "наша прошивка"}.get(self.firmware, "")
        return {"ok": True, "info": f"{ser.port}, {fw}"}

    def cleanup(self) -> None:
        self._running = False
        with self._lock:
            self._left = self._right = 0
            if self._ser is not None:
                try:
                    self._ser.write(self._stop_packet())
                    self._ser.flush()
                    self._ser.close()
                except (serial.SerialException, OSError):
                    pass
                self._ser = None
