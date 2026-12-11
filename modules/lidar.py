import struct
import threading
import time
from typing import List, Optional

import config
from modules.base import RobotModule

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

PACKET_LEN = 47
HEADER = b"\x54\x2c"
CP2102_VID = 0x10C4
STALE_S = 1.0


def _crc_table() -> List[int]:
    table = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c << 1) ^ 0x4D) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        table.append(c)
    return table


CRC_TABLE = _crc_table()


def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc = CRC_TABLE[(crc ^ b) & 0xFF]
    return crc


def find_lidar_port() -> Optional[str]:
    for p in serial.tools.list_ports.comports():
        if p.vid == CP2102_VID:
            return p.device
    return None


class LidarModule(RobotModule):
    name = "lidar"
    use_thread = True

    def __init__(self, drive):
        super().__init__(drive)
        self._loop = None
        self._info = "запуск…"
        self._last_packet = 0.0
        self._rps = 0.0
        self._building = [0] * 360
        self._last_start = None
        self._scan: Optional[List[int]] = None
        self._scan_time = 0.0
        self.front_distance = float("inf")
        self.nearest_distance = float("inf")
        self._pts_building: list = []
        self._points = None
        self._seq = 0
        self._last_pub = 0.0
        self.scan_event = threading.Event()
        drive.add_safety_filter(self._safety_filter)

    async def start(self) -> None:
        import asyncio
        self._loop = asyncio.get_running_loop()
        await super().start()

    @property
    def blocked(self) -> bool:
        return 0 < config.LIDAR_STOP_DISTANCE and self.front_distance < config.LIDAR_STOP_DISTANCE

    def _safety_filter(self, cmd: str) -> str:
        if cmd == "forward" and self.blocked:
            return "stop"
        return cmd

    def run_thread(self) -> None:
        if serial is None:
            self._info = "не установлен pyserial"
            return
        while self.running:
            port = config.LIDAR_PORT
            if port == "auto":
                port = find_lidar_port()
            if not port:
                self._info = "не найден по USB"
                time.sleep(2)
                continue
            try:
                with serial.Serial(port, config.LIDAR_BAUD, timeout=0.2) as ser:
                    self.log.info("Лидар: порт %s", port)
                    self._info = f"порт {port}, жду данные…"
                    self._read_loop(ser)
            except (serial.SerialException, OSError) as e:
                self._info = f"ошибка порта: {e}"
                self.log.warning("Лидар: %s", e)
            self._mark_lost()
            time.sleep(2)

    def _read_loop(self, ser) -> None:
        buf = bytearray()
        while self.running:
            chunk = ser.read(512)
            if chunk:
                buf += chunk
                self._parse(buf)
            elif time.monotonic() - self._last_packet > 3:
                self._info = "порт открыт, но данных нет (проверьте кабель/питание)"
            if time.monotonic() - self._last_packet > STALE_S:
                self._mark_lost(keep_info=True)

    def _parse(self, buf: bytearray) -> None:
        while True:
            i = buf.find(HEADER)
            if i < 0:
                del buf[:-1]
                return
            if i:
                del buf[:i]
            if len(buf) < PACKET_LEN:
                return
            pkt = bytes(buf[:PACKET_LEN])
            if crc8(pkt[:-1]) != pkt[-1]:
                del buf[:1]
                continue
            del buf[:PACKET_LEN]
            self._handle_packet(pkt)

    def _handle_packet(self, pkt: bytes) -> None:
        speed, start = struct.unpack_from("<HH", pkt, 2)
        end, _ts = struct.unpack_from("<HH", pkt, 42)
        now = time.monotonic()
        self._last_packet = now
        self._rps = speed / 360.0

        if self._last_start is not None and start < self._last_start:
            self._publish(now)
        self._last_start = start

        span = (end + 36000 - start) % 36000
        step = span / 11.0
        for k in range(12):
            dist, conf = struct.unpack_from("<HB", pkt, 6 + 3 * k)
            if dist == 0 or conf < config.LIDAR_MIN_CONFIDENCE:
                continue
            raw = ((start + step * k) / 100.0) % 360.0
            if config.LIDAR_CLOCKWISE:
                rel = raw - config.LIDAR_FRONT_ANGLE
            else:
                rel = config.LIDAR_FRONT_ANGLE - raw
            self._pts_building.append((rel, dist, raw))
            b = int(round(rel)) % 360
            old = self._building[b]
            if old == 0 or dist < old:
                self._building[b] = dist

    def _publish(self, now: float) -> None:
        scan = self._building
        self._building = [0] * 360
        ignore = config.LIDAR_IGNORE_CLOSER * 1000
        half = config.LIDAR_FRONT_HALF_ANGLE
        front = [d for i, d in enumerate(scan)
                 if d and d >= ignore and (i <= half or i >= 360 - half)]
        allv = [d for d in scan if d and d >= ignore]
        was_blocked = self.blocked
        self.front_distance = min(front) / 1000 if front else float("inf")
        self.nearest_distance = min(allv) / 1000 if allv else float("inf")
        self._scan = scan
        self._scan_time = now
        period = now - self._last_pub
        if not 0.05 < period < 0.5:
            period = 1.0 / self._rps if self._rps > 1 else 0.17
        self._last_pub = now
        self._seq += 1
        self._points = (self._seq, now, period, self._pts_building)
        self._pts_building = []
        self.scan_event.set()
        self._info = f"{self._rps:.1f} об/с"
        if self._loop is not None and (self.blocked or was_blocked):
            self._loop.call_soon_threadsafe(self.drive.reapply)

    def points(self):
        return self._points if self.fresh() else None

    def _mark_lost(self, keep_info: bool = False) -> None:
        self._scan = None
        self._points = None
        self._pts_building = []
        self.front_distance = float("inf")
        self.nearest_distance = float("inf")
        if not keep_info:
            self._info = "нет связи"

    def fresh(self) -> bool:
        return self._scan is not None and time.monotonic() - self._scan_time < STALE_S

    def status(self) -> dict:
        return {"ok": self.fresh(), "info": self._info}

    def ui_data(self) -> dict:
        def m(x):
            return None if x == float("inf") else round(x, 2)
        return {
            "scan": self._scan if self.fresh() else None,
            "front": m(self.front_distance) if self.fresh() else None,
            "nearest": m(self.nearest_distance) if self.fresh() else None,
            "blocked": self.blocked,
            "stop_distance": config.LIDAR_STOP_DISTANCE,
            "nose": getattr(config, "LIDAR_TO_NOSE", 0.15),
            "front_half_angle": config.LIDAR_FRONT_HALF_ANGLE,
        }
