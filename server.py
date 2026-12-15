import asyncio
import json
import os
import logging
import math
import re
import subprocess
import threading
import time
from contextlib import asynccontextmanager
from pathlib import Path

import uvicorn
from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, HTMLResponse, JSONResponse, RedirectResponse, Response, StreamingResponse

import config
from modules.marks import Marks
from modules.report import Report
from drive import DriveController
from motors import create_motor_driver

logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)-7s %(message)s")
log = logging.getLogger("server")

BASE_DIR = Path(__file__).resolve().parent
USB_DIR = Path("/mnt/robot-data")


def _data_dir():
    if os.path.ismount(USB_DIR):
        d = USB_DIR / "robot"
        try:
            d.mkdir(parents=True, exist_ok=True)
            return d
        except OSError:
            pass
    return BASE_DIR


DATA_DIR = _data_dir()


def storage_state():
    ro = False
    try:
        for ln in open("/proc/mounts", encoding="utf-8"):
            f = ln.split()
            if len(f) > 2 and f[1] == "/":
                ro = f[2] == "overlay"
    except OSError:
        pass
    usb = DATA_DIR != BASE_DIR and os.path.ismount(USB_DIR)
    free = None
    if usb:
        try:
            st = os.statvfs(USB_DIR)
            free = round(st.f_bavail * st.f_frsize / 1e9, 1)
        except OSError:
            pass
    return {"ro": ro, "usb": usb, "free": free}
TELEMETRY_PERIOD = 0.2

drive: DriveController = None
modules: dict = {}
marks = Marks()
report = Report()
night_mode = False


def build_modules(drive_ctl: DriveController) -> dict:
    mods = {}
    if config.ENABLE_LIDAR:
        from modules.lidar import LidarModule
        mods["lidar"] = LidarModule(drive_ctl)
        if getattr(config, "ENABLE_NAV", True):
            from modules.nav import NavModule
            mods["nav"] = NavModule(drive_ctl, mods["lidar"])
    if config.ENABLE_CAMERA:
        from modules.camera import CameraModule
        mods["camera"] = CameraModule(drive_ctl)
    if getattr(config, "ENABLE_GAMEPAD", True):
        from modules.gamepad import GamepadModule
        mods["gamepad"] = GamepadModule(drive_ctl, handle_command)
    return mods


_ip_cache = {"t": 0.0, "ips": []}


def robot_addresses():
    now = time.monotonic()
    if now - _ip_cache["t"] > 10:
        try:
            out = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=2).stdout
            _ip_cache["ips"] = [ip for ip in out.split() if "." in ip]
        except (OSError, subprocess.SubprocessError):
            _ip_cache["ips"] = []
        _ip_cache["t"] = now
    return _ip_cache["ips"]


CPU_TEMP_FILE = "/sys/class/thermal/thermal_zone0/temp"
_temp_cache = {"t": 0.0, "c": None}


def cpu_temp():
    now = time.monotonic()
    if now - _temp_cache["t"] > 2:
        _temp_cache["t"] = now
        try:
            with open(CPU_TEMP_FILE) as f:
                _temp_cache["c"] = round(int(f.read().strip()) / 1000)
        except (OSError, ValueError):
            _temp_cache["c"] = None
    return _temp_cache["c"]


def telemetry() -> dict:
    devices = {"megapi": drive.motors.status()}
    for name in ("camera", "lidar"):
        m = modules.get(name)
        devices[name] = m.status() if m else {"ok": False, "info": "выключен в config.py"}
    pad = modules.get("gamepad")
    devices["gamepad"] = pad.status() if pad else {"ok": False, "info": ""}
    devices["mic"] = audio.status()
    lidar = modules.get("lidar")
    nav = modules.get("nav")
    return {
        "type": "telemetry",
        "state": drive.current,
        "quiet": drive.quiet,
        "power_err": power_err,
        "devices": devices,
        "lidar": lidar.ui_data() if lidar else None,
        "nav": nav.ui_data() if nav else None,
        "marks": marks.ui_data(),
        "snaps": report.snap_ui(),
        "addresses": robot_addresses(),
        "temp": cpu_temp(),
        "compass_set": (DATA_DIR / "compass.json").exists(),
        "snd": audio.ui(),
        "alert": alert,
        "port": config.PORT,
        "storage": storage_state(),
        "mission": {"n": mis_load()["cur"], "ask": mission_ask},
    }


def robot_pose():
    nav = modules.get("nav")
    if nav is None or not nav.ready():
        return None
    p = nav._pose_now(time.monotonic())
    if p is None:
        return None
    hdg = (nav.compass_c - math.degrees(p[2])) % 360.0
    return p[0], p[1], hdg


async def sample_path():
    was_blocked = False
    blocked_t = 0.0
    while True:
        await asyncio.sleep(0.5)
        try:
            p = robot_pose()
            if p is not None:
                report.sample(p[0], p[1])
            lidar = modules.get("lidar")
            blk = bool(lidar and getattr(lidar, "blocked", False))
            if blk and not was_blocked and time.monotonic() - blocked_t > 5:
                blocked_t = time.monotonic()
                journal("stop", "Остановка перед препятствием")
            was_blocked = blk
        except Exception as e:
            log.debug("путь: %s", e)


DIR8 = ["С", "СВ", "В", "ЮВ", "Ю", "ЮЗ", "З", "СЗ"]
FONT_PATHS = ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf")


def _az_text(deg):
    deg = round(deg) % 360
    return f"{DIR8[round(deg / 45) % 8]}, азимут {deg}°"


def _m(v):
    return f"{v:.1f}".replace(".", ",") + " м"


def stamp_lines(n, x, y, hdg, t):
    nav = modules.get("nav")
    north = getattr(nav, "compass_c", None) if nav is not None else None
    have_compass = north is not None and (DATA_DIR / "compass.json").exists()
    l1 = f"РОБОТ-РАЗВЕДЧИК   Снимок С{n}   " + time.strftime("%d.%m.%Y %H:%M:%S", t)
    parts = []
    if have_compass and hdg is not None:
        parts.append("камера: " + _az_text(hdg))
    if x is not None:
        d = math.hypot(x, y)
        if d < 0.3:
            parts.append("у базы")
        elif have_compass:
            b = math.radians(north - math.degrees(math.atan2(y, x)))
            parts.append("от базы " + _m(d) + ", " + _az_text(math.degrees(b)))
            g = _base_geo()
            if g:
                nn, ee = d * math.cos(b), d * math.sin(b)
                lat = g[0] + nn / 111320
                lon = g[1] + ee / (111320 * math.cos(math.radians(g[0])))
                parts.append(f"{lat:.6f}, {lon:.6f}")
        else:
            parts.append("от базы " + _m(d))
    return l1, "   ".join(parts)


def _stamped(jpeg, lines):
    try:
        from io import BytesIO
        from PIL import Image, ImageDraw, ImageFont
    except ImportError:
        return None
    font_file = next((f for f in FONT_PATHS if Path(f).exists()), None)
    if not font_file:
        return None
    im = Image.open(BytesIO(jpeg)).convert("RGB")
    if config_rotate() == 180:
        im = im.rotate(180)
    w, h = im.size
    size = max(11, w // 48)
    font = ImageFont.truetype(font_file, size)
    pad = size // 2
    bar = (size + pad) * len([ln for ln in lines if ln]) + pad
    out = Image.new("RGB", (w, h + bar), (10, 14, 22))
    out.paste(im, (0, 0))
    dr = ImageDraw.Draw(out)
    yy = h + pad
    for k, ln in enumerate(ln for ln in lines if ln):
        dr.text((pad, yy), ln, font=font, fill=(255, 210, 80) if k == 0 else (230, 235, 245))
        yy += size + pad
    buf = BytesIO()
    out.save(buf, "JPEG", quality=90)
    return buf.getvalue()


def save_photo(jpeg, n, ts_ms, x=None, y=None, hdg=None):
    d = ARCH["photo"][0]
    d.mkdir(parents=True, exist_ok=True)
    t = time.gmtime(ts_ms / 1000) if ts_ms else time.localtime()
    base = "foto_" + time.strftime("%Y-%m-%d_%H-%M-%S", t)
    name = base + ".jpg"
    k = 2
    while (d / name).exists():
        name = f"{base}_{k}.jpg"
        k += 1
    data = None
    try:
        data = _stamped(jpeg, stamp_lines(n, x, y, hdg, t))
    except Exception as e:
        log.warning("штамп на фото не получился: %s", e)
    (d / name).write_bytes(data if data else _jpeg_rotated(jpeg))
    notes = _arch_notes(d)
    notes[name] = f"Снимок С{n}"
    _arch_notes_save(d, notes)
    mis_tag("photo", name)


def _night_jpeg(jpeg):
    try:
        from io import BytesIO
        from PIL import Image, ImageOps
        im = ImageOps.autocontrast(ImageOps.grayscale(Image.open(BytesIO(jpeg))), cutoff=1)
        buf = BytesIO()
        im.convert("RGB").save(buf, "JPEG", quality=90)
        return buf.getvalue()
    except Exception as e:
        log.warning("ночной снимок не получился: %s", e)
        return jpeg


def take_snap(ts_ms=None) -> dict:
    cam = modules.get("camera")
    item = cam.latest() if cam is not None else None
    if item is None:
        return {"type": "snap", "ok": False, "text": "Камера не показывает, снимать нечего"}
    if night_mode:
        item = (item[0], _night_jpeg(item[1])) + tuple(item[2:])
    p = robot_pose()
    x, y, hdg = (round(p[0], 2), round(p[1], 2), round(p[2])) if p else (None, None, None)
    n = report.add_snap(item[1], x, y, hdg)
    report.log("snap", f"Снимок С{n}", x, y)
    try:
        save_photo(item[1], n, ts_ms, x, y, hdg)
    except OSError as e:
        log.warning("фото не сохранилось: %s", e)
        return {"type": "snap", "ok": True, "text": f"Снимок {n} в донесении, но файл не сохранился"}
    return {"type": "snap", "ok": True, "text": f"Снимок {n} сохранён на роботе и добавлен в донесение"}


from modules.audio import AudioHub
audio = AudioHub()

SETTINGS_FILE = DATA_DIR / "settings.json"
alert = {"n": 0, "text": ""}


def settings_load():
    try:
        return json.loads(SETTINGS_FILE.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def settings_save(**kw):
    d = settings_load()
    d.update(kw)
    try:
        SETTINGS_FILE.write_text(json.dumps(d), encoding="utf-8")
    except OSError as e:
        log.warning("настройки не сохранились: %s", e)


def raise_alert(text):
    alert["n"] += 1
    alert["text"] = text


def journal(kind, text, with_pose=True):
    p = robot_pose() if with_pose else None
    report.log(kind, text, p[0] if p else None, p[1] if p else None)


def on_motion(wx, wy, dist):
    n = marks.add(wx, wy, "Движение")
    report.log("motion", f"Замечено движение в {dist:.1f} м, метка {n}".replace(".", ","), wx, wy)
    raise_alert(f"Замечено движение, метка {n}")


def on_faced(wx, wy):
    res = take_snap()
    if res.get("ok"):
        journal("info", "Повернулся камерой к движению и сфотографировал")


def on_loud(db):
    asyncio.run_coroutine_threadsafe(_on_loud(db), audio.loop)


async def _on_loud(db):
    nav = modules.get("nav")
    if time.monotonic() - getattr(drive, "changed_at", 0.0) < 1.2:
        return
    exploring = nav is not None and nav.exploring
    p = robot_pose()
    if exploring and p is not None:
        n = marks.add(p[0], p[1], "Звук")
        report.log("sound", f"Громкий звук ({db:.0f} дБ по шкале микрофона), метка {n}", p[0], p[1])
        take_snap()
        raise_alert(f"Громкий звук, метка {n}")
        nav.threat()
    else:
        report.log("sound", f"Громкий звук ({db:.0f} дБ по шкале микрофона)", p[0] if p else None, p[1] if p else None)
        raise_alert("Громкий звук")


def on_nav_event(text, bad):
    journal("nav", "Автопилот: " + text)


@asynccontextmanager
async def lifespan(app: FastAPI):
    global drive, modules
    drive = DriveController(create_motor_driver())
    drive.start()
    modules = build_modules(drive)
    for m in modules.values():
        await m.start()
    audio.thr = float(settings_load().get("snd_thr", -20.0))
    audio.nr = bool(settings_load().get("snd_nr", True))
    global night_mode
    night_mode = bool(settings_load().get("night", False))
    audio.state = lambda: "still" if drive.current == "stop" else ("turn" if drive.current in ("left", "right") else "move")
    audio.on_loud = on_loud
    audio.start(asyncio.get_running_loop())
    nav = modules.get("nav")
    if nav is not None:
        nav.on_motion = on_motion
        nav.on_faced = on_faced
        nav.on_event = on_nav_event
    sampler = asyncio.create_task(sample_path())
    log.info("Робот готов: http://%s:%d", (robot_addresses() or ["<IP>"])[0], config.PORT)
    try:
        yield
    finally:
        sampler.cancel()
        audio.stop()
        for m in modules.values():
            await m.stop()
        await drive.shutdown()
        log.info("Остановлено")


app = FastAPI(lifespan=lifespan)


DEFAULT_PASSWORD = "razvedka"
AUTH_COOKIE = "robot_auth"
AUTH_FILE = DATA_DIR / "auth_secret.txt"
LOGIN_HTML = BASE_DIR / "static" / "login.html"
_login_fails: dict = {}


def site_password() -> str:
    return str(getattr(config, "SITE_PASSWORD", DEFAULT_PASSWORD) or "")


def _auth_secret() -> bytes:
    import secrets
    try:
        key = AUTH_FILE.read_text().strip()
        if len(key) >= 32:
            return key.encode()
    except OSError:
        pass
    key = secrets.token_hex(32)
    try:
        AUTH_FILE.write_text(key)
    except OSError:
        pass
    return key.encode()


def auth_token() -> str:
    import hashlib
    import hmac
    return hmac.new(_auth_secret(), site_password().encode(), hashlib.sha256).hexdigest()


def authorized(cookies) -> bool:
    import hmac
    if not site_password():
        return True
    return hmac.compare_digest(cookies.get(AUTH_COOKIE, ""), auth_token())


OPEN_PATHS = ("/login", "/logout")


@app.middleware("http")
async def check_password(request: Request, call_next):
    path = request.url.path
    if path in OPEN_PATHS or (path.startswith("/api/dl/") and request.method == "GET") \
            or authorized(request.cookies):
        return await call_next(request)
    if path in ("/", "/recs") or path.endswith(".html"):
        return RedirectResponse("/login", status_code=303)
    return JSONResponse({"error": "нужен пароль"}, status_code=401)


@app.get("/login")
async def login_page():
    if not site_password():
        return RedirectResponse("/", status_code=303)
    return FileResponse(LOGIN_HTML, headers={"Cache-Control": "no-cache"})


@app.post("/login")
async def login(request: Request):
    from urllib.parse import parse_qs
    ip = request.client.host if request.client else "?"
    fails, last = _login_fails.get(ip, (0, 0.0))
    if fails >= 5 and time.monotonic() - last < 30:
        return HTMLResponse(LOGIN_HTML.read_text(encoding="utf-8").replace(
            "<!--MSG-->", "Слишком много попыток. Подождите 30 секунд."), status_code=429)
    form = parse_qs((await request.body()).decode("utf-8", "replace"))
    pw = (form.get("password") or [""])[0]
    import hmac
    if not hmac.compare_digest(pw.encode(), site_password().encode()):
        _login_fails[ip] = (fails + 1, time.monotonic())
        log.warning("Неверный пароль с %s", ip)
        return HTMLResponse(LOGIN_HTML.read_text(encoding="utf-8").replace(
            "<!--MSG-->", "Неверный пароль"), status_code=401)
    _login_fails.pop(ip, None)
    resp = RedirectResponse("/", status_code=303)
    keep = (form.get("remember") or [""])[0] == "1"
    resp.set_cookie(AUTH_COOKIE, auth_token(), max_age=(60 * 60 * 24 * 60) if keep else None,
                    httponly=True, samesite="lax")
    return resp


@app.get("/logout")
async def logout():
    resp = RedirectResponse("/login", status_code=303)
    resp.delete_cookie(AUTH_COOKIE)
    return resp


@app.get("/")
async def index():
    return FileResponse(BASE_DIR / "static" / "index.html",
                        headers={"Cache-Control": "no-cache"})


@app.get("/api/status")
async def status():
    return JSONResponse(telemetry())


@app.get("/api/map")
async def map_image():
    nav = modules.get("nav")
    data = nav.map_data() if nav else None
    return JSONResponse(data or {"v": -1}, headers={"Cache-Control": "no-store"})


DL_DIR = Path.home() / ".cache" / "robot-downloads"
DL_KEEP = 30 * 60
DL_MAX = 800 * 1024 * 1024
_downloads: dict = {}


def _dl_cleanup() -> None:
    now = time.time()
    try:
        files = list(DL_DIR.iterdir())
    except OSError:
        files = []
    for path in files:
        try:
            if now - path.stat().st_mtime > DL_KEEP:
                path.unlink()
        except OSError:
            pass
    for token, (path, _n, _t) in list(_downloads.items()):
        if not path.exists():
            del _downloads[token]


@app.post("/api/dl")
async def dl_upload(request: Request, name: str = "file"):
    import secrets
    _dl_cleanup()
    DL_DIR.mkdir(parents=True, exist_ok=True)
    token = secrets.token_hex(8)
    path = DL_DIR / token
    size = 0
    try:
        with open(path, "wb") as f:
            async for chunk in request.stream():
                size += len(chunk)
                if size > DL_MAX:
                    raise ValueError("слишком большой файл")
                f.write(chunk)
    except (OSError, ValueError) as e:
        path.unlink(missing_ok=True)
        return JSONResponse({"error": str(e)}, status_code=413)
    safe = "".join(c for c in name if c not in '/\\:*?"<>|').strip() or "file"
    _downloads[token] = (path, safe, request.headers.get("content-type", "application/octet-stream"))
    return JSONResponse({"url": f"/api/dl/{token}"})


@app.get("/api/dl/{token}")
async def dl_get(token: str):
    item = _downloads.get(token)
    if not item or not item[0].exists():
        return JSONResponse({"error": "файл уже удалён"}, status_code=404)
    path, name, ctype = item
    return FileResponse(path, media_type=ctype, filename=name)


@app.post("/api/snap_del")
async def snap_del(n: int = 0):
    report.del_snap(n)
    return JSONResponse({"ok": True})


@app.post("/api/report_clear")
async def report_clear():
    report.reset()
    return JSONResponse({"ok": True})


@app.get("/api/report")
async def report_data(since: int = 0):
    nav = modules.get("nav")
    d = report.data(since)
    d["marks"] = marks.ui_data()
    d["marks_t"] = {str(m["n"]): round(m.get("t", 0), 1) for m in marks.items.values()}
    d["temp"] = cpu_temp()
    d["north"] = round(nav.compass_c, 1) if nav is not None and getattr(nav, "compass_c", None) is not None else None
    d["compass_set"] = (DATA_DIR / "compass.json").exists()
    d["base_geo"] = _base_geo()
    p = robot_pose()
    d["pose"] = [round(p[0], 2), round(p[1], 2), round(p[2])] if p else None
    d["devices"] = {"megapi": drive.motors.status()}
    for name in ("camera", "lidar"):
        m = modules.get(name)
        d["devices"][name] = m.status() if m else {"ok": False, "info": "выключен"}
    return JSONResponse(d)


@app.get("/frame")
async def frame(after: int = 0):
    cam = modules.get("camera")
    if cam is None:
        return JSONResponse({"error": "камера выключена в config.py"}, status_code=404)
    end = time.monotonic() + 2.0
    while time.monotonic() < end:
        item = cam.latest()
        if item is not None and item[0] != after:
            fid, data, ctype = item
            return Response(data, media_type=ctype,
                            headers={"X-Frame": str(fid), "X-Max-Fps": str(config.CAMERA_MAX_FPS),
                                     "Cache-Control": "no-store"})
        await asyncio.sleep(0.01)
    return Response(status_code=204, headers={"Cache-Control": "no-store"})


clients = 0
power_err = ""


_clock_lock = threading.Lock()


def sync_clock(ms_text: str) -> None:
    try:
        target = int(ms_text) / 1000
    except ValueError:
        return
    if not 1.7e9 < target < 4.0e9:
        return
    dt = target - time.time()
    if abs(dt) < 30:
        return

    def run():
        if not _clock_lock.acquire(blocking=False):
            return
        try:
            before = time.time()
            r = subprocess.run(["sudo", "-n", "date", "-u", "-s", "@%d" % int(target + (time.time() - before))],
                               capture_output=True, text=True, timeout=10)
            if r.returncode == 0:
                report.shift_time(time.time() - before)
                marks.shift_time(time.time() - before)
                log.info("Время на роботе поправлено по сайту на %+.0f с", dt)
            else:
                log.warning("Не получилось поставить время: %s", (r.stderr or r.stdout).strip())
        except (OSError, subprocess.SubprocessError) as e:
            log.warning("Не получилось поставить время: %s", e)
        finally:
            _clock_lock.release()

    threading.Thread(target=run, daemon=True).start()


def power_off() -> None:
    global power_err
    import threading

    def run():
        global power_err
        time.sleep(1.0)
        for cmd in (["sudo", "-n", "systemctl", "poweroff"], ["systemctl", "poweroff"]):
            try:
                r = subprocess.run(cmd, capture_output=True, text=True, timeout=15)
                if r.returncode == 0:
                    return
                log.warning("Выключение %s: %s", " ".join(cmd), (r.stderr or r.stdout).strip())
            except (OSError, subprocess.SubprocessError) as e:
                log.warning("Выключение %s: %s", " ".join(cmd), e)
        power_err = "Нет прав на выключение."

    log.info("Выключаю Raspberry по кнопке с сайта")
    power_err = ""
    threading.Thread(target=run, daemon=True).start()


PAD_MIN = 25


def pad_to_tracks(x: float, y: float, turbo: bool):
    x = max(-1.0, min(1.0, x)); y = max(-1.0, min(1.0, y))
    left, right = y + 0.8 * x, y - 0.8 * x
    m = max(1.0, abs(left), abs(right))
    top = 100.0 if turbo else float(config.DRIVE_SPEED)

    def scale(v):
        v /= m
        if abs(v) < 0.05:
            return 0.0
        return (PAD_MIN + (top - PAD_MIN) * abs(v)) * (1 if v > 0 else -1)
    return scale(left), scale(right)


def handle_command(msg: str) -> str:
    nav = modules.get("nav")
    word = msg.split(" ", 1)[0]
    if word in ("mark_add", "mark_del"):
        try:
            parts = msg.split()
            if word == "mark_add":
                n = marks.add(float(parts[1]), float(parts[2]))
                report.log("mark", f"Поставлена метка {n}", float(parts[1]), float(parts[2]))
            else:
                if marks.items.pop(int(parts[1]), None) is not None:
                    report.log("mark", f"Удалена метка {int(parts[1])}")
        except (ValueError, IndexError):
            pass
        return drive.current
    if word == "poweroff":
        if nav is not None:
            nav.cancel()
        drive.stop()
        power_off()
        return drive.current
    if word == "snd_thr":
        try:
            v = max(-60.0, min(0.0, float(msg.split()[1])))
            audio.thr = v
            settings_save(snd_thr=v)
        except (ValueError, IndexError):
            pass
        return drive.current
    if word == "night":
        global night_mode
        night_mode = msg.strip().endswith("1")
        settings_save(night=night_mode)
        return drive.current
    if word == "snd_nr":
        audio.nr = msg.strip().endswith("1")
        settings_save(snd_nr=audio.nr)
        return drive.current
    if word == "quiet":
        drive.set_quiet(msg.endswith("1"))
        return drive.current
    if word == "pad":
        try:
            _, x, y, t = msg.split()
            left, right = pad_to_tracks(float(x), float(y), t == "1")
        except ValueError:
            return drive.current
        if nav is not None:
            nav.cancel()
        return drive.auto(left, right)
    if word in ("goto", "home", "explore", "explore_go", "nav_stop", "map_reset", "north"):
        if nav is None:
            return drive.current
        if word == "goto":
            try:
                _, x, y = msg.split()
                nav.goto(float(x), float(y))
                journal("nav", "Едет в точку на карте")
            except ValueError:
                pass
        elif word == "home":
            nav.go_home()
            journal("nav", "Возвращается на базу")
        elif word == "explore":
            nav.explore()
            if nav.exploring:
                journal("nav", "Начата разведка с охраной")
        elif word == "explore_go":
            if nav.resume():
                journal("nav", "Оператор: продолжить разведку")
        elif word == "north":
            nav.set_north()
            journal("info", "Настроен компас")
        elif word == "nav_stop":
            if nav.goal is not None:
                journal("nav", "Автопилот остановлен оператором")
            nav.cancel()
        else:
            nav.reset_map()
            marks.clear()
            report.reset()
            journal("info", "Начата новая карта", with_pose=False)
        return drive.current
    if nav is not None:
        nav.cancel()
    return drive.command(msg)


@app.websocket("/ws_audio")
async def ws_audio(ws: WebSocket):
    if not authorized(ws.cookies):
        await ws.close(code=4401)
        return
    await ws.accept()
    q = audio.subscribe()
    try:
        while True:
            try:
                data = await asyncio.wait_for(q.get(), 2)
            except asyncio.TimeoutError:
                data = b""
            await ws.send_bytes(data)
    except (WebSocketDisconnect, RuntimeError, OSError):
        pass
    finally:
        audio.unsubscribe(q)


@app.websocket("/ws")
async def ws_control(ws: WebSocket):
    global clients
    if not authorized(ws.cookies):
        await ws.close(code=4401)
        return
    await ws.accept()
    clients += 1
    journal("link", "Оператор подключился", with_pose=False)
    log.info("Пульт подключён: %s", ws.client)

    send_lock = asyncio.Lock()

    async def send(obj) -> None:
        async with send_lock:
            await ws.send_text(json.dumps(obj))

    async def push_telemetry():
        try:
            while True:
                await send(telemetry())
                await asyncio.sleep(TELEMETRY_PERIOD)
        except Exception:
            pass

    pusher = asyncio.create_task(push_telemetry())
    try:
        while True:
            raw = (await ws.receive_text()).strip()
            msg = raw.lower()
            if msg.startswith("time "):
                sync_clock(msg[5:30])
                continue
            if msg.startswith("ping "):
                await send({"type": "pong", "t": msg[5:40]})
                continue
            if msg == "snap" or msg.startswith("snap "):
                try:
                    parts = msg.split()
                    ts = int(parts[1]) if len(parts) > 1 else None
                    if ts is not None and len(parts) > 2:
                        ts -= int(parts[2]) * 60000
                except ValueError:
                    ts = None
                await send(take_snap(ts))
                continue
            if msg.startswith("mark_name "):
                parts = raw.split(" ", 2)
                try:
                    m = marks.items.get(int(parts[1]))
                except ValueError:
                    m = None
                if m is not None:
                    m["name"] = " ".join((parts[2] if len(parts) > 2 else "").split())[:30]
                continue
            applied = handle_command(msg)
            await send({"type": "state", "state": applied})
    except (WebSocketDisconnect, RuntimeError):
        pass
    finally:
        pusher.cancel()
        clients -= 1
        journal("link", "Связь с оператором пропала" if clients <= 0 else "Один из операторов отключился", with_pose=False)
        nav = modules.get("nav")
        if nav is not None and clients <= 0:
            nav.cancel()
        if nav is None or nav.goal is None:
            drive.stop()
        log.info("Пульт отключён, стоп")


ARCH = {
    "video": (DATA_DIR / "recordings", (".mp4", ".webm"), 1500 * 1024 * 1024),
    "photo": (DATA_DIR / "photos", (".jpg",), 30 * 1024 * 1024),
    "report": (DATA_DIR / "reports", (".html", ".pdf"), 60 * 1024 * 1024),
    "map": (DATA_DIR / "maps", (".pdf",), 30 * 1024 * 1024),
}
MIS_FILE = DATA_DIR / "missions.json"
mission_ask = True


def mis_load():
    try:
        m = json.loads(MIS_FILE.read_text(encoding="utf-8"))
        m.setdefault("files", {}); m.setdefault("starts", {})
        m["cur"] = int(m.get("cur", 1)); m["seq"] = max(int(m.get("seq", 1)), m["cur"])
        return m
    except (OSError, ValueError, TypeError):
        return {"cur": 1, "seq": 1, "starts": {"1": time.time()}, "files": {}}


def mis_save(m):
    try:
        MIS_FILE.parent.mkdir(parents=True, exist_ok=True)
        tmp = MIS_FILE.with_suffix(".tmp")
        tmp.write_text(json.dumps(m, ensure_ascii=False), encoding="utf-8")
        tmp.replace(MIS_FILE)
    except OSError as e:
        log.warning("не сохранился список разведок: %s", e)


def mis_tag(kind, name, old=None):
    m = mis_load()
    if old:
        m["files"].pop(kind + "/" + old, None)
    m["files"][kind + "/" + name] = m["cur"]
    m["starts"].setdefault(str(m["cur"]), time.time())
    mis_save(m)


def mis_untag(kind, name):
    m = mis_load()
    if m["files"].pop(kind + "/" + name, None) is not None:
        mis_save(m)


_NAME_TIME = re.compile(r"(\d{4})-(\d\d)-(\d\d)_(\d\d)-(\d\d)-(\d\d)")
_NAME_NUM = re.compile(r"donesenie_(\d+)")


def _arch(kind):
    return ARCH.get(kind)


def _arch_name_ok(kind, name):
    a = _arch(kind)
    if not a or not name or len(name) > 120 or name.startswith("."):
        return False
    if name != Path(name).name or any(ord(c) < 32 for c in name):
        return False
    return name.lower().endswith(a[1])


def _arch_notes(d):
    try:
        return json.loads((d / "notes.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def _arch_notes_save(d, data):
    tmp = d / "notes.tmp"
    tmp.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
    tmp.replace(d / "notes.json")


def _jpeg_rotated(data):
    if config_rotate() != 180 or data[:2] != b"\xff\xd8":
        return data
    exif = b"Exif\x00\x00" + b"II*\x00\x08\x00\x00\x00" + b"\x01\x00" + b"\x12\x01\x03\x00\x01\x00\x00\x00\x03\x00\x00\x00" + b"\x00\x00\x00\x00"
    seg = b"\xff\xe1" + (len(exif) + 2).to_bytes(2, "big") + exif
    pos = 2
    if data[2:4] == b"\xff\xe0":
        pos = 4 + int.from_bytes(data[4:6], "big")
    return data[:pos] + seg + data[pos:]


def config_rotate():
    return getattr(config, "CAMERA_ROTATE", 180)


@app.get("/api/arch")
async def arch_list(kind: str = "video"):
    import shutil
    a = _arch(kind)
    if not a:
        return JSONResponse({"error": "неизвестный раздел"}, status_code=400)
    d = a[0]
    d.mkdir(parents=True, exist_ok=True)
    notes = _arch_notes(d)
    items = []
    for f in d.iterdir():
        if not (f.is_file() and _arch_name_ok(kind, f.name)):
            continue
        st = f.stat()
        m = _NAME_TIME.search(f.name)
        if m:
            y, mo, dd, h, mi, se = m.groups()
            date, tm, key = dd + "." + mo + "." + y, h + ":" + mi + ":" + se, y + mo + dd + h + mi + se
        else:
            t = time.localtime(st.st_mtime)
            date, tm = time.strftime("%d.%m.%Y", t), time.strftime("%H:%M:%S", t)
            key = time.strftime("%Y%m%d%H%M%S", t)
        n = _NAME_NUM.search(f.name)
        items.append({"name": f.name, "size": st.st_size, "key": key, "date": date, "time": tm,
                      "note": notes.get(f.name, ""), "num": int(n.group(1)) if n else None})
    if kind == "report":
        items.sort(key=lambda x: (x["num"] or 0, x["key"]), reverse=True)
    else:
        items.sort(key=lambda x: x["key"], reverse=True)
    try:
        free = shutil.disk_usage(d).free
    except OSError:
        free = 0
    total = None
    try:
        total = shutil.disk_usage(d).total
    except OSError:
        pass
    st = storage_state()
    return JSONResponse({"items": items, "free": free, "total": total, "usb": st["usb"], "ro": st["ro"],
                         "rotate": config_rotate() if kind == "photo" else 0})


@app.post("/api/arch_put")
async def arch_put(request: Request, kind: str = "video", name: str = ""):
    import shutil
    if not _arch_name_ok(kind, name):
        return JSONResponse({"error": "плохое имя файла"}, status_code=400)
    d, _exts, limit = ARCH[kind]
    d.mkdir(parents=True, exist_ok=True)
    tmp = d / (name + ".part")
    size = 0
    try:
        free = shutil.disk_usage(d).free
        with open(tmp, "wb") as f:
            async for chunk in request.stream():
                size += len(chunk)
                if size > limit or size > free - 50 * 1024 * 1024:
                    raise ValueError("на роботе не хватает места")
                f.write(chunk)
        if kind == "video":
            await _fix_video(tmp, name)
        tmp.replace(d / name)
    except (OSError, ValueError) as e:
        tmp.unlink(missing_ok=True)
        return JSONResponse({"error": str(e)}, status_code=413)
    if kind == "report" and name.lower().endswith(".html"):
        data, _err = await html_to_pdf(d / name)
        if data is not None:
            pdf = name[:-5] + ".pdf"
            try:
                (d / pdf).write_bytes(data)
                (d / name).unlink(missing_ok=True)
                notes = _arch_notes(d)
                if name in notes:
                    notes[pdf] = notes.pop(name)
                    _arch_notes_save(d, notes)
                name = pdf
            except OSError as e:
                log.warning("PDF донесения не сохранился: %s", e)
    mis_tag(kind, name)
    return JSONResponse({"ok": True, "size": size, "name": name})


async def _fix_video(path: Path, name: str):
    import shutil
    ff = shutil.which("ffmpeg")
    if not ff:
        return
    ext = name.rsplit(".", 1)[-1].lower()
    out = path.with_name(path.name + ".fix." + ext)
    cmd = [ff, "-v", "error", "-y", "-i", str(path), "-map", "0", "-c", "copy"]
    if ext == "mp4":
        cmd += ["-movflags", "+faststart"]
    cmd.append(str(out))
    try:
        pr = await asyncio.create_subprocess_exec(*cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        await asyncio.wait_for(pr.wait(), 120)
        if pr.returncode == 0 and out.is_file() and out.stat().st_size > 1000:
            out.replace(path)
            return
    except (OSError, asyncio.TimeoutError):
        pass
    out.unlink(missing_ok=True)


def _chromium():
    import shutil
    for n in ("chromium-browser", "chromium", "google-chrome"):
        b = shutil.which(n)
        if b:
            return b
    return None


_pdf_lock = asyncio.Lock()


async def html_to_pdf(src: Path):
    import tempfile
    b = _chromium()
    if not b:
        return None, "на роботе нет браузера Chromium"
    async with _pdf_lock:
        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / "r.pdf"
            cmd = [b, "--headless", "--disable-gpu", "--no-sandbox", "--no-first-run", "--disable-extensions", "--disable-background-networking",
                   "--user-data-dir=" + td, "--no-pdf-header-footer",
                   "--print-to-pdf=" + str(out), src.resolve().as_uri()]
            try:
                pr = await asyncio.create_subprocess_exec(*cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except OSError as e:
                return None, str(e)
            last = -1
            for _ in range(180):
                await asyncio.sleep(0.5)
                size = out.stat().st_size if out.is_file() else 0
                if pr.returncode is not None or (size > 500 and size == last):
                    break
                last = size
            if pr.returncode is None:
                pr.kill()
                await pr.wait()
            if not out.is_file() or out.stat().st_size < 500:
                return None, "не получилось сделать PDF"
            return out.read_bytes(), ""


@app.post("/api/report_pdf")
async def report_pdf(request: Request):
    import tempfile
    body = await request.body()
    if len(body) > 30 * 1024 * 1024:
        return JSONResponse({"error": "донесение слишком большое"}, status_code=413)
    with tempfile.TemporaryDirectory() as td:
        src = Path(td) / "r.html"
        src.write_bytes(body)
        data, err = await html_to_pdf(src)
    if data is None:
        return JSONResponse({"error": err}, status_code=500)
    return Response(data, media_type="application/pdf")


@app.get("/api/arch_file")
async def arch_file(kind: str = "video", name: str = "", dl: int = 0):
    if not _arch_name_ok(kind, name) or not (ARCH[kind][0] / name).is_file():
        return JSONResponse({"error": "файла нет"}, status_code=404)
    ext = name.lower().rsplit(".", 1)[-1]
    if kind == "report" and dl and ext == "html":
        data, _err = await html_to_pdf(ARCH[kind][0] / name)
        if data is not None:
            pdf_name = name.rsplit(".", 1)[0] + ".pdf"
            return Response(data, media_type="application/pdf",
                            headers={"Content-Disposition": "attachment; filename=" + pdf_name})
    ctype = {"mp4": "video/mp4", "webm": "video/webm", "jpg": "image/jpeg", "html": "text/html; charset=utf-8", "pdf": "application/pdf"}[ext]
    return FileResponse(ARCH[kind][0] / name, media_type=ctype, filename=name,
                        content_disposition_type="attachment" if dl else "inline")


@app.post("/api/arch_del")
async def arch_del(kind: str = "video", name: str = ""):
    if not _arch_name_ok(kind, name):
        return JSONResponse({"error": "плохое имя файла"}, status_code=400)
    d = ARCH[kind][0]
    try:
        (d / name).unlink(missing_ok=True)
        mis_untag(kind, name)
        notes = _arch_notes(d)
        if notes.pop(name, None) is not None:
            _arch_notes_save(d, notes)
    except OSError as e:
        return JSONResponse({"error": str(e)}, status_code=500)
    return JSONResponse({"ok": True})


@app.post("/api/arch_note")
async def arch_note(kind: str = "video", name: str = "", text: str = ""):
    if not _arch_name_ok(kind, name) or not (ARCH[kind][0] / name).is_file():
        return JSONResponse({"error": "файла нет"}, status_code=404)
    d = ARCH[kind][0]
    notes = _arch_notes(d)
    text = text.strip()[:80]
    if text:
        notes[name] = text
    else:
        notes.pop(name, None)
    try:
        _arch_notes_save(d, notes)
    except OSError as e:
        return JSONResponse({"error": str(e)}, status_code=500)
    return JSONResponse({"ok": True, "note": text})


@app.post("/api/report_num")
async def report_num():
    d = ARCH["report"][0]
    d.mkdir(parents=True, exist_ok=True)
    f = d / "counter.json"
    try:
        n = int(json.loads(f.read_text(encoding="utf-8")).get("n", 0))
    except (OSError, ValueError, TypeError):
        n = 0
    for it in d.iterdir():
        m = _NAME_NUM.search(it.name)
        if m:
            n = max(n, int(m.group(1)))
    n += 1
    try:
        f.write_text(json.dumps({"n": n}), encoding="utf-8")
    except OSError as e:
        return JSONResponse({"error": str(e)}, status_code=500)
    return JSONResponse({"num": n})


BASE_GEO = DATA_DIR / "base_geo.json"


def _base_geo():
    try:
        g = json.loads(BASE_GEO.read_text(encoding="utf-8"))
        return [float(g[0]), float(g[1])]
    except (OSError, ValueError, TypeError, IndexError, KeyError):
        return None


@app.post("/api/base_geo")
async def base_geo_set(text: str = ""):
    nums = re.findall(r"-?\d+(?:[.,]\d+)?", text)
    if not text.strip():
        BASE_GEO.unlink(missing_ok=True)
        return JSONResponse({"ok": True, "geo": None})
    if len(nums) < 2:
        return JSONResponse({"error": "нужно два числа: широта и долгота"}, status_code=400)
    lat, lon = (float(n.replace(",", ".")) for n in nums[:2])
    if not (-90 <= lat <= 90 and -180 <= lon <= 180):
        return JSONResponse({"error": "таких координат не бывает"}, status_code=400)
    BASE_GEO.write_text(json.dumps([lat, lon]), encoding="utf-8")
    return JSONResponse({"ok": True, "geo": [lat, lon]})


@app.get("/api/measures")
async def measures_get():
    return JSONResponse({"items": report.measures})


@app.post("/api/measures")
async def measures_set(request: Request):
    try:
        data = await request.json()
        report.set_measures(data.get("items", []))
    except (ValueError, TypeError, AttributeError):
        return JSONResponse({"error": "плохие данные"}, status_code=400)
    return JSONResponse({"ok": True})


ARCH_PAGE = """<!doctype html>
<html lang="ru"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Архив робота</title>
<style>
body{font-family:system-ui,sans-serif;background:#0f1420;color:#e6ebf5;margin:0;padding:16px;max-width:760px;margin:0 auto}
h1{font-size:20px;margin:0 0 10px}
.back{display:inline-block;background:#243049;color:#e6ebf5;text-decoration:none;border-radius:8px;padding:10px 16px;font-size:15px;margin-bottom:14px;border:0;cursor:pointer}
.tabs{display:flex;gap:6px;margin-bottom:12px}
.tabs button{flex:1;background:#182032;color:#8b96ad;border:1px solid #243049;border-radius:8px;padding:11px 4px;font-size:14px}
.tabs button.on{background:#2f80d1;color:#fff;border-color:#2f80d1}
.sub{color:#8b96ad;font-size:13px;margin-bottom:12px}
.now{background:linear-gradient(135deg,#1d3a5f,#173049);border:1px solid #2f80d1;border-radius:12px;padding:14px;margin-bottom:14px}
.now .l{font-size:12px;color:#9fc3ee;letter-spacing:.5px}.now .nn{font-size:22px;font-weight:700;margin:2px 0 4px}.now .s{font-size:13px;color:#b7c4d9}
.grp{background:#182032;border-radius:12px;padding:13px;margin-bottom:10px}
.grp .t{font-weight:600;font-size:16px;display:flex;justify-content:space-between;align-items:center;gap:8px}
.badge{font-size:11px;background:#2f80d1;color:#fff;border-radius:20px;padding:3px 8px;font-weight:600;white-space:nowrap}
.grp .m{color:#8b96ad;font-size:13px;margin:4px 0 2px}
.sec{font-size:12px;color:#8b96ad;letter-spacing:.5px;margin:14px 0 6px}
.row{background:#182032;border-radius:10px;padding:12px;margin-bottom:10px;display:flex;gap:12px;flex-wrap:wrap}
.row .b button.a,.row .b a.a{padding:8px 11px;font-size:13px}.row .b{gap:6px}.row .th,.row .vth{width:84px;height:64px}
.th{width:96px;height:72px;object-fit:cover;border-radius:6px;background:#000;flex:none}
.th.rot{transform:rotate(180deg)}
.vth{width:96px;height:72px;border-radius:6px;background:#0b0f18;flex:none;display:flex;align-items:center;justify-content:center;font-size:26px}
.body{flex:1;min-width:0}
.tt{font-weight:600}
.n{color:#8b96ad;margin:4px 0;word-break:break-word;font-size:13px}
.b{margin-top:8px;display:flex;flex-wrap:wrap;gap:8px}
button.a,a.a{background:#243049;color:#e6ebf5;border:0;border-radius:8px;padding:9px 13px;font-size:14px;text-decoration:none;display:inline-block;cursor:pointer}
.p{background:#2f80d1!important;color:#fff!important}
.del{background:#7a2530!important}
video{width:100%;border-radius:8px;background:#000;margin-top:4px;max-height:60vh}
body{font-family:"Inter","Segoe UI",-apple-system,Roboto,Arial,sans-serif;background:radial-gradient(900px 500px at 80% -10%,#10303A 0%,#070B10 60%) fixed,#070B10;color:#E8EEF5;max-width:900px;padding:20px 16px 32px}*{cursor:url("data:image/svg+xml,%3Csvg xmlns="http://www.w3.org/2000/svg" width="48" height="48" viewBox="0 0 64 64"%3E%3Cg transform="rotate(135 32 32)"%3E%3Cpath d="M28,30 L23,44 M36,30 L41,44" stroke="#3A4450" stroke-width="4" stroke-linecap="round" fill="none"/%3E%3Cpath d="M 25,27 L 11.5,40 L 11.5,52.5 L 20,61 L 25,56 L 20.5,51 L 20.5,44 L 30,35 Z" fill="#E9EDF1" stroke="#0B1016" stroke-width="2.2" stroke-linejoin="round"/%3E%3Cpath d="M 11.5,47 L 11.5,52.5 L 20,61 L 25,56 L 20.5,51 L 20.5,47 Z" fill="#3DE6B4" stroke="#0B1016" stroke-width="1" stroke-linejoin="round"/%3E%3Cpath d="M 39,27 L 52.5,40 L 52.5,52.5 L 44,61 L 39,56 L 43.5,51 L 43.5,44 L 34,35 Z" fill="#E9EDF1" stroke="#0B1016" stroke-width="2.2" stroke-linejoin="round"/%3E%3Cpath d="M 52.5,47 L 52.5,52.5 L 44,61 L 39,56 L 43.5,51 L 43.5,47 Z" fill="#3DE6B4" stroke="#0B1016" stroke-width="1" stroke-linejoin="round"/%3E%3Crect x="27" y="4" width="10" height="20" rx="3" fill="#E9EDF1" stroke="#0B1016" stroke-width="2.2"/%3E%3Crect x="30" y="8" width="4" height="11" rx="1.5" fill="#3DE6B4" stroke="#0B1016" stroke-width="1.2"/%3E%3Ccircle cx="32" cy="28" r="9" fill="#E9EDF1" stroke="#0B1016" stroke-width="2.2"/%3E%3Ccircle cx="32" cy="28" r="5.5" fill="#3DE6B4" stroke="#0B1016" stroke-width="1.4"/%3E%3Ccircle cx="30.3" cy="26.3" r="1.6" fill="#fff"/%3E%3C/g%3E%3C/svg%3E") 10 10,pointer!important}*:active{cursor:url("data:image/svg+xml,%3Csvg xmlns="http://www.w3.org/2000/svg" width="48" height="48" viewBox="0 0 64 64"%3E%3Cg transform="rotate(135 32 32)"%3E%3Cpath d="M28,30 L23,44 M36,30 L41,44" stroke="#3A4450" stroke-width="4" stroke-linecap="round" fill="none"/%3E%3Cpath d="M 26,28 L 19,38 L 21,50 L 30,61 L 32.5,58.5 L 26.5,50 L 25.5,40 L 30,34 Z" fill="#E9EDF1" stroke="#0B1016" stroke-width="2.2" stroke-linejoin="round"/%3E%3Cpath d="M 20.4,46 L 21,50 L 30,61 L 32.5,58.5 L 26.5,50 L 26,46 Z" fill="#3DE6B4" stroke="#0B1016" stroke-width="1" stroke-linejoin="round"/%3E%3Cpath d="M 38,28 L 45,38 L 43,50 L 34,61 L 31.5,58.5 L 37.5,50 L 38.5,40 L 34,34 Z" fill="#E9EDF1" stroke="#0B1016" stroke-width="2.2" stroke-linejoin="round"/%3E%3Cpath d="M 43.6,46 L 43,50 L 34,61 L 31.5,58.5 L 37.5,50 L 38,46 Z" fill="#3DE6B4" stroke="#0B1016" stroke-width="1" stroke-linejoin="round"/%3E%3Crect x="27" y="4" width="10" height="20" rx="3" fill="#E9EDF1" stroke="#0B1016" stroke-width="2.2"/%3E%3Crect x="30" y="8" width="4" height="11" rx="1.5" fill="#3DE6B4" stroke="#0B1016" stroke-width="1.2"/%3E%3Ccircle cx="32" cy="28" r="9" fill="#E9EDF1" stroke="#0B1016" stroke-width="2.2"/%3E%3Ccircle cx="32" cy="28" r="5.5" fill="#3DE6B4" stroke="#0B1016" stroke-width="1.4"/%3E%3Ccircle cx="30.3" cy="26.3" r="1.6" fill="#fff"/%3E%3C/g%3E%3C/svg%3E") 10 10,pointer!important}h1{font-family:"Unbounded","Montserrat","Segoe UI",sans-serif;font-size:24px;margin:0 0 12px}.back{background:#18283A;border-radius:10px;padding:10px 16px;font-weight:600}.tabs{background:#0E1620;border:1px solid #1C2A38;border-radius:12px;padding:4px;gap:4px}.tabs button{background:transparent;border:0;border-radius:9px;color:#93A3B5;padding:10px 4px;font-weight:600}.tabs button.on{background:#3DE6B4;color:#06231B}.sub,.grp .m,.n,.sec{color:#93A3B5}.now{background:linear-gradient(120deg,#0F2A33,#0B121A 70%);border:1px solid #1E4A52;border-radius:20px;padding:18px}.now .l{color:#3DE6B4;letter-spacing:1.5px;font-weight:600}.now .nn{font-family:"Unbounded","Montserrat","Segoe UI",sans-serif;font-size:26px}.now .s{color:#C9D4E0}.grp,.row{background:#0B121A;border:1px solid #1C2A38;border-radius:18px;padding:15px}.badge{background:rgba(61,230,180,.15);color:#3DE6B4}button.a,a.a{background:#18283A;border-radius:10px;font-weight:600}.p{background:#3DE6B4!important;color:#06231B!important}.del{background:#2A1215!important;color:#FF8A8E!important}.th,.vth{border-radius:10px}video{border-radius:14px}  ::-webkit-scrollbar { width: 8px; height: 8px; background: transparent; }  ::-webkit-scrollbar-track { background: transparent; }  ::-webkit-scrollbar-thumb { background: #3DE6B4; border-radius: 8px; border: 2px solid transparent; background-clip: padding-box; }  ::-webkit-scrollbar-thumb:hover { background: #6FF0C9; background-clip: padding-box; }  ::-webkit-scrollbar-button { display: none; width: 0; height: 0; }  ::-webkit-scrollbar-corner { background: transparent; }  @supports (-moz-appearance: none) { * { scrollbar-color: #3DE6B4 transparent; scrollbar-width: thin; } }.sub2{margin-top:-4px}.sub2[hidden]{display:none}.sub2 button{padding:8px 4px;font-size:13px}</style></head><body>
<a class="back" href="/">&larr; Назад к управлению</a>
<h1>Архив робота</h1>
<div class="tabs"><button data-k="mission">Разведки</button><button data-k="video">Видео</button><button data-k="photo">Фото</button><button data-k="docs">Отчёты</button></div>
<div class="tabs sub2" id="sub2" hidden><button data-k="report">Донесения</button><button data-k="map">Карты</button></div>
<div class="sub" id="free"></div>
<div id="list">Загружаю…</div>
<script>
var KINDS={video:{empty:"Видео пока нет. Нажмите «Запись» в окне камеры."},photo:{empty:"Фото пока нет. Нажмите 📷 в окне камеры."},report:{empty:"Донесений пока нет. Нажмите 📄 на карте."},map:{empty:"Карт пока нет. Пока сайт открыт и карта есть, он сам сохраняет её на робота раз в минуту."}};
var NAMES={video:"ВИДЕО",photo:"ФОТО",report:"ДОНЕСЕНИЯ",map:"КАРТЫ"};
var kind="mission",open=null,ROT=0;
(function(){var h=(location.hash||"").slice(1);if(/^m[0-9]+$/.test(h)){open=+h.slice(1)}else if(KINDS[h])kind=h})();
function e(t){return String(t).replace(/[&<>"]/g,function(c){return {"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]})}
function sz(b){return b>=1073741824?(b/1073741824).toFixed(1).replace(".",",")+" ГБ":b>=1048576?(b/1048576).toFixed(1).replace(".",",")+" МБ":Math.max(1,Math.round(b/1024))+" КБ"}
function url(k,n,dl){return "/api/arch_file?kind="+k+"&name="+encodeURIComponent(n)+(dl?"&dl=1":"")}
function post(path,q){return fetch(path+"?"+q,{method:"POST"})}
function freeLine(d){var where=d.usb?"Всё хранится на флешке робота":(d.ro?"Флешка не подключена: снимки и видео пропадут после выключения робота":"Всё хранится на карте памяти робота");
  var F=document.getElementById("free");F.textContent=where+". Свободно "+sz(d.free||0)+(d.total?" из "+sz(d.total):"");F.style.color=(!d.usb&&d.ro)?"#f59e0b":""}
function tabs(){var doc=kind==="report"||kind==="map";document.getElementById("sub2").hidden=!doc;document.querySelectorAll(".tabs button").forEach(function(b){var k=b.dataset.k;b.className=(k===kind||(k==="docs"&&doc))?"on":"";b.onclick=function(){kind=k==="docs"?(doc?kind:"report"):k;open=null;location.hash=kind;load()}})}
function cnt(c){var a=[];if(c.photo)a.push(c.photo+" фото");if(c.video)a.push(c.video+" видео");if(c.report)a.push(c.report+" донес.");if(c.map)a.push(c.map+" карт.");return a.length?a.join(", "):"пока пусто"}
function fileRow(f,reload){
  var x=document.createElement("div");x.className="row";
  var mm=/([0-9]+)[.]pdf$/.exec(f.name);var title=f.kind==="report"?("Донесение № "+(f.num||"")):f.kind==="map"?("Карта разведки "+(mm?mm[1]:"")):f.kind==="video"?("Видео "+f.time):(f.note||"Снимок")+" · "+f.time;
  var th=f.kind==="photo"?'<img class="th'+(ROT===180?" rot":"")+'" loading="lazy" src="'+url(f.kind,f.name)+'">':'<div class="vth">'+(f.kind==="video"?"▶":f.kind==="map"?"🗺":"📄")+'</div>';
  var openB=f.kind==="video"?'<button class="a pl">▶ Смотреть</button>':'<a class="a" target="_blank" href="'+url(f.kind,f.name)+'">Открыть</a>';
  x.innerHTML=th+'<div class="body"><div class="tt">'+e(title)+'</div><div class="n">'+f.date+" "+f.time+" · "+sz(f.size)+(f.note&&f.kind!=="photo"?" · "+e(f.note):"")+'</div><div class="b">'+openB+'<a class="a" href="'+url(f.kind,f.name,1)+'" download>⬇ Скачать</a><button class="a del">🗑</button></div></div>';
  var pl=x.querySelector(".pl");if(pl)pl.onclick=function(){var v=x.querySelector("video");if(v){v.remove();return}v=document.createElement("video");v.controls=true;v.playsInline=true;v.src=url(f.kind,f.name);x.appendChild(v);v.play().catch(function(){})};
  x.querySelector(".del").onclick=function(){if(!confirm("Удалить? Файл пропадёт и с робота."))return;post("/api/arch_del","kind="+f.kind+"&name="+encodeURIComponent(f.name)).then(reload)};
  return x}
function loadMissions(){
  var L=document.getElementById("list");
  fetch("/api/missions",{cache:"no-store"}).then(function(r){return r.json()}).then(function(d){
    freeLine(d);ROT=d.rotate||0;L.innerHTML="";
    var g=null;if(open!==null)g=d.items.filter(function(x){return x.n===open})[0];
    if(g){
      var b=document.createElement("div");
      b.innerHTML='<button class="back">&larr; Все разведки</button><h1>'+(g.n?"Разведка "+g.n:"Раньше")+(g.cur?' <span class="badge">идёт сейчас</span>':"")+'</h1><div class="sub">'+(g.first?g.first+(g.last?"–"+g.last:""):"")+" · "+cnt(g.count)+'</div><div class="b" style="margin-bottom:6px">'+(g.files.length?'<a class="a p" href="/api/mission_zip?n='+g.n+'">⬇ Скачать всю разведку zip</a>':"")+(!g.cur&&g.n?'<button class="a cont">Продолжить эту</button>':"")+'</div>';
      b.querySelector(".back").onclick=function(){open=null;location.hash="mission";load()};
      var c=b.querySelector(".cont");if(c)c.onclick=function(){post("/api/mission_use","n="+g.n).then(load)};
      L.appendChild(b);
      ["video","photo","report","map"].forEach(function(k){var fs=g.files.filter(function(f){return f.kind===k});if(!fs.length)return;
        var s=document.createElement("div");s.className="sec";s.textContent=NAMES[k];L.appendChild(s);
        fs.slice().reverse().forEach(function(f){L.appendChild(fileRow(f,load))})});
      if(!g.files.length){var p=document.createElement("div");p.className="sub";p.textContent="В этой разведке пока ничего нет.";L.appendChild(p)}
      return}
    var cur=d.items.filter(function(x){return x.cur})[0];
    var now=document.createElement("div");now.className="now";
    now.innerHTML='<div class="l">СЕЙЧАС ИДЁТ</div><div class="nn">Разведка '+d.cur+'</div><div class="s">'+(cur&&cur.first?"с "+cur.first+" · ":"")+(cur?cnt(cur.count):"")+'<br>Всё новое попадает сюда</div><div class="b"><button class="a p nw">＋ Начать новую разведку</button></div>';
    now.querySelector(".nw").onclick=function(){if(!confirm("Начать новую разведку? Текущая останется в архиве."))return;post("/api/mission_new","").then(load)};
    L.appendChild(now);
    d.items.forEach(function(g){if(!g.files.length&&!g.cur)return;
      var x=document.createElement("div");x.className="grp";
      x.innerHTML='<div class="t"><span>'+(g.n?"Разведка "+g.n:"Раньше")+'</span>'+(g.cur?'<span class="badge">идёт сейчас</span>':"")+'</div><div class="m">'+(g.first?g.first+(g.last?"–"+g.last:"")+" · ":"")+cnt(g.count)+'</div><div class="b">'+(g.files.length?'<a class="a p" href="/api/mission_zip?n='+g.n+'">⬇ Скачать zip</a>':"")+'<button class="a op">Открыть</button>'+(!g.cur&&g.n?'<button class="a cont">Продолжить эту</button>':"")+'</div>';
      x.querySelector(".op").onclick=function(){open=g.n;location.hash="m"+g.n;load()};
      var c=x.querySelector(".cont");if(c)c.onclick=function(){if(confirm("Продолжить разведку "+g.n+"? Новые снимки и видео пойдут в неё."))post("/api/mission_use","n="+g.n).then(load)};
      L.appendChild(x)})
  }).catch(function(err){L.textContent="Не удалось загрузить: "+err})}
function load(){
  tabs();var L=document.getElementById("list");L.textContent="Загружаю…";
  if(kind==="mission"){loadMissions();return}
  fetch("/api/arch?kind="+kind,{cache:"no-store"}).then(function(r){return r.json()}).then(function(d){
    freeLine(d);ROT=d.rotate||0;
    if(!d.items.length){L.textContent=KINDS[kind].empty;return}
    L.innerHTML="";
    d.items.forEach(function(r){r.kind=kind;var dt=r.date.split(".");r.date=dt[0]+"."+dt[1];r.time=r.time.slice(0,5);L.appendChild(fileRow(r,load))})
  }).catch(function(err){L.textContent="Не удалось загрузить: "+err})
}
load();
</script></body></html>"""


def _mis_items():
    m = mis_load()
    groups = {}
    for kind, (d, _e, _l) in ARCH.items():
        if not d.is_dir():
            continue
        notes = _arch_notes(d)
        for f in d.iterdir():
            if not (f.is_file() and _arch_name_ok(kind, f.name)):
                continue
            st = f.stat()
            mt = _NAME_TIME.search(f.name)
            if mt:
                y, mo, dd, h, mi, se = mt.groups()
                key = y + mo + dd + h + mi + se
                date, tm = dd + "." + mo, h + ":" + mi
            else:
                t = time.localtime(st.st_mtime)
                key, date, tm = time.strftime("%Y%m%d%H%M%S", t), time.strftime("%d.%m", t), time.strftime("%H:%M", t)
            nn = _NAME_NUM.search(f.name)
            n = int(m["files"].get(kind + "/" + f.name, 0))
            groups.setdefault(n, []).append({"kind": kind, "name": f.name, "size": st.st_size, "key": key,
                                             "date": date, "time": tm, "note": notes.get(f.name, ""),
                                             "num": int(nn.group(1)) if nn else None})
    groups.setdefault(m["cur"], [])
    out = []
    for n in sorted(groups, reverse=True):
        fl = sorted(groups[n], key=lambda x: x["key"])
        cnt = {k: sum(1 for x in fl if x["kind"] == k) for k in ARCH}
        st = m["starts"].get(str(n))
        out.append({"n": n, "cur": n == m["cur"], "files": fl, "count": cnt,
                    "first": fl[0]["date"] + " " + fl[0]["time"] if fl else (time.strftime("%d.%m %H:%M", time.localtime(st)) if st else ""),
                    "last": fl[-1]["time"] if fl else ""})
    return m["cur"], out


@app.get("/api/missions")
async def missions_list():
    import shutil
    cur, items = _mis_items()
    st = storage_state()
    d = ARCH["photo"][0]
    d.mkdir(parents=True, exist_ok=True)
    try:
        du = shutil.disk_usage(d)
        free, total = du.free, du.total
    except OSError:
        free, total = 0, None
    return JSONResponse({"cur": cur, "items": items, "free": free, "total": total, "usb": st["usb"], "ro": st["ro"],
                         "rotate": config_rotate()})


@app.post("/api/mission_new")
async def mission_new():
    global mission_ask
    m = mis_load()
    m["seq"] += 1
    m["cur"] = m["seq"]
    m["starts"][str(m["cur"])] = time.time()
    mis_save(m)
    report.reset()
    mission_ask = False
    return JSONResponse({"ok": True, "n": m["cur"]})


@app.post("/api/mission_use")
async def mission_use(n: int = 0):
    global mission_ask
    m = mis_load()
    if n < 1 or n > m["seq"]:
        return JSONResponse({"error": "нет такой разведки"}, status_code=400)
    if n != m["cur"]:
        m["cur"] = n
        mis_save(m)
        report.reset()
    mission_ask = False
    return JSONResponse({"ok": True, "n": n})


@app.post("/api/map_put")
async def map_put(request: Request):
    data = await request.body()
    if not data.startswith(b"%PDF") or len(data) > 30 * 1024 * 1024:
        return JSONResponse({"error": "не pdf"}, status_code=400)
    m = mis_load()
    cur = m["cur"]
    d = ARCH["map"][0]
    name = f"Карта_разведки_{cur}.pdf"
    try:
        d.mkdir(parents=True, exist_ok=True)
        tmp = d / (name + ".tmp")
        tmp.write_bytes(data)
        tmp.replace(d / name)
    except OSError as e:
        return JSONResponse({"error": str(e)}, status_code=500)
    if m["files"].get("map/" + name) != cur:
        mis_tag("map", name)
    return {"ok": True}


@app.get("/api/mission_zip")
async def mission_zip(n: int = 0):
    import struct
    import zlib
    from urllib.parse import quote
    _cur, items = _mis_items()
    g = next((x for x in items if x["n"] == n), None)
    if not g or not g["files"]:
        return JSONResponse({"error": "в этой разведке нет файлов"}, status_code=404)
    folders = {"photo": "фото", "video": "видео", "report": "донесения", "map": "карты"}
    entries = []
    for f in g["files"]:
        p = ARCH[f["kind"]][0] / f["name"]
        try:
            size = p.stat().st_size
        except OSError:
            continue
        if size >= 0xFFFFFFFF:
            continue
        entries.append((p, (folders[f["kind"]] + "/" + f["name"]).encode("utf-8"), size))
    if not entries:
        return JSONResponse({"error": "в этой разведке нет файлов"}, status_code=404)
    total = 22
    for _p, nm, size in entries:
        total += 30 + len(nm) + size + 16 + 46 + len(nm)
    if total >= 0xFFFFFFFF:
        return JSONResponse({"error": "разведка слишком большая для одного zip, скачайте файлы по отдельности"}, status_code=413)
    tm = time.localtime()
    dtime = (tm.tm_hour << 11) | (tm.tm_min << 5) | (tm.tm_sec // 2)
    ddate = ((max(tm.tm_year, 1980) - 1980) << 9) | (tm.tm_mon << 5) | tm.tm_mday

    def stream():
        off = 0
        central = []
        for p, nm, size in entries:
            hdr = struct.pack("<IHHHHHIIIHH", 0x04034B50, 20, 0x0808, 0, dtime, ddate, 0, 0, 0, len(nm), 0) + nm
            yield hdr
            crc = 0
            sent = 0
            try:
                with open(p, "rb") as fh:
                    while sent < size:
                        chunk = fh.read(min(256 * 1024, size - sent))
                        if not chunk:
                            break
                        crc = zlib.crc32(chunk, crc)
                        sent += len(chunk)
                        yield chunk
            except OSError:
                pass
            if sent < size:
                pad = b"\0" * (size - sent)
                crc = zlib.crc32(pad, crc)
                yield pad
            crc &= 0xFFFFFFFF
            yield struct.pack("<IIII", 0x08074B50, crc, size, size)
            central.append(struct.pack("<IHHHHHHIIIHHHHHII", 0x02014B50, 20, 20, 0x0808, 0, dtime, ddate, crc, size, size, len(nm), 0, 0, 0, 0, 0, off) + nm)
            off += len(hdr) + size + 16
        cd = b"".join(central)
        yield cd
        yield struct.pack("<IHHHHIIH", 0x06054B50, 0, 0, len(entries), len(entries), len(cd), off, 0)

    title = ("Разведка_" + str(n)) if n else "Раньше"
    headers = {
        "Content-Length": str(total),
        "Content-Disposition": "attachment; filename=\"mission_%d.zip\"; filename*=UTF-8''%s" % (n, quote(title + ".zip")),
        "Cache-Control": "no-store",
    }
    return StreamingResponse(stream(), media_type="application/zip", headers=headers)


@app.get("/recs")
async def recs_page():
    return HTMLResponse(ARCH_PAGE, headers={"Cache-Control": "no-store"})


if __name__ == "__main__":
    uvicorn.run(app, host=config.HOST, port=config.PORT, log_level="warning", timeout_graceful_shutdown=3)
