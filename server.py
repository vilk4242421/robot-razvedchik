import asyncio
import json
import logging
import math
import re
import subprocess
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
TELEMETRY_PERIOD = 0.2

drive: DriveController = None
modules: dict = {}
marks = Marks()
report = Report()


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
        "port": config.PORT,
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
    while True:
        await asyncio.sleep(0.5)
        try:
            p = robot_pose()
            if p is not None:
                report.sample(p[0], p[1])
        except Exception as e:
            log.debug("путь: %s", e)


def save_photo(jpeg, n, ts_ms):
    d = ARCH["photo"][0]
    d.mkdir(parents=True, exist_ok=True)
    t = time.localtime(ts_ms / 1000 if ts_ms else time.time())
    base = "foto_" + time.strftime("%Y-%m-%d_%H-%M-%S", t)
    name = base + ".jpg"
    k = 2
    while (d / name).exists():
        name = f"{base}_{k}.jpg"
        k += 1
    (d / name).write_bytes(_jpeg_rotated(jpeg))
    notes = _arch_notes(d)
    notes[name] = f"Снимок С{n}"
    _arch_notes_save(d, notes)


def take_snap(ts_ms=None) -> dict:
    cam = modules.get("camera")
    item = cam.latest() if cam is not None else None
    if item is None:
        return {"type": "snap", "ok": False, "text": "Камера не показывает, снимать нечего"}
    p = robot_pose()
    x, y, hdg = (round(p[0], 2), round(p[1], 2), round(p[2])) if p else (None, None, None)
    n = report.add_snap(item[1], x, y, hdg)
    try:
        save_photo(item[1], n, ts_ms)
    except OSError as e:
        log.warning("фото не сохранилось: %s", e)
        return {"type": "snap", "ok": True, "text": f"Снимок {n} в донесении, но файл не сохранился"}
    return {"type": "snap", "ok": True, "text": f"Снимок {n} сохранён на роботе и добавлен в донесение"}


@asynccontextmanager
async def lifespan(app: FastAPI):
    global drive, modules
    drive = DriveController(create_motor_driver())
    drive.start()
    modules = build_modules(drive)
    for m in modules.values():
        await m.start()
    sampler = asyncio.create_task(sample_path())
    log.info("Робот готов: http://%s:%d", (robot_addresses() or ["<IP>"])[0], config.PORT)
    try:
        yield
    finally:
        sampler.cancel()
        for m in modules.values():
            await m.stop()
        await drive.shutdown()
        log.info("Остановлено")


app = FastAPI(lifespan=lifespan)


DEFAULT_PASSWORD = "razvedka"
AUTH_COOKIE = "robot_auth"
AUTH_FILE = BASE_DIR / "auth_secret.txt"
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
async def report_data():
    nav = modules.get("nav")
    d = report.data()
    d["marks"] = marks.ui_data()
    d["temp"] = cpu_temp()
    d["north"] = round(nav.compass_c, 1) if nav is not None and getattr(nav, "compass_c", None) is not None else None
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
                marks.add(float(parts[1]), float(parts[2]))
            else:
                marks.items.pop(int(parts[1]), None)
        except (ValueError, IndexError):
            pass
        return drive.current
    if word == "poweroff":
        if nav is not None:
            nav.cancel()
        drive.stop()
        power_off()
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
    if word in ("goto", "home", "explore", "nav_stop", "map_reset", "north"):
        if nav is None:
            return drive.current
        if word == "goto":
            try:
                _, x, y = msg.split()
                nav.goto(float(x), float(y))
            except ValueError:
                pass
        elif word == "home":
            nav.go_home()
        elif word == "explore":
            nav.explore()
        elif word == "north":
            nav.set_north()
        elif word == "nav_stop":
            nav.cancel()
        else:
            nav.reset_map()
            marks.clear()
            report.reset()
        return drive.current
    if nav is not None:
        nav.cancel()
    return drive.command(msg)


@app.websocket("/ws")
async def ws_control(ws: WebSocket):
    global clients
    if not authorized(ws.cookies):
        await ws.close(code=4401)
        return
    await ws.accept()
    clients += 1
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
            if msg == "snap" or msg.startswith("snap "):
                try:
                    ts = int(msg[5:]) if len(msg) > 5 else None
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
        nav = modules.get("nav")
        if nav is not None and clients <= 0:
            nav.cancel()
        if nav is None or nav.goal is None:
            drive.stop()
        log.info("Пульт отключён, стоп")


ARCH = {
    "video": (BASE_DIR / "recordings", (".mp4", ".webm"), 1500 * 1024 * 1024),
    "photo": (BASE_DIR / "photos", (".jpg",), 30 * 1024 * 1024),
    "report": (BASE_DIR / "reports", (".html",), 60 * 1024 * 1024),
}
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
    return JSONResponse({"items": items, "free": free, "rotate": config_rotate() if kind == "photo" else 0})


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
        tmp.replace(d / name)
    except (OSError, ValueError) as e:
        tmp.unlink(missing_ok=True)
        return JSONResponse({"error": str(e)}, status_code=413)
    return JSONResponse({"ok": True, "size": size})


@app.get("/api/arch_file")
async def arch_file(kind: str = "video", name: str = "", dl: int = 0):
    if not _arch_name_ok(kind, name) or not (ARCH[kind][0] / name).is_file():
        return JSONResponse({"error": "файла нет"}, status_code=404)
    ext = name.lower().rsplit(".", 1)[-1]
    ctype = {"mp4": "video/mp4", "webm": "video/webm", "jpg": "image/jpeg", "html": "text/html; charset=utf-8"}[ext]
    return FileResponse(ARCH[kind][0] / name, media_type=ctype, filename=name,
                        content_disposition_type="attachment" if dl else "inline")


@app.post("/api/arch_del")
async def arch_del(kind: str = "video", name: str = ""):
    if not _arch_name_ok(kind, name):
        return JSONResponse({"error": "плохое имя файла"}, status_code=400)
    d = ARCH[kind][0]
    try:
        (d / name).unlink(missing_ok=True)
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
.back{display:inline-block;background:#243049;color:#e6ebf5;text-decoration:none;border-radius:8px;padding:10px 16px;font-size:15px;margin-bottom:14px}
.tabs{display:flex;gap:8px;margin-bottom:12px}
.tabs button{flex:1;background:#182032;color:#8b96ad;border:1px solid #243049;border-radius:8px;padding:11px 6px;font-size:15px}
.tabs button.on{background:#2f80d1;color:#fff;border-color:#2f80d1}
.sub{color:#8b96ad;font-size:13px;margin-bottom:12px}
.row{background:#182032;border-radius:10px;padding:12px;margin-bottom:10px;display:flex;gap:12px}
.th{width:96px;height:72px;object-fit:cover;border-radius:6px;background:#000;flex:none}
.th.rot{transform:rotate(180deg)}
.body{flex:1;min-width:0}
.t{font-weight:600}
.n{color:#8b96ad;margin:4px 0;word-break:break-word}
.b{margin-top:8px;display:flex;flex-wrap:wrap;gap:8px}
button.a,a.a{background:#243049;color:#e6ebf5;border:0;border-radius:8px;padding:9px 13px;font-size:14px;text-decoration:none;display:inline-block}
.del{background:#7a2530!important}
</style></head><body>
<a class="back" href="/">&larr; Назад к управлению</a>
<h1>Архив робота</h1>
<div class="tabs"><button data-k="video">Видео</button><button data-k="photo">Фото</button><button data-k="report">Донесения</button></div>
<div class="sub" id="free"></div>
<div id="list">Загружаю…</div>
<script>
var KINDS={video:{empty:"Видео пока нет. Нажмите «Запись» в окне камеры."},photo:{empty:"Фото пока нет. Нажмите 📷 в окне камеры."},report:{empty:"Донесений пока нет. Нажмите 📄 на карте."}};
var kind=(location.hash||"#video").slice(1);if(!KINDS[kind])kind="video";
function e(t){return String(t).replace(/[&<>"]/g,function(c){return {"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]})}
function sz(b){return b>=1073741824?(b/1073741824).toFixed(1)+" ГБ":b>=1048576?(b/1048576).toFixed(1)+" МБ":Math.max(1,Math.round(b/1024))+" КБ"}
function url(n,dl){return "/api/arch_file?kind="+kind+"&name="+encodeURIComponent(n)+(dl?"&dl=1":"")}
function post(path,q){return fetch(path+"?kind="+kind+"&"+q,{method:"POST"})}
function tabs(){document.querySelectorAll(".tabs button").forEach(function(b){b.className=b.dataset.k===kind?"on":"";b.onclick=function(){kind=b.dataset.k;location.hash=kind;load()}})}
function load(){
  tabs();var L=document.getElementById("list");L.textContent="Загружаю…";
  fetch("/api/arch?kind="+kind,{cache:"no-store"}).then(function(r){return r.json()}).then(function(d){
    document.getElementById("free").textContent="Всё хранится на роботе и видно с любого устройства. Свободно на роботе: "+sz(d.free||0);
    if(!d.items.length){L.textContent=KINDS[kind].empty;return}
    L.innerHTML="";
    d.items.forEach(function(r){
      var x=document.createElement("div");x.className="row";
      var title=kind==="report"?("Донесение № "+(r.num||"")+" · "+r.date+" "+r.time):(r.date+" "+r.time);
      var th=kind==="photo"?'<img class="th" loading="lazy" src="'+url(r.name)+'">':"";
      var open=kind==="report"?'<a class="a" target="_blank" href="'+url(r.name)+'">Открыть</a>':kind==="photo"?'<a class="a" target="_blank" href="'+url(r.name)+'">Открыть</a>':"";
      x.innerHTML=th+'<div class="body"><div class="t">'+title+' · '+sz(r.size)+'</div><div class="n">'+(r.note?e(r.note):"без подписи")+'</div><div class="b">'+open+'<a class="a" href="'+url(r.name,1)+'" download>Скачать</a><button class="a nt">Подпись</button><button class="a del">Удалить</button></div></div>';
      x.querySelector(".nt").onclick=function(){var t=prompt("Подпись",r.note||"");if(t===null)return;post("/api/arch_note","name="+encodeURIComponent(r.name)+"&text="+encodeURIComponent(t)).then(load)};
      x.querySelector(".del").onclick=function(){if(!confirm("Удалить? Файл пропадёт и с робота."))return;post("/api/arch_del","name="+encodeURIComponent(r.name)).then(load)};
      L.appendChild(x)})
  }).catch(function(err){L.textContent="Не удалось загрузить: "+err})
}
load();
</script></body></html>"""


@app.get("/recs")
async def recs_page():
    return HTMLResponse(ARCH_PAGE, headers={"Cache-Control": "no-store"})


if __name__ == "__main__":
    uvicorn.run(app, host=config.HOST, port=config.PORT, log_level="warning")
