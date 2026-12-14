"""NFS Porsche Unleashed PSP converter: a small local web app (Python standard library only) that turns the user's own
PC copy of Need for Speed: Porsche Unleashed into the data of the native PSP port and can install it straight onto
the PSP's memory stick.

    python converter/server.py          (or the start scripts convert.bat / convert.sh / convert.command)

Steps: the user picks the game folder (the one with Porsche.exe) -> check Porsche.exe (SHA-256 of the supported
version 3.5) and the data folders -> make sure numpy and Pillow are there (installed into build/pydeps if not) ->
convert cars, tracks, sounds, music, movies (tools/convert.py) -> front end (tools/fe_data.py) -> race HUD
(tools/hud_data.py) -> 3D rooms (tools/room_data.py) -> engine loudness (tools/engine_levels.py) -> output/PSP/GAME/
NFS5PSP with the prebuilt EBOOT.PBP -> optionally install onto the PSP (only files that differ are copied).
The game folder is only read. Nothing of the game is contained in this project: every game-derived file is produced
here, on the user's machine, from the user's copy.
"""

from __future__ import annotations

import hashlib
import importlib.util
import json
import os
import queue
import shutil
import subprocess
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
WEB = HERE / "web"
TOOLS = ROOT / "tools"
OUTPUT = ROOT / "output"
DEPS = ROOT / "build" / "pydeps"               # numpy / Pillow when the Python install has none
SETTINGS = ROOT / "build" / "converter.json"   # remembered game folder and PSP path
PORT = int(os.environ.get("NFS5PSP_PORT", "8645"))
FOLDER = "NFS5PSP"
VERSION = "0.1 alpha"

# the one supported version: Porsche.exe of the community patch 3.5 (Porsche 2000 v3.5.20040310)
EXE_SHA256 = "e4684948ca9bfb552a0fc0eeb7024a13bfe67f2e40ebb6ba121ae6a81dd166bb"
EXE_SIZE = 2129965
NEEDED = ("GameData/Track", "GameData/CarModel", "GameData/Sounds", "GameData/Music", "FEData/Art",
          "FEData/Layouts", "FEData/Data", "FEData/Models", "FEData/Movies")


def eboot() -> Path | None:
    """The prebuilt EBOOT.PBP: converter/EBOOT.PBP in a release; in the repository the release build
    (build/release, proto/build.sh RELEASE=1), else the development build."""
    for p in (HERE / "EBOOT.PBP", ROOT / "build" / "release" / "EBOOT.PBP", ROOT / "proto" / "src" / "EBOOT.PBP"):
        if p.is_file():
            return p
    return None


class Job:
    """One conversion or installation at a time; the web page polls its state."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.running = False
        self.step = ""
        self.steps: list[dict] = []
        self.log: list[str] = []
        self.done = False
        self.error = ""
        self.progress = 0.0
        self.game: dict = {}             # check of the picked game folder
        self.install: dict = {}          # state of the last installation onto the PSP

    def say(self, line: str) -> None:
        with self.lock:
            self.log.append(line.rstrip())
            del self.log[:-400]

    def state(self) -> dict:
        with self.lock:
            return {"running": self.running, "step": self.step, "steps": self.steps, "log": self.log[-120:],
                    "done": self.done, "error": self.error, "progress": self.progress, "game": self.game,
                    "output": str(OUTPUT / "PSP" / "GAME" / FOLDER), "install": self.install}


JOB = Job()


# ---- the game folder --------------------------------------------------------------------------------------------

def game_root(p: str) -> Path:
    """The game folder for a path the user gave: the folder itself or Porsche.exe in it."""
    r = Path(p.strip().strip('"')).expanduser()
    return r.parent if r.is_file() else r


def find_ci(root: Path, rel: str) -> Path | None:
    """root/rel with every part matched case-insensitively (copies from CDs or other systems differ in case)."""
    cur = root
    for part in rel.split("/"):
        try:
            hit = next((c for c in cur.iterdir() if c.name.lower() == part.lower()), None)
        except OSError:
            return None
        if hit is None:
            return None
        cur = hit
    return cur


def verify(path: str) -> dict:
    """Check the picked folder; the result goes to JOB.game."""
    with JOB.lock:
        JOB.game = {"path": path, "progress": 0.05}
    root = game_root(path)
    try:
        if not root.is_dir():
            raise ValueError("Folder not found.")
        exe = find_ci(root, "Porsche.exe")
        if exe is None:
            raise ValueError("No Porsche.exe in this folder - pick the game's installation folder.")
        size = exe.stat().st_size
        h = hashlib.sha256()
        with open(exe, "rb") as f:
            done = 0
            while chunk := f.read(1 << 18):
                h.update(chunk)
                done += len(chunk)
                with JOB.lock:
                    JOB.game = {"path": path, "progress": 0.05 + 0.8 * done / max(size, 1)}
        if size != EXE_SIZE or h.hexdigest() != EXE_SHA256:
            raise ValueError(f"Porsche.exe is not the supported version (SHA-256 {h.hexdigest()[:16]}..., "
                             f"{size:,} bytes). Supported: the PC version with the 3.5 community patch "
                             f"(SHA-256 {EXE_SHA256[:8]}...{EXE_SHA256[-6:]}, {EXE_SIZE:,} bytes).")
        missing = [n for n in NEEDED if find_ci(root, n) is None]
        if missing:
            raise ValueError("Game data missing: " + ", ".join(missing) + " - is the installation complete "
                             "(full install, not the minimal one)?")
        r = {"ok": True, "root": str(root), "name": "Need for Speed: Porsche Unleashed (PC, v3.5)"}
    except (ValueError, OSError) as e:
        r = {"ok": False, "message": str(e)}
    with JOB.lock:
        JOB.game = {"path": path, "progress": 1.0, **r}
    return r


class Dialogs:
    """Native folder dialogs (tkinter). They run on the main thread (macOS requires it); the HTTP server runs in a
    background thread and hands requests over. Without tkinter the page falls back to a path field."""

    def __init__(self) -> None:
        self.q: queue.Queue = queue.Queue()
        self.available = importlib.util.find_spec("tkinter") is not None

    def ask(self, kind: str, initial: str = "") -> list[str]:
        if not self.available:
            return []
        done: queue.Queue = queue.Queue()
        self.q.put((kind, initial, done))
        return done.get()

    def serve(self) -> None:
        while True:
            try:
                kind, initial, done = self.q.get(timeout=0.5)
            except queue.Empty:
                continue
            try:
                done.put(self._show(kind, initial))
            except Exception:          # a broken Tk install must not kill the converter
                done.put([])

    @staticmethod
    def _show(kind: str, initial: str) -> list[str]:
        import tkinter
        from tkinter import filedialog
        root = tkinter.Tk()
        root.withdraw()
        root.attributes("-topmost", True)    # in front of the browser
        root.update()
        try:
            title = ("Your PSP's memory stick (the drive with the PSP folder)" if kind == "psp" else
                     "Need for Speed: Porsche Unleashed folder (with Porsche.exe)")
            p = filedialog.askdirectory(parent=root, title=title, initialdir=initial or None, mustexist=True)
            return [p] if p else []
        finally:
            root.destroy()


DIALOGS = Dialogs()


def load_settings() -> dict:
    try:
        return json.loads(SETTINGS.read_text())
    except (OSError, ValueError):
        return {}


def save_settings(**kw) -> None:
    s = load_settings()
    s.update(kw)
    SETTINGS.parent.mkdir(parents=True, exist_ok=True)
    SETTINGS.write_text(json.dumps(s, indent=1))


# ---- conversion ----------------------------------------------------------------------------------------------------

def run(cmd: list[str], cwd: Path = ROOT) -> None:
    JOB.say("$ " + " ".join(str(c) for c in cmd))
    env = dict(os.environ, PYTHONIOENCODING="utf-8", PYTHONUNBUFFERED="1")
    p = subprocess.Popen([str(c) for c in cmd], cwd=cwd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         text=True, encoding="utf-8", errors="replace")
    assert p.stdout
    for line in p.stdout:
        JOB.say(line)
    if p.wait() != 0:
        raise RuntimeError(f"step failed: {Path(str(cmd[3])).name if len(cmd) > 3 else cmd[0]} (exit {p.returncode}) "
                           "- see the log above")


def tool(script: str, *args) -> list:
    """A tool run isolated (python -I: the game files are read by our code only), through converter/run_tool.py,
    which puts tools/ and build/pydeps on the path."""
    return [sys.executable, "-I", HERE / "run_tool.py", TOOLS / script, *args]


def deps_ok() -> tuple[bool, str]:
    sys.path.insert(0, str(DEPS)) if DEPS.is_dir() and str(DEPS) not in sys.path else None
    importlib.invalidate_caches()
    miss = [m for m in ("numpy", "PIL") if importlib.util.find_spec(m) is None]
    if sys.version_info < (3, 9):
        return False, f"Python {sys.version.split()[0]} is too old: 3.9 or newer is needed."
    if miss:
        return False, "Missing Python packages: " + ", ".join("Pillow" if m == "PIL" else m for m in miss) + \
            " (installed automatically when you start)."
    return True, f"Python {sys.version.split()[0]} with numpy and Pillow."


def ensure_deps() -> None:
    ok, msg = deps_ok()
    if ok:
        JOB.say(msg)
        return
    if sys.version_info < (3, 9):
        raise RuntimeError(msg)
    JOB.say("Installing numpy and Pillow into build/pydeps (only for this converter) ...")
    run([sys.executable, "-m", "pip", "install", "--disable-pip-version-check", "--target", str(DEPS),
         "numpy", "Pillow"])
    ok, msg = deps_ok()
    if not ok:
        raise RuntimeError(msg + " Install them with: python -m pip install numpy Pillow")
    JOB.say(msg)


PLAN = ["verify", "deps", "convert", "fe", "hud", "rooms", "levels", "folder"]


def convert(path: str, psp: str | None) -> None:
    plan = PLAN + (["install"] if psp else [])
    with JOB.lock:
        JOB.steps = [{"id": s, "state": "wait"} for s in plan]
    weights = {"verify": 1, "deps": 1, "convert": 30, "fe": 6, "hud": 1, "rooms": 3, "levels": 4, "folder": 1,
               "install": 8}
    total = sum(weights[s] for s in plan)
    pos = 0

    def step(sid: str):
        with JOB.lock:
            JOB.step = sid
            JOB.progress = pos / total
            for s in JOB.steps:
                if s["id"] == sid:
                    s["state"] = "run"

    def finished(sid: str):
        nonlocal pos
        pos += weights[sid]
        with JOB.lock:
            JOB.progress = pos / total
            for s in JOB.steps:
                if s["id"] == sid:
                    s["state"] = "done"

    step("verify")
    r = verify(path)
    if not r["ok"]:
        raise RuntimeError(r["message"])
    game = r["root"]
    JOB.say(f"{game}: {r['name']}")
    eb = eboot()
    if eb is None:
        raise RuntimeError("EBOOT.PBP not found (converter/EBOOT.PBP) - download the release package again.")
    dst = OUTPUT / "PSP" / "GAME" / FOLDER
    data = dst / "data"
    free = shutil.disk_usage(OUTPUT.parent).free
    if free < (1200 << 20):
        raise RuntimeError(f"Not enough free disk space: about 1.2 GB are needed, {free / 2**30:.1f} GB free.")
    finished("verify")
    step("deps")
    ensure_deps()
    finished("deps")
    data.mkdir(parents=True, exist_ok=True)
    step("convert")
    run(tool("convert.py", game, data))
    finished("convert")
    step("fe")
    run(tool("fe_data.py", game, data / "fe"))
    finished("fe")
    step("hud")
    run(tool("hud_data.py", game, data))
    finished("hud")
    step("rooms")
    run(tool("room_data.py", game, data))
    finished("rooms")
    step("levels")
    run(tool("engine_levels.py", game, data))
    finished("levels")
    step("folder")
    shutil.copyfile(eb, dst / "EBOOT.PBP")
    n = sum(1 for _ in data.rglob("*") if _.is_file())
    mb = sum(f.stat().st_size for f in data.rglob("*") if f.is_file()) / 2**20
    JOB.say(f"PSP/GAME/{FOLDER}: EBOOT.PBP + data ({n} files, {mb:.0f} MB) -> {dst}")
    finished("folder")
    if psp:
        step("install")
        install(psp)
        finished("install")
    with JOB.lock:
        JOB.progress = 1.0


# ---- installing onto the PSP --------------------------------------------------------------------------------------

def psp_root(p: str) -> Path:
    """The memory stick root for a path the user gave: the drive itself, its PSP folder or PSP/GAME."""
    r = Path(p).expanduser()
    if r.name.upper() == "GAME" and r.parent.name.upper() == "PSP":
        return r.parent.parent
    if r.name.upper() == "PSP":
        return r.parent
    return r


def detect_psp() -> list[str]:
    """Mounted memory sticks: drives / volumes with a PSP folder."""
    cands: list[Path] = []
    if os.name == "nt":
        import string
        cands = [Path(f"{c}:\\") for c in string.ascii_uppercase[3:]]
    else:
        user = os.environ.get("USER", "")
        for base in ("/Volumes", f"/media/{user}", "/media", f"/run/media/{user}", "/mnt"):
            try:
                cands += [p for p in Path(base).iterdir() if p.is_dir()]
            except OSError:
                pass
    out = []
    for c in cands:
        try:
            if (c / "PSP").is_dir():
                out.append(str(c))
        except OSError:
            pass
    return out


def same_file(a: Path, b: Path) -> bool:
    """b (on the PSP) already holds a's content: equal size and equal bytes (big files: 65 samples of 64 KB spread
    over the file; reading the 127 MB of movies back from a memory stick would take minutes)."""
    try:
        if not b.is_file() or a.stat().st_size != b.stat().st_size:
            return False
        size = a.stat().st_size
        with open(a, "rb") as fa, open(b, "rb") as fb:
            if size <= 4 << 20:
                return fa.read() == fb.read()
            for k in range(65):
                off = min(size - (64 << 10), (size - (64 << 10)) * k // 64)
                fa.seek(off)
                fb.seek(off)
                if hashlib.sha1(fa.read(64 << 10)).digest() != hashlib.sha1(fb.read(64 << 10)).digest():
                    return False
        return True
    except OSError:
        return False


def install(psp: str) -> None:
    """Copy output/PSP/GAME/NFS5PSP onto the memory stick. Only files that differ are written; saves (save/),
    options and logs on the PSP stay untouched. Files are written under a temporary name first."""
    root = psp_root(psp)
    if not root.is_dir():
        raise RuntimeError(f"PSP not found at {root} - is it connected in USB mode?")
    if not (root / "PSP").is_dir():
        raise RuntimeError(f"{root} has no PSP folder - pick the memory stick's drive.")
    src = OUTPUT / "PSP" / "GAME" / FOLDER
    if not (src / "EBOOT.PBP").is_file():
        raise RuntimeError("Nothing to install - convert first.")
    dst = root / "PSP" / "GAME" / FOLDER
    JOB.say(f"== {'new folder' if not dst.exists() else 'updating the folder already on the PSP'} ({dst})")
    with JOB.lock:
        JOB.install = {"running": True, "progress": 0.0, "file": "comparing"}
    files = sorted(f for f in src.rglob("*") if f.is_file())
    work: list[tuple[Path, Path]] = []
    for k, f in enumerate(files):
        t = dst / f.relative_to(src)
        if not same_file(f, t):
            work.append((f, t))
        if k % 50 == 0:
            with JOB.lock:
                JOB.install = {"running": True, "progress": 0.0, "file": f"comparing {k}/{len(files)}"}
    JOB.say(f"   {len(files) - len(work)} file(s) unchanged, {len(work)} to copy")
    need = sum(f.stat().st_size - (t.stat().st_size if t.exists() else 0) for f, t in work)
    free = shutil.disk_usage(root).free
    if need > free - (8 << 20):
        raise RuntimeError(f"Not enough space on the memory stick: {need / 2**20:.0f} MB more needed, "
                           f"{free / 2**20:.0f} MB free.")
    total = sum(f.stat().st_size for f, _ in work) or 1
    done = 0
    t0 = time.time()
    for f, t in work:
        t.parent.mkdir(parents=True, exist_ok=True)
        tmp = t.with_name(t.name + ".part")
        with open(f, "rb") as fi, open(tmp, "wb") as fo:
            while chunk := fi.read(4 << 20):
                fo.write(chunk)
                done += len(chunk)
                with JOB.lock:
                    JOB.install = {"running": True, "progress": done / total, "file": f.name}
            fo.flush()
            os.fsync(fo.fileno())
        os.replace(tmp, t)
    secs = time.time() - t0
    JOB.say(f"Installed: {len(work)} file(s), {total / 2**20:.0f} MB in {secs:.0f} s" if work
            else "Installed: everything was already up to date.")
    with JOB.lock:
        JOB.install = {"running": False, "progress": 1.0, "done": True, "copied": len(work),
                       "target": str(dst)}


def start(fn, *args) -> bool:
    def work():
        try:
            fn(*args)
            with JOB.lock:
                JOB.done = True
        except Exception as e:       # reported to the page
            JOB.say(f"ERROR: {e}")
            with JOB.lock:
                JOB.error = str(e)
                if JOB.install.get("running"):
                    JOB.install = {"running": False, "error": str(e)}
        finally:
            with JOB.lock:
                JOB.running = False
                JOB.step = ""

    with JOB.lock:
        if JOB.running:
            return False
        JOB.running, JOB.done, JOB.error, JOB.log, JOB.progress = True, False, "", [], 0.0
        JOB.install = {}
    threading.Thread(target=work, daemon=True).start()
    return True


def install_only(psp: str) -> None:
    with JOB.lock:
        JOB.steps = [{"id": "install", "state": "run"}]
        JOB.step = "install"
    install(psp)
    with JOB.lock:
        JOB.steps = [{"id": "install", "state": "done"}]
        JOB.progress = 1.0


# ---- web page ------------------------------------------------------------------------------------------------------

class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a) -> None:      # quiet console
        pass

    def send(self, code: int, body: bytes, ctype: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def js(self, obj) -> None:
        self.send(200, json.dumps(obj).encode(), "application/json")

    def do_GET(self) -> None:
        if self.path in ("/", "/index.html"):
            self.send(200, (WEB / "index.html").read_bytes(), "text/html; charset=utf-8")
        elif self.path == "/api/info":
            ok, msg = deps_ok()
            s = load_settings()
            self.js({"python": {"ok": ok or sys.version_info >= (3, 9), "message": msg}, "eboot": eboot() is not None,
                     "dialogs": DIALOGS.available, "psp": s.get("psp", ""), "game": s.get("game", ""),
                     "built": (OUTPUT / "PSP" / "GAME" / FOLDER / "EBOOT.PBP").is_file(), "version": VERSION,
                     "folder": FOLDER, "exe": {"sha256": EXE_SHA256, "size": EXE_SIZE}})
        elif self.path == "/api/status":
            self.js(JOB.state())
        else:
            self.send(404, b"not found", "text/plain")

    def do_POST(self) -> None:
        n = int(self.headers.get("Content-Length", "0") or 0)
        try:
            req = json.loads(self.rfile.read(n) or b"{}")
        except ValueError:
            req = {}
        if self.path == "/api/pick":
            kind = "psp" if req.get("kind") == "psp" else "game"
            self.js({"paths": DIALOGS.ask(kind, load_settings().get(kind, "")), "available": DIALOGS.available})
        elif self.path == "/api/game":
            raw = str(req.get("path", "")).strip().strip('"')
            if raw:
                save_settings(game=raw)
                threading.Thread(target=verify, args=(raw,), daemon=True).start()
            else:
                with JOB.lock:
                    JOB.game = {}
            self.js({"ok": True})
        elif self.path == "/api/psp-detect":
            self.js({"found": detect_psp()})
        elif self.path == "/api/convert":
            psp = req.get("psp") or None
            if psp:
                save_settings(psp=psp)
            game = str(req.get("game", "")).strip()
            self.js({"started": bool(game) and start(convert, game, psp)})
        elif self.path == "/api/install":
            psp = str(req.get("psp", ""))
            save_settings(psp=psp)
            self.js({"started": bool(psp) and start(install_only, psp)})
        elif self.path == "/api/open-output":
            p = OUTPUT / "PSP" / "GAME" / FOLDER
            p = p if p.is_dir() else OUTPUT
            try:
                if sys.platform.startswith("win"):
                    os.startfile(p)          # noqa: S606 (local folder)
                elif sys.platform == "darwin":
                    subprocess.Popen(["open", str(p)])
                else:
                    subprocess.Popen(["xdg-open", str(p)])
            except OSError:
                pass
            self.js({"ok": True})
        else:
            self.send(404, b"not found", "text/plain")


def main() -> None:
    if os.name == "nt":
        import ctypes   # no modal Windows error dialogs that would stall the conversion
        ctypes.windll.kernel32.SetErrorMode(0x0001 | 0x8000)
    srv = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    url = f"http://127.0.0.1:{PORT}/"
    print(f"NFS Porsche Unleashed PSP converter running at {url}  (Ctrl+C to stop)")
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    if not os.environ.get("NFS5PSP_NO_BROWSER"):
        threading.Timer(0.8, lambda: webbrowser.open(url)).start()
    try:
        DIALOGS.serve()              # folder dialogs on the main thread
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
