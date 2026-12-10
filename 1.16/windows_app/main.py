import json
import os
import socket
import sys
import threading
import time
import urllib.request
import webview

import hotspot_win
from tcp_relay import WindowsCompanionBridge, _http_json, list_serial_ports


def _resource_dir() -> str:
    if getattr(sys, "frozen", False) and hasattr(sys, "_MEIPASS"):
        return sys._MEIPASS  # type: ignore[attr-defined]
    return os.path.dirname(os.path.abspath(__file__))


def _app_data_dir() -> str:
    if getattr(sys, "frozen", False):
        return os.path.dirname(os.path.abspath(sys.executable))
    return os.path.dirname(os.path.abspath(__file__))


CFG_PATH = os.path.join(_app_data_dir(), "companion_settings.json")


def normalize_url(raw: str) -> str:
    u = (raw or "").strip().rstrip("/")
    if not u:
        return "http://127.0.0.1:5000"
    if not u.lower().startswith(("http://", "https://")):
        u = "http://" + u
    return u


def load_prefs() -> dict:
    if os.path.isfile(CFG_PATH):
        try:
            with open(CFG_PATH, "r", encoding="utf-8") as f:
                d = json.load(f)
                d["backend_url"] = normalize_url(d.get("backend_url", ""))
                return d
        except Exception:
            pass
    return {"backend_url": "http://127.0.0.1:5000", "device_name": socket.gethostname()}


def save_prefs(d: dict):
    try:
        with open(CFG_PATH, "w", encoding="utf-8") as f:
            json.dump(d, f, indent=2)
    except OSError:
        pass


class DesktopApi:
    """Only public methods are exposed to JS; all internal objects MUST be prefixed with '_'."""

    def __init__(self, bridge: WindowsCompanionBridge, prefs: dict):
        self._bridge = bridge
        self._prefs = prefs
        self._logs: list[str] = []
        self._lock = threading.Lock()
        self._hotspot_cache: dict = {"ok": False, "active": False, "state": "Checking...", "ip": ""}
        threading.Thread(target=self._hotspot_poll_loop, daemon=True).start()

    def _add_log(self, msg: str):
        with self._lock:
            self._logs.append(str(msg))
            if len(self._logs) > 200:
                self._logs.pop(0)

    def _hotspot_poll_loop(self):
        while True:
            try:
                hs = hotspot_win.get_hotspot_status()
                with self._lock:
                    self._hotspot_cache = hs
                self._bridge.set_hotspot_info(bool(hs.get("active")), str(hs.get("ip") or ""))
            except Exception as exc:
                with self._lock:
                    self._hotspot_cache = {"ok": False, "active": False, "state": "Error", "error": str(exc)}
            time.sleep(5.0)

    def get_state(self) -> dict:
        with self._lock:
            recent = list(self._logs[-60:])
            hs = dict(self._hotspot_cache)
        return {
            "bridge": self._bridge.get_status(),
            "hotspot": hs,
            "ports": list_serial_ports(),
            "logs": recent,
        }

    def set_backend(self, url: str) -> dict:
        clean = normalize_url(url)
        self._prefs["backend_url"] = clean
        save_prefs(self._prefs)
        self._bridge.set_backend_url(clean)
        self._add_log(f"Connecting to {clean}...")
        return {"ok": True, "backend_url": clean}

    def toggle_tcp_mode(self, mode: str) -> dict:
        try:
            res = _http_json(
                f"{self._bridge.backend_url}/api/tcp/mode",
                method="POST",
                payload={"mode": mode},
                timeout=8,
            )
            if mode == "companion":
                self._bridge.start_tcp()
            else:
                self._bridge.stop_tcp()
            return res
        except Exception as exc:
            self._add_log(f"Mode switch failed: {exc}")
            return {"ok": False, "error": str(exc)}

    def toggle_local_tcp(self, enable: bool) -> dict:
        if enable:
            self._bridge.start_tcp()
        else:
            self._bridge.stop_tcp()
        return {"ok": True, "running": self._bridge._tcp_enabled}

    def toggle_hotspot(self, enable: bool) -> dict:
        res = hotspot_win.start_hotspot() if enable else hotspot_win.stop_hotspot()
        with self._lock:
            self._hotspot_cache = res
        self._bridge.set_hotspot_info(bool(res.get("active")), str(res.get("ip") or ""))
        self._add_log(f"Hotspot -> {res.get('state')} {res.get('ssid', '')} {res.get('ip', '')}")
        return res

    def open_hotspot_settings(self) -> dict:
        hotspot_win.open_hotspot_settings()
        return {"ok": True}

    def flash_active_ino(self, preferred_port: str = "") -> dict:
        def _worker():
            try:
                self._bridge.stop_tcp()
                url = f"{self._bridge.backend_url}/api/ino/download"
                with urllib.request.urlopen(url, timeout=15) as resp:
                    code_txt = resp.read().decode("utf-8", errors="replace")
                ok, out, port = self._bridge.flash_local(
                    code_text=code_txt,
                    filename="active.ino",
                    preferred_port=preferred_port,
                    wait_timeout=60,
                    progress_cb=self._add_log,
                )
                self._add_log(f"Flash {'DONE' if ok else 'FAILED'} on {port}: {out[-200:]}")
            except Exception as exc:
                self._add_log(f"Flash error: {exc}")

        threading.Thread(target=_worker, daemon=True).start()
        return {"ok": True, "message": "Started flashing active .ino..."}


def main():
    prefs = load_prefs()
    api_holder = {}

    def on_log(m):
        if "api" in api_holder:
            api_holder["api"]._add_log(m)

    bridge = WindowsCompanionBridge(prefs["backend_url"], prefs["device_name"], on_log=on_log)
    api = DesktopApi(bridge, prefs)
    api_holder["api"] = api

    shell_path = os.path.join(_resource_dir(), "shell_ui.html")
    with open(shell_path, "r", encoding="utf-8") as f:
        shell_html = f.read()

    webview.settings["ALLOW_DOWNLOADS"] = True
    webview.create_window(
        "Error 404 — Ground Station & Companion",
        html=shell_html,
        js_api=api,
        width=1480,
        height=900,
        background_color="#0d1117",
    )
    webview.start(debug=False)


if __name__ == "__main__":
    main()