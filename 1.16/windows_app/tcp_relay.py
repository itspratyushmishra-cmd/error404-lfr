import json
import os
import queue
import shutil
import socket
import subprocess
import tempfile
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid

import serial.tools.list_ports
from stk500v2 import Stk500v2Flasher


def _http_json(url: str, method: str = "GET", payload: dict | None = None, timeout: int = 15) -> dict:
    data = json.dumps(payload).encode("utf-8") if payload is not None else None
    headers = {"Accept": "application/json"}
    if data is not None:
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        raw = resp.read().decode("utf-8", errors="ignore")
        return json.loads(raw) if raw.strip() else {}


def list_serial_ports() -> list[dict]:
    out = []
    for p in serial.tools.list_ports.comports():
        out.append({
            "port": p.device,
            "description": p.description or "",
            "hwid": p.hwid or "",
            "vid": p.vid,
            "pid": p.pid,
        })
    return out


def find_local_arduino_cli() -> str | None:
    found = shutil.which("arduino-cli")
    if found:
        return found
    if os.name == "nt":
        for c in (
            os.path.join(os.environ.get("ProgramFiles", r"C:\Program Files"), "Arduino CLI", "arduino-cli.exe"),
            os.path.join(os.environ.get("LOCALAPPDATA", ""), "Programs", "arduino-cli", "arduino-cli.exe"),
            os.path.join(os.environ.get("ProgramFiles", r"C:\Program Files"), "Arduino IDE", "resources", "app", "lib", "backend", "resources", "arduino-cli.exe"),
            os.path.join(os.environ.get("LOCALAPPDATA", ""), "Programs", "Arduino IDE", "resources", "app", "lib", "backend", "resources", "arduino-cli.exe"),
        ):
            if c and os.path.isfile(c):
                return c
    return None


def pick_arduino_port(preferred_port: str = "") -> str | None:
    ports = list_serial_ports()
    if preferred_port:
        for p in ports:
            if p["port"].lower() == preferred_port.lower():
                return p["port"]
        return None
    for p in ports:
        desc = (p["description"] + " " + p["hwid"]).lower()
        if any(k in desc for k in ("mega", "arduino", "2341", "ch340", "1a86", "cp210", "ftdi")):
            return p["port"]
    non_com1 = [p["port"] for p in ports if p["port"].upper() != "COM1"]
    return non_com1[-1] if non_com1 else None


class WindowsCompanionBridge:
    def __init__(self, backend_url: str, device_name: str, on_log=None, on_status=None):
        self.backend_url = backend_url.rstrip("/")
        self.device_id = f"win_{uuid.getnode():x}"
        self.device_name = device_name or socket.gethostname()
        self.on_log = on_log or (lambda m: None)
        self.on_status = on_status or (lambda s: None)

        self.tcp_port = 65432
        self._stop_all = threading.Event()
        self._tcp_lock = threading.Lock()
        self._tcp_enabled = False
        self._tcp_resume = threading.Event()
        self._server_sock: socket.socket | None = None
        self._esp_sock: socket.socket | None = None
        self._esp_ip = ""
        self._esp_connected = False
        self._hotspot_active = False
        self._hotspot_ip = ""
        self._backend_connected = False
        self._tcp_mode = "backend"
        self._lines_sent = 0
        self._line_queue: queue.Queue[str] = queue.Queue(maxsize=4000)

        threading.Thread(target=self._tcp_server_loop, daemon=True).start()
        threading.Thread(target=self._telemetry_flusher_loop, daemon=True).start()
        threading.Thread(target=self._heartbeat_loop, daemon=True).start()
        threading.Thread(target=self._sse_command_loop, daemon=True).start()

    def set_backend_url(self, url: str):
        self.backend_url = url.strip().rstrip("/")
        self.on_log(f"Backend URL set to {self.backend_url}")

    def set_hotspot_info(self, active: bool, ip: str = ""):
        self._hotspot_active = active
        self._hotspot_ip = ip
        self._emit_status()

    def get_status(self) -> dict:
        return {
            "device_id": self.device_id,
            "device_name": self.device_name,
            "backend_url": self.backend_url,
            "backend_connected": self._backend_connected,
            "tcp_mode": self._tcp_mode,
            "tcp_running": self._tcp_enabled,
            "esp_connected": self._esp_connected,
            "esp_ip": self._esp_ip,
            "hotspot_active": self._hotspot_active,
            "hotspot_ip": self._hotspot_ip,
            "lines_sent": self._lines_sent,
            "ports": [p["port"] for p in list_serial_ports()],
        }

    def _emit_status(self):
        self.on_status(self.get_status())

    def start_tcp(self):
        with self._tcp_lock:
            self._tcp_enabled = True
            self._tcp_resume.set()
        self.on_log(f"Local TCP server ON (0.0.0.0:{self.tcp_port})")
        self._emit_status()

    def stop_tcp(self):
        with self._tcp_lock:
            self._tcp_enabled = False
            self._tcp_resume.clear()
            s = self._server_sock
            self._server_sock = None
            esp = self._esp_sock
            self._esp_sock = None
        for sock in (s, esp):
            if sock:
                try:
                    sock.close()
                except OSError:
                    pass
        self._esp_connected = False
        self._esp_ip = ""
        self.on_log("Local TCP server OFF")
        self._emit_status()

    def _send_to_esp(self, packet: str):
        with self._tcp_lock:
            esp = self._esp_sock
        if not esp:
            self.on_log("Cannot send $CFG: no ESP connected locally.")
            return
        try:
            if not packet.endswith("\n"):
                packet += "\n"
            esp.sendall(packet.encode("utf-8"))
            self.on_log(f"[TX->ESP] {packet.strip()}")
        except OSError as exc:
            self.on_log(f"TCP send to ESP failed: {exc}")

    def _tcp_server_loop(self):
        while not self._stop_all.is_set():
            self._tcp_resume.wait(timeout=0.5)
            if not self._tcp_enabled:
                continue
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            try:
                s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                s.bind(("0.0.0.0", self.tcp_port))
                s.listen(2)
                s.settimeout(1.0)
                with self._tcp_lock:
                    if not self._tcp_enabled:
                        s.close()
                        continue
                    self._server_sock = s
                self.on_log(f"Listening for ESP8266 on 0.0.0.0:{self.tcp_port}")
                while self._tcp_enabled and not self._stop_all.is_set():
                    try:
                        conn, addr = s.accept()
                    except socket.timeout:
                        continue
                    except OSError:
                        break
                    conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    threading.Thread(target=self._handle_esp, args=(conn, addr), daemon=True).start()
            except OSError as exc:
                self.on_log(f"TCP bind error on :{self.tcp_port} ({exc}) — switch Backend to Companion mode.")
                time.sleep(2.0)
            finally:
                with self._tcp_lock:
                    if self._server_sock is s:
                        self._server_sock = None
                try:
                    s.close()
                except OSError:
                    pass

    def _handle_esp(self, conn: socket.socket, addr):
        with self._tcp_lock:
            old = self._esp_sock
            self._esp_sock = conn
        if old and old is not conn:
            try:
                old.close()
            except OSError:
                pass
        self._esp_connected = True
        self._esp_ip = addr[0]
        self.on_log(f"ESP connected from {addr[0]}:{addr[1]}")
        self._emit_status()
        self._notify_esp_event(True, addr[0])

        buf = ""
        try:
            while self._tcp_enabled and not self._stop_all.is_set():
                chunk = conn.recv(2048)
                if not chunk:
                    break
                buf += chunk.decode("utf-8", errors="ignore")
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    if line.strip():
                        try:
                            self._line_queue.put_nowait(line)
                        except queue.Full:
                            pass
                if len(buf) > 4096:
                    buf = buf[-1024:]
        except OSError:
            pass
        finally:
            with self._tcp_lock:
                if self._esp_sock is conn:
                    self._esp_sock = None
            try:
                conn.close()
            except OSError:
                pass
            self._esp_connected = False
            self._esp_ip = ""
            self.on_log(f"ESP disconnected ({addr[0]})")
            self._emit_status()
            self._notify_esp_event(False, "")

    def _notify_esp_event(self, connected: bool, esp_ip: str):
        try:
            _http_json(
                f"{self.backend_url}/api/companion/esp_event",
                method="POST",
                payload={
                    "device_id": self.device_id,
                    "device_name": self.device_name,
                    "platform": "windows",
                    "connected": connected,
                    "esp_ip": esp_ip,
                },
                timeout=8,
            )
        except Exception as exc:
            self.on_log(f"ESP event relay error: {exc}")

    def _telemetry_flusher_loop(self):
        while not self._stop_all.is_set():
            batch = []
            try:
                first = self._line_queue.get(timeout=0.05)
                batch.append(first)
                deadline = time.monotonic() + 0.04
                while len(batch) < 40 and time.monotonic() < deadline:
                    try:
                        batch.append(self._line_queue.get_nowait())
                    except queue.Empty:
                        break
            except queue.Empty:
                continue
            try:
                _http_json(
                    f"{self.backend_url}/api/companion/telemetry",
                    method="POST",
                    payload={"device_id": self.device_id, "lines": batch},
                    timeout=8,
                )
                self._lines_sent += len(batch)
            except Exception:
                pass

    def _handle_command(self, cmd: dict):
        ctype = cmd.get("type")
        if ctype == "tx_cfg":
            self._send_to_esp(str(cmd.get("packet") or ""))
        elif ctype == "tcp_control":
            if cmd.get("action") == "start":
                self.start_tcp()
            elif cmd.get("action") == "stop":
                self.stop_tcp()
        elif ctype == "sync_state":
            self._tcp_mode = cmd.get("tcp_mode", "backend")
            if cmd.get("tcp_should_run"):
                if not self._tcp_enabled:
                    self.start_tcp()
            elif self._tcp_mode == "backend" and self._tcp_enabled:
                self.stop_tcp()
            self._emit_status()
        elif ctype == "upload_firmware":
            threading.Thread(target=self._run_remote_upload, args=(cmd,), daemon=True).start()

    def _heartbeat_loop(self):
        while not self._stop_all.is_set():
            try:
                res = _http_json(
                    f"{self.backend_url}/api/companion/heartbeat",
                    method="POST",
                    payload={
                        "device_id": self.device_id,
                        "device_name": self.device_name,
                        "platform": "windows",
                        "tcp_running": self._tcp_enabled,
                        "esp_connected": self._esp_connected,
                        "esp_ip": self._esp_ip,
                        "hotspot_active": self._hotspot_active,
                        "hotspot_ip": self._hotspot_ip,
                        "can_upload": True,
                        "arduino_ports": [p["port"] for p in list_serial_ports()],
                    },
                    timeout=6,
                )
                self._backend_connected = True
                self._tcp_mode = res.get("tcp_mode", "backend")
                for cmd in res.get("commands") or []:
                    self._handle_command(cmd)
            except Exception:
                self._backend_connected = False
            self._emit_status()
            time.sleep(3.0)

    def _sse_command_loop(self):
        while not self._stop_all.is_set():
            url = (
                f"{self.backend_url}/api/companion/commands/stream?"
                f"device_id={urllib.parse.quote(self.device_id)}"
                f"&device_name={urllib.parse.quote(self.device_name)}&platform=windows"
            )
            try:
                req = urllib.request.Request(url, headers={"Accept": "text/event-stream"})
                with urllib.request.urlopen(req, timeout=30) as resp:
                    for raw in resp:
                        if self._stop_all.is_set():
                            break
                        line = raw.decode("utf-8", errors="ignore").strip()
                        if line.startswith("data:"):
                            payload = json.loads(line[5:].strip())
                            self._handle_command(payload)
            except Exception:
                time.sleep(2.0)

    def flash_local(
        self,
        code_text: str = "",
        hex_text: str = "",
        filename: str = "sketch.ino",
        fqbn: str = "arduino:avr:mega",
        preferred_port: str = "",
        wait_timeout: int = 60,
        progress_cb=None,
    ) -> tuple[bool, str, str]:
        log = progress_cb or self.on_log
        deadline = time.monotonic() + max(5, int(wait_timeout or 60))
        port = None
        notified = False
        while True:
            port = pick_arduino_port(preferred_port)
            if port:
                break
            if time.monotonic() >= deadline:
                return False, f"Timed out waiting for Arduino USB port ({preferred_port or 'auto'}).", ""
            if not notified:
                notified = True
                log("Waiting for Arduino Mega USB port... Plug in the robot now.")
            time.sleep(1.5)

        cli = find_local_arduino_cli()
        if cli and code_text.strip():
            log(f"Flashing {filename} on {port} using local arduino-cli ({fqbn})...")
            stem = os.path.splitext(os.path.basename(filename))[0] or "sketch"
            tmp = tempfile.mkdtemp(prefix="e404_winflash_")
            sdir = os.path.join(tmp, stem)
            os.makedirs(sdir, exist_ok=True)
            with open(os.path.join(sdir, f"{stem}.ino"), "w", encoding="utf-8", newline="\n") as f:
                f.write(code_text)
            try:
                res = subprocess.run(
                    [cli, "compile", "--upload", "--fqbn", fqbn, "--port", port, sdir],
                    capture_output=True, text=True, timeout=180,
                )
                out = ((res.stdout or "") + "\n" + (res.stderr or "")).strip()
                return res.returncode == 0, out, port
            finally:
                shutil.rmtree(tmp, ignore_errors=True)

        if not hex_text.strip() and code_text.strip():
            log("Local arduino-cli not found — compiling .hex on backend server...")
            res = _http_json(
                f"{self.backend_url}/api/compile_hex",
                method="POST",
                payload={"code": code_text, "filename": filename, "fqbn": fqbn},
                timeout=150,
            )
            if not res.get("ok") or not res.get("hex"):
                return False, f"Backend .hex compile failed: {res.get('error', 'unknown')}", port
            hex_text = res["hex"]

        if not hex_text.strip():
            return False, "No .hex or .ino available to flash.", port

        ok, msg = Stk500v2Flasher(port).flash_hex(hex_text, log_cb=log)
        return ok, msg, port

    def _run_remote_upload(self, cmd: dict):
        job_id = cmd.get("job_id", "")

        def report(msg: str):
            self.on_log(f"[UPLOAD] {msg}")
            try:
                _http_json(
                    f"{self.backend_url}/api/companion/upload_progress",
                    method="POST",
                    payload={"job_id": job_id, "message": msg},
                    timeout=8,
                )
            except Exception:
                pass

        ok, out, port = self.flash_local(
            code_text=cmd.get("code", ""),
            hex_text=cmd.get("hex", ""),
            filename=cmd.get("filename", "sketch.ino"),
            fqbn=cmd.get("fqbn", "arduino:avr:mega"),
            preferred_port=cmd.get("preferred_port", ""),
            wait_timeout=int(cmd.get("wait_timeout", 90)),
            progress_cb=report,
        )
        try:
            _http_json(
                f"{self.backend_url}/api/companion/upload_result",
                method="POST",
                payload={"job_id": job_id, "ok": ok, "port": port, "output": out},
                timeout=15,
            )
        except Exception as exc:
            self.on_log(f"Failed to report upload result: {exc}")
