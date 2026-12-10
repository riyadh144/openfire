"""Web UI server: static files plus one WebSocket for commands and live status. Standard library only.

Messages (JSON):
  browser -> server  {"id": 7, "cmd": "jog_start", "args": {"dx": 1, "dy": 0, "fast": false}}
  server -> browser  {"type": "reply", "id": 7, "ok": true, "result": ...} or {"ok": false, "error": "..."}
                     {"type": "status", ...}  20 times a second
                     {"type": "program", ...}  {"type": "settings", ...}  {"type": "log", ...}

Security: binds to 127.0.0.1 by default, and the WebSocket only accepts pages served by this server
(Origin must match Host), so another website open in the browser cannot drive the machine.
There is no login: only use --host 0.0.0.0 on a network you trust.
"""

import base64
import hashlib
import json
import socket
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

from .app import Machine, MachineError
from .controller import ControllerError
from . import cutchart
from .cam import CamError
from .runner import RunnerError

STATIC = Path(__file__).resolve().parent / "static"
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
MAX_MESSAGE = 32 * 1024 * 1024
STATUS_HZ = 20
CONTENT_TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
                 ".css": "text/css; charset=utf-8", ".svg": "image/svg+xml", ".ico": "image/x-icon"}


class WebSocket:
    """Minimal RFC 6455 server side: text frames, fragmentation, ping/pong, close."""

    def __init__(self, sock):
        self.sock = sock
        self.lock = threading.Lock()
        self.closed = False

    def _read(self, n):
        buf = b""
        while len(buf) < n:
            chunk = self.sock.recv(n - len(buf))
            if not chunk:
                raise ConnectionError("socket closed")
            buf += chunk
        return buf

    def _send_frame(self, opcode, payload):
        n = len(payload)
        if n < 126:
            header = struct.pack("!BB", 0x80 | opcode, n)
        elif n < 65536:
            header = struct.pack("!BBH", 0x80 | opcode, 126, n)
        else:
            header = struct.pack("!BBQ", 0x80 | opcode, 127, n)
        with self.lock:
            if self.closed:
                raise ConnectionError("closed")
            self.sock.sendall(header + payload)

    def send(self, text):
        self._send_frame(0x1, text.encode())

    def recv(self):
        """Next text message, or None when the connection closes."""
        parts, total = [], 0
        try:
            while True:
                b0, b1 = self._read(2)
                fin, opcode = b0 & 0x80, b0 & 0x0F
                n = b1 & 0x7F
                if n == 126:
                    n = struct.unpack("!H", self._read(2))[0]
                elif n == 127:
                    n = struct.unpack("!Q", self._read(8))[0]
                if not b1 & 0x80:
                    raise ConnectionError("client frames must be masked")
                total += n
                if total > MAX_MESSAGE:
                    raise ConnectionError("message too large")
                mask = self._read(4)
                data = bytearray(self._read(n))
                for i in range(n):
                    data[i] ^= mask[i & 3]
                if opcode == 0x8:
                    self.close()
                    return None
                if opcode == 0x9:
                    self._send_frame(0xA, bytes(data))
                    continue
                if opcode == 0xA:
                    continue
                parts.append(bytes(data))
                if fin:
                    return b"".join(parts).decode()
        except (ConnectionError, OSError, UnicodeDecodeError):
            self.closed = True
            return None

    def close(self):
        try:
            self._send_frame(0x8, b"")
        except (ConnectionError, OSError):
            pass
        self.closed = True


class WebServer:
    def __init__(self, machine: Machine, host="127.0.0.1", port=8080):
        self.machine = machine
        self.clients = set()
        self.clients_lock = threading.Lock()
        machine.on_log = lambda entry: self.broadcast({"type": "log", **entry})
        machine.on_program = lambda prog: self.broadcast(self._program_msg(prog))
        machine.on_settings = lambda s: self.broadcast(self._settings_msg())
        server = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, *args):
                pass

            def do_GET(self):
                if self.path == "/ws" and self.headers.get("Upgrade", "").lower() == "websocket":
                    return server._handle_ws(self)
                server._serve_static(self)

        self.httpd = ThreadingHTTPServer((host, port), Handler)
        self.httpd.daemon_threads = True
        self.address = self.httpd.server_address
        self._stop = threading.Event()
        self._status_thread = threading.Thread(target=self._status_loop, name="status-broadcast", daemon=True)

    # ------------------------------------------------------------------ lifecycle
    def serve_forever(self):
        self._status_thread.start()
        self.httpd.serve_forever(poll_interval=0.2)

    def start_background(self):
        threading.Thread(target=self.serve_forever, name="http", daemon=True).start()
        return self

    def shutdown(self):
        self._stop.set()
        self.httpd.shutdown()
        self.httpd.server_close()
        with self.clients_lock:
            for ws in list(self.clients):
                ws.close()

    # ------------------------------------------------------------------ http
    def _serve_static(self, h):
        path = urlsplit(h.path).path
        if path == "/":
            path = "/index.html"
        f = (STATIC / path.lstrip("/")).resolve()
        if STATIC not in f.parents or not f.is_file():
            body = b"not found"
            h.send_response(404)
            h.send_header("Content-Type", "text/plain")
        else:
            body = f.read_bytes()
            h.send_response(200)
            h.send_header("Content-Type", CONTENT_TYPES.get(f.suffix, "application/octet-stream"))
        h.send_header("Content-Length", str(len(body)))
        h.send_header("Cache-Control", "no-store")
        h.send_header("X-Content-Type-Options", "nosniff")
        h.end_headers()
        h.wfile.write(body)

    def _origin_ok(self, h):
        origin, host = h.headers.get("Origin"), h.headers.get("Host")
        if not origin or not host:
            return False
        return urlsplit(origin).netloc.lower() == host.lower()

    def _handle_ws(self, h):
        key = h.headers.get("Sec-WebSocket-Key")
        if not key or not self._origin_ok(h):
            h.send_response(403)
            h.send_header("Content-Length", "0")
            h.end_headers()
            return
        accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode()).digest()).decode()
        h.send_response(101, "Switching Protocols")
        h.send_header("Upgrade", "websocket")
        h.send_header("Connection", "Upgrade")
        h.send_header("Sec-WebSocket-Accept", accept)
        h.end_headers()
        h.wfile.flush()
        h.close_connection = True
        sock = h.connection
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        ws = WebSocket(sock)
        m = self.machine
        try:
            ws.send(json.dumps({"type": "charts", "charts": cutchart.summary(m.charts)}))
            ws.send(json.dumps(self._settings_msg()))
            if m.program:
                ws.send(json.dumps(self._program_msg(m.program)))
            for entry in list(m.logs)[-50:]:
                ws.send(json.dumps({"type": "log", **entry}))
            ws.send(json.dumps({"type": "status", **m.snapshot()}))
        except (ConnectionError, OSError):
            return
        with self.clients_lock:
            self.clients.add(ws)
        try:
            while True:
                text = ws.recv()
                if text is None:
                    break
                self._dispatch(ws, text)
        finally:
            with self.clients_lock:
                self.clients.discard(ws)
            m.jog_stop()                       # dead-man: a browser going away stops any jog

    # ------------------------------------------------------------------ messages
    def _settings_msg(self):
        return {"type": "settings", "settings": self.machine.settings, "cut": self.machine.cut_recommendation()}

    def _program_msg(self, prog):
        return {"type": "program", "name": prog["name"], "text": prog["text"],
                "info": prog["info"], "preview": prog["preview"], "cam": prog.get("cam")}

    def _dispatch(self, ws, text):
        m = self.machine
        try:
            msg = json.loads(text)
            cmd, args, mid = msg.get("cmd"), msg.get("args") or {}, msg.get("id")
        except (ValueError, AttributeError):
            return
        handlers = {
            "enable": m.enable, "estop": m.estop, "stop": m.stop,
            "jog_start": lambda dx, dy, fast=False: m.jog_start(float(dx), float(dy), bool(fast)),
            "jog_keepalive": m.jog_keepalive, "jog_stop": m.jog_stop,
            "jog_step": lambda dx, dy, dist, fast=False: m.jog_step(float(dx), float(dy), float(dist), bool(fast)),
            "zero": lambda axes="xy": m.zero(str(axes).lower()),
            "goto_zero": m.goto_zero, "goto": lambda x, y: m.goto_work(x, y), "set_home": m.set_machine_home,
            "load": lambda name, text, cam=None: (m.load_dxf(str(name), str(text), cam)
                                                  if str(name).lower().endswith(".dxf")
                                                  else m.load_step(str(name), str(text), cam)
                                                  if str(name).lower().endswith((".step", ".stp"))
                                                  else m.load_program(str(name), str(text))),
            "cam": lambda settings: m.regenerate(dict(settings)),
            "cut_setup": lambda chart, material, row, nozzle="", torch_height_in=None:
                m.set_cut_setup(str(chart), str(material), str(row), str(nozzle), torch_height_in),
            "kerf_measured": lambda measured: m.calibrate_kerf(float(measured)),
            "test_square": m.load_test_square,
            "start": lambda start_line=None, snap_to_pierce=True: m.start_program(start_line, snap_to_pierce), "hold": m.hold, "resume": m.resume,
            "override": lambda value: m.set_override(value),
            "settings": lambda values: m.update_settings(dict(values)),
        }
        fn = handlers.get(cmd)
        try:
            if fn is None:
                raise MachineError(f"unknown command {cmd!r}")
            result = fn(**args)
            reply = {"type": "reply", "id": mid, "ok": True, "result": result}
        except (MachineError, ControllerError, RunnerError, CamError, ValueError, TypeError, KeyError) as e:
            reply = {"type": "reply", "id": mid, "ok": False, "error": str(e)}
        if mid is not None:
            try:
                ws.send(json.dumps(reply))
            except (ConnectionError, OSError):
                pass

    def broadcast(self, obj):
        text = json.dumps(obj)
        with self.clients_lock:
            clients = list(self.clients)
        for ws in clients:
            try:
                ws.send(text)
            except (ConnectionError, OSError):
                with self.clients_lock:
                    self.clients.discard(ws)

    def _status_loop(self):
        while not self._stop.is_set():
            t0 = time.monotonic()
            if self.clients:
                self.broadcast({"type": "status", **self.machine.snapshot()})
            self._stop.wait(max(0.0, 1 / STATUS_HZ - (time.monotonic() - t0)))
