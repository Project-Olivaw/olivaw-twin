"""The viewer's server: the runs on disk, and the live run, to a browser on this computer.

Only the standard library. It listens on 127.0.0.1, only reads, and serves files from two folders:
the runs and the built viewer. Live data goes out as server-sent events, which every browser speaks.

  GET /api/runs                       the list, newest first
  GET /api/run/<file>                 everything but the numbers: who, what, signals, events, scene
  GET /api/run/<file>/signals?s=a,b   binary, float32: see `pack`
  GET /api/run/<file>/poses           binary, float32: t, then 7 numbers per body, row after row
  GET /api/compare?a=<file>&b=<file>  one run over the other
  GET /api/mesh/<name>                the robot's real shapes, when there are any
  GET /api/live                       what the recorder hears, as it hears it
"""

from __future__ import annotations

import contextlib
import json
import math
import queue
import threading
import time
from collections import OrderedDict
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, unquote, urlparse

import numpy as np

from .fit.compare import compare
from .log import Run, known, read
from .sim.params import ROBOTS

VIEWER = Path(__file__).resolve().parents[3] / "viewer" / "dist"
TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript", ".css": "text/css", ".svg": "image/svg+xml",
         ".json": "application/json", ".woff2": "font/woff2", ".png": "image/png", ".wasm": "application/wasm"}


def clean(x: Any) -> Any:
    """JSON has no NaN or infinity."""
    if isinstance(x, float):
        return x if math.isfinite(x) else None
    if isinstance(x, dict):
        return {k: clean(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [clean(v) for v in x]
    return x


def _parsed(meta: dict[str, str]) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for k, v in meta.items():
        try:
            out[k] = json.loads(v) if v[:1] in "{[" else v
        except ValueError:
            out[k] = v
    return out


class Library:
    """The runs of one folder. Keeps the last few open, by date, so a file that grows is read again."""

    def __init__(self, folder: Path) -> None:
        self.folder = folder.resolve()
        self._open: OrderedDict[tuple[str, int, int], Run] = OrderedDict()
        self._lock = threading.Lock()

    def path(self, name: str) -> Path:
        p = (self.folder / name).resolve()
        if not p.is_relative_to(self.folder) or p.suffix != ".mcap" or not p.is_file():
            raise FileNotFoundError(name)
        return p

    def get(self, name: str) -> Run:
        p = self.path(name)
        st = p.stat()
        key = (str(p), st.st_mtime_ns, st.st_size)
        with self._lock:
            if key not in self._open:
                self._open[key] = read(p)
                while len(self._open) > 4:
                    self._open.popitem(last=False)
            self._open.move_to_end(key)
            return self._open[key]

    def listing(self) -> list[dict[str, Any]]:
        out = []
        for p in sorted(self.folder.rglob("*.mcap"), key=lambda p: p.stat().st_mtime, reverse=True)[:500]:
            name = str(p.relative_to(self.folder))
            try:
                head = _head(p)
            except (ValueError, OSError):
                continue
            out.append({"file": name, "bytes": p.stat().st_size, "robot": head.get("robot"), "source": head.get("source"),
                        "started": head.get("started"), "scenario": (_parsed(head).get("scenario") or {}).get("name", "")
                        if head.get("scenario") else "", "note": head.get("note", "")})
        return out


def _head(path: Path) -> dict[str, str]:
    """Only the first record: enough for a list, whatever the size of the file."""
    from mcap.records import Metadata
    from mcap.stream_reader import StreamReader

    with path.open("rb") as f:
        for r in StreamReader(f).records:
            if isinstance(r, Metadata) and r.name == "olivaw":
                return r.metadata
    raise ValueError("not an Olivaw run")


def about(run: Run, name: str) -> dict[str, Any]:
    signals = []
    for s in run.signals():
        t, v = run.get(s)
        ok = v[np.isfinite(v)]
        signals.append({"name": s, "unit": run.unit(s), "meaning": (known(s) or ("", ""))[1], "n": len(t),
                        "min": float(ok.min()) if len(ok) else None, "max": float(ok.max()) if len(ok) else None})
    return {"file": name, "robot": run.robot, "source": run.source, "duration": run.duration, "complete": run.complete,
            "meta": _parsed(run.meta), "end": _parsed(run.end), "signals": signals, "events": run.events,
            "scene": run.scene, "poses": len(run.poses_t)}


def pack(run: Run, names: list[str]) -> bytes:
    """For each signal: the count as int32, then its times, then its values, all little-endian float32."""
    parts = []
    for s in names:
        t, v = run.get(s)
        parts += [np.array([len(t)], "<i4").tobytes(), t.astype("<f4").tobytes(), v.astype("<f4").tobytes()]
    return b"".join(parts)


class Live:
    """Hands every message of the recorder to every browser that listens. A slow browser loses messages, not the recorder."""

    def __init__(self) -> None:
        self._queues: list[queue.Queue[dict[str, Any]]] = []
        self._lock = threading.Lock()
        self.head: dict[str, Any] | None = None

    def tell(self, message: dict[str, Any]) -> None:
        if message.get("kind") == "start":
            self.head = message
        with self._lock:
            for q in self._queues:
                with contextlib.suppress(queue.Full):
                    q.put_nowait(message)

    def listen(self) -> queue.Queue[dict[str, Any]]:
        q: queue.Queue[dict[str, Any]] = queue.Queue(maxsize=5000)
        with self._lock:
            self._queues.append(q)
        if self.head:
            q.put_nowait(self.head)
        return q

    def leave(self, q: queue.Queue[dict[str, Any]]) -> None:
        with self._lock:
            self._queues.remove(q)


class _Handler(BaseHTTPRequestHandler):
    library: Library
    live: Live
    protocol_version = "HTTP/1.1"

    def log_message(self, format: str, *args: Any) -> None:
        pass

    def do_GET(self) -> None:
        # Another web page must not be able to read the runs through this server (DNS rebinding).
        host = (self.headers.get("Host") or "").rsplit(":", 1)[0]
        if host not in ("127.0.0.1", "localhost", "[::1]"):
            return self._send(b"wrong host", "text/plain", HTTPStatus.FORBIDDEN)
        url = urlparse(self.path)
        path, q = unquote(url.path), {k: v[0] for k, v in parse_qs(url.query).items()}
        try:
            if path == "/api/runs":
                self._json(self.library.listing())
            elif path == "/api/live":
                self._stream()
            elif path == "/api/compare":
                c = compare(self.library.get(q["a"]), self.library.get(q["b"]))
                self._json({"lag": c.lag, "aligned_by": c.aligned_by, "correlation": c.correlation, "score": c.score(),
                            "warnings": c.warnings, "rows": [vars(r) for r in c.rows]})
            elif path.startswith("/api/mesh/"):
                name = path.removeprefix("/api/mesh/")
                f = ROBOTS / name / "mesh.json"
                if not name.isidentifier() or not f.is_file():
                    raise FileNotFoundError(name)
                self._send(f.read_bytes(), "application/json")
            elif path.startswith("/api/run/"):
                self._run(path.removeprefix("/api/run/"), q)
            elif path.startswith("/api/"):
                raise FileNotFoundError(path)
            else:
                self._file(path)
        except FileNotFoundError as e:
            self._send(f"not found: {e}".encode(), "text/plain", HTTPStatus.NOT_FOUND)
        except (KeyError, ValueError) as e:
            self._send(str(e).encode(), "text/plain", HTTPStatus.BAD_REQUEST)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _run(self, rest: str, q: dict[str, str]) -> None:
        for tail in ("/signals", "/poses"):
            if rest.endswith(tail):
                run = self.library.get(rest.removesuffix(tail))
                if tail == "/signals":
                    return self._send(pack(run, q["s"].split(",")), "application/octet-stream")
                rows = np.column_stack([run.poses_t, run.poses]) if len(run.poses_t) else np.zeros((0, 0))
                return self._send(rows.astype("<f4").tobytes(), "application/octet-stream")
        self._json(about(self.library.get(rest), rest))

    def _file(self, path: str) -> None:
        if not VIEWER.is_dir():
            return self._send(b"The viewer is not built yet: run `pnpm install && pnpm build` in olivaw-twin/viewer.",
                              "text/plain", HTTPStatus.SERVICE_UNAVAILABLE)
        f = (VIEWER / path.lstrip("/")).resolve()
        if not f.is_relative_to(VIEWER) or not f.is_file():
            f = VIEWER / "index.html"
        self._send(f.read_bytes(), TYPES.get(f.suffix, "application/octet-stream"))

    def _json(self, x: Any) -> None:
        self._send(json.dumps(clean(x), separators=(",", ":")).encode(), "application/json")

    def _send(self, body: bytes, kind: str, status: HTTPStatus = HTTPStatus.OK) -> None:
        self.send_response(status)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(body)

    def _stream(self) -> None:
        """Batches of messages, about 25 times a second."""
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        q = self.live.listen()
        try:
            while True:
                batch = []
                try:
                    batch.append(q.get(timeout=2.0))
                    time.sleep(0.04)
                    while len(batch) < 2000:
                        batch.append(q.get_nowait())
                except queue.Empty:
                    pass
                data = json.dumps(clean(batch), separators=(",", ":"))
                self.wfile.write(f"data: {data}\n\n".encode() if batch else b": still here\n\n")
                self.wfile.flush()
        finally:
            self.live.leave(q)


class Server:
    """Runs in a thread, so that the recorder can go on in the main one."""

    def __init__(self, folder: Path, port: int = 4780, live: Live | None = None) -> None:
        self.live = live or Live()
        handler = type("Handler", (_Handler,), {"library": Library(folder), "live": self.live})
        self._http = ThreadingHTTPServer(("127.0.0.1", port), handler)
        self._http.daemon_threads = True
        self.url = f"http://127.0.0.1:{self._http.server_port}"
        self._thread = threading.Thread(target=self._http.serve_forever, daemon=True)

    def start(self) -> Server:
        self._thread.start()
        return self

    def wait(self) -> None:
        self._thread.join()

    def stop(self) -> None:
        self._http.shutdown()
        self._http.server_close()
