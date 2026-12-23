#!/usr/bin/env python3
"""Local Starlette + Uvicorn WebSocket server bridging STM32 serial/BLE telemetry to browser UI."""

from __future__ import annotations

import argparse
import asyncio
from collections import deque
from contextlib import asynccontextmanager, suppress
import json
from pathlib import Path
import threading
import time
from typing import Any

import serial
from serial.tools import list_ports
from starlette.applications import Starlette
from starlette.responses import FileResponse, JSONResponse
from starlette.routing import Mount, Route, WebSocketRoute
from starlette.staticfiles import StaticFiles
from starlette.websockets import WebSocket, WebSocketDisconnect
import uvicorn

from telemetry import ParserState, format_command, parse_telemetry_line

STATIC_DIR = Path(__file__).resolve().parent / "static"
BLE_PTY_CANDIDATES = ("/tmp/cu.c3-ble", "/tmp/c3-ble")
CAR_LIVE_TIMEOUT_S = 1.5


def discover_serial_ports() -> list[dict[str, str]]:
    ports: list[dict[str, str]] = []
    seen: set[str] = set()

    for candidate in BLE_PTY_CANDIDATES:
        path = Path(candidate)
        if path.exists():
            seen.add(candidate)
            ports.append({"device": candidate, "description": "ESP32-C3 BLE UART bridge"})

    for info in sorted(list_ports.comports(), key=lambda p: p.device):
        if info.device in seen:
            continue
        desc = info.description or "Serial port"
        ports.append({"device": info.device, "description": desc})
        seen.add(info.device)

    return ports


class SerialBridge:
    """Thread-backed non-blocking pyserial reader/writer with WebSocket broadcast."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._ser: serial.Serial | None = None
        self._port_name: str | None = None
        self._baud: int = 115200
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._loop: asyncio.AbstractEventLoop | None = None
        self._clients: set[WebSocket] = set()
        self._parser_state = ParserState()
        self._last_error: str | None = None
        self._rx_count: int = 0
        self._last_rx_mono: float | None = None
        self._rx_timestamps: deque[float] = deque(maxlen=40)
        self._latest_frame: dict[str, Any] | None = None
        self._manual_disconnect: bool = False
        self.auto_ble: bool = False

    def bind_loop(self, loop: asyncio.AbstractEventLoop) -> None:
        self._loop = loop

    def _compute_rx_hz(self, now_mono: float) -> float:
        while self._rx_timestamps and (now_mono - self._rx_timestamps[0]) > 2.0:
            self._rx_timestamps.popleft()
        if len(self._rx_timestamps) < 2:
            return 0.0
        span = self._rx_timestamps[-1] - self._rx_timestamps[0]
        return round((len(self._rx_timestamps) - 1) / span, 1) if span > 0.0 else 0.0

    def status_payload(self) -> dict[str, Any]:
        now_mono = time.monotonic()
        with self._lock:
            connected = self._ser is not None and self._ser.is_open
            port = self._port_name if connected else None
            baud = self._baud
            last_error = self._last_error
            rx_count = self._rx_count
            last_rx_age_s = (
                round(now_mono - self._last_rx_mono, 2)
                if (connected and self._last_rx_mono is not None)
                else None
            )
            car_connected = bool(
                connected and last_rx_age_s is not None and last_rx_age_s <= CAR_LIVE_TIMEOUT_S
            )
            rx_hz = self._compute_rx_hz(now_mono) if car_connected else 0.0
            latest = self._latest_frame

        return {
            "type": "status",
            "connected": connected,
            "car_connected": car_connected,
            "port": port,
            "baud": baud,
            "rx_count": rx_count,
            "rx_hz": rx_hz,
            "last_rx_age_s": last_rx_age_s,
            "error": last_error,
            "latest": latest,
            "ports": discover_serial_ports(),
        }

    def connect(self, port: str, baud: int = 115200) -> dict[str, Any]:
        self._close_serial_only()
        with self._lock:
            try:
                ser = serial.Serial(port, baudrate=baud, timeout=0.05, write_timeout=0.2)
            except Exception as exc:
                self._last_error = str(exc)
                raise RuntimeError(f"Failed to open {port}: {exc}") from exc

            self._ser = ser
            self._port_name = port
            self._baud = baud
            self._last_error = None
            self._manual_disconnect = False
            self._rx_count = 0
            self._last_rx_mono = None
            self._rx_timestamps.clear()
            self._latest_frame = None
            self._parser_state = ParserState()
            self._stop_event.clear()
            self._thread = threading.Thread(target=self._read_loop, daemon=True)
            self._thread.start()

        payload = self.status_payload()
        self._broadcast_threadsafe(payload)
        return payload

    def _close_serial_only(self) -> None:
        self._stop_event.set()
        thread = None
        with self._lock:
            if self._ser is not None:
                with suppress(Exception):
                    self._ser.close()
            self._ser = None
            self._port_name = None
            thread = self._thread
            self._thread = None

        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1.0)

    def disconnect(self, manual: bool = True) -> dict[str, Any]:
        if manual:
            self._manual_disconnect = True
        self._close_serial_only()
        payload = self.status_payload()
        self._broadcast_threadsafe(payload)
        return payload

    def maybe_auto_connect_ble(self) -> None:
        if not self.auto_ble:
            return
        with self._lock:
            if self._manual_disconnect or (self._ser is not None and self._ser.is_open):
                return
        for candidate in BLE_PTY_CANDIDATES:
            if Path(candidate).exists():
                with suppress(Exception):
                    self.connect(candidate, baud=115200)
                return

    def send_command(self, cmd_payload: dict[str, Any]) -> str:
        wire = format_command(cmd_payload)
        with self._lock:
            if self._ser is None or not self._ser.is_open:
                raise RuntimeError("Serial port is not connected")
            self._ser.write(wire.encode("ascii"))
            self._ser.flush()
        return wire

    async def register_client(self, ws: WebSocket) -> None:
        self._clients.add(ws)
        self.maybe_auto_connect_ble()
        await ws.send_json(self.status_payload())

    def unregister_client(self, ws: WebSocket) -> None:
        self._clients.discard(ws)

    def _broadcast_threadsafe(self, payload: dict[str, Any]) -> None:
        loop = self._loop
        if loop is None or not loop.is_running() or not self._clients:
            return
        asyncio.run_coroutine_threadsafe(self._broadcast(payload), loop)

    async def _broadcast(self, payload: dict[str, Any]) -> None:
        stale: list[WebSocket] = []
        for ws in list(self._clients):
            try:
                await ws.send_json(payload)
            except Exception:
                stale.append(ws)
        for ws in stale:
            self._clients.discard(ws)

    def _read_loop(self) -> None:
        buf = bytearray()
        last_status_push = time.monotonic()
        while not self._stop_event.is_set():
            with self._lock:
                ser = self._ser
                port_name = self._port_name
            if ser is None or not ser.is_open:
                break
            if port_name in BLE_PTY_CANDIDATES and not Path(port_name).exists():
                with self._lock:
                    self._last_error = f"{port_name} disappeared (BLE bridge stopped)"
                    with suppress(Exception):
                        ser.close()
                    self._ser = None
                    self._port_name = None
                self._broadcast_threadsafe(self.status_payload())
                break
            try:
                waiting = ser.in_waiting
                chunk = ser.read(waiting if waiting > 0 else 1)
            except Exception as exc:
                with self._lock:
                    self._last_error = f"Serial read error: {exc}"
                    if self._ser is not None:
                        with suppress(Exception):
                            self._ser.close()
                    self._ser = None
                    self._port_name = None
                self._broadcast_threadsafe(self.status_payload())
                break

            now_mono = time.monotonic()
            if not chunk:
                if (now_mono - last_status_push) >= 1.0:
                    last_status_push = now_mono
                    self._broadcast_threadsafe(self.status_payload())
                continue

            buf.extend(chunk)
            while b"\n" in buf:
                raw_line, _, rest = buf.partition(b"\n")
                buf = bytearray(rest)
                text = raw_line.decode("utf-8", errors="replace")
                event = parse_telemetry_line(text, state=self._parser_state)
                if event is not None:
                    now_rx = time.monotonic()
                    event["ts"] = time.time()
                    if event["type"] == "telemetry":
                        with self._lock:
                            self._rx_count += 1
                            self._last_rx_mono = now_rx
                            self._rx_timestamps.append(now_rx)
                            self._latest_frame = event
                            event["rx_count"] = self._rx_count
                            event["rx_hz"] = self._compute_rx_hz(now_rx)
                    self._broadcast_threadsafe(event)

            if (now_mono - last_status_push) >= 1.0:
                last_status_push = now_mono
                self._broadcast_threadsafe(self.status_payload())


bridge = SerialBridge()


async def index(_request) -> FileResponse:
    return FileResponse(STATIC_DIR / "index.html")


async def api_ports(_request) -> JSONResponse:
    return JSONResponse({"ports": discover_serial_ports()})


async def api_health(_request) -> JSONResponse:
    bridge.maybe_auto_connect_ble()
    return JSONResponse(bridge.status_payload())


async def ws_endpoint(ws: WebSocket) -> None:
    bridge.bind_loop(asyncio.get_running_loop())
    await ws.accept()
    await bridge.register_client(ws)
    try:
        while True:
            msg = await ws.receive_text()
            try:
                data = json.loads(msg)
            except json.JSONDecodeError:
                await ws.send_json({"type": "error", "message": "Invalid JSON message"})
                continue

            action = data.get("action")
            try:
                if action == "list_ports":
                    await ws.send_json(bridge.status_payload())
                elif action == "connect":
                    port = str(data.get("port", "")).strip()
                    baud = int(data.get("baud", 115200))
                    if not port:
                        raise ValueError("Port is required")
                    await ws.send_json(bridge.connect(port, baud=baud))
                elif action == "disconnect":
                    await ws.send_json(bridge.disconnect(manual=True))
                elif action == "cmd":
                    payload = data.get("payload")
                    if not isinstance(payload, dict):
                        raise ValueError("Command payload must be an object")
                    wire = bridge.send_command(payload)
                    await ws.send_json({"type": "ack", "wire": wire.strip()})
                else:
                    await ws.send_json({"type": "error", "message": f"Unknown action: {action}"})
            except Exception as exc:
                await ws.send_json({"type": "error", "message": str(exc)})
    except WebSocketDisconnect:
        pass
    finally:
        bridge.unregister_client(ws)


@asynccontextmanager
async def lifespan(_app: Starlette):
    bridge.bind_loop(asyncio.get_running_loop())
    stop = False

    async def watcher() -> None:
        while not stop:
            if bridge.auto_ble:
                bridge.maybe_auto_connect_ble()
            await asyncio.sleep(1.0)

    task = asyncio.create_task(watcher())
    try:
        yield
    finally:
        stop = True
        task.cancel()
        with suppress(asyncio.CancelledError):
            await task


app = Starlette(
    lifespan=lifespan,
    routes=[
        Route("/", index),
        Route("/api/ports", api_ports),
        Route("/api/health", api_health),
        WebSocketRoute("/ws", ws_endpoint),
        Mount("/static", StaticFiles(directory=str(STATIC_DIR)), name="static"),
    ],
)


def main() -> None:
    parser = argparse.ArgumentParser(description="Line follower telemetry & control dashboard")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--serial-port", default="auto", help="Serial/BLE PTY path, 'auto', or 'none'")
    args = parser.parse_args()

    if args.serial_port == "auto":
        bridge.auto_ble = True
        bridge.maybe_auto_connect_ble()
    elif args.serial_port and args.serial_port != "none":
        with suppress(Exception):
            bridge.connect(args.serial_port)

    uvicorn.run(app, host=args.host, port=args.port, log_level="warning")


if __name__ == "__main__":
    main()
