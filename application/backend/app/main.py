"""
OffGrid GCS — FastAPI Backend
=============================
Provides strictly separated REST endpoints and WebSocket streams
for both Simulation and Real Hardware operating modes.
"""

from __future__ import annotations

import asyncio
import os
import struct
import time
from contextlib import asynccontextmanager
from typing import Any, Optional

from fastapi import FastAPI, WebSocket, WebSocketDisconnect, Response
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, JSONResponse, StreamingResponse
try:
    import orjson
    from fastapi.responses import ORJSONResponse
except ImportError:
    orjson = None
    ORJSONResponse = JSONResponse
from pydantic import BaseModel

from app.core.config import settings

from app.models.telemetry import (
    DroneState, MissionState, SystemHealth, SubsystemHealth, SubsystemStatus,
    Vec3, Attitude, Battery, ConnectionStatus,
)
from app.models.mission import MissionEvent, MissionInfo, AutonomyInfo
from app.models.survivor import Survivor
from app.models.map import MapMetadata
from app.services.mock_provider import MockDataProvider
from app.services.sim_service import SimulationService
from app.services.hardware_service import HardwareService, hardware_defaults, serial_ports
from app.services.vision_service import vision_service

# ─── State & Providers ──────────────────────────────────────

# The Simulation dashboard is backed by the real NIDAR simulation (Gazebo + PX4 SITL + the ROS
# stack) through SimulationService. GCS_MOCK=1 restores the original synthetic data source for
# UI work on a machine without ROS.
MOCK = settings.GCS_MOCK
sim_provider = MockDataProvider() if MOCK else SimulationService()
# The Hardware dashboard is backed by the real drone: its onboard stack on the Jetson, reached
# over the Wi-Fi through the same ROS bridge (HardwareService, ROS_MASTER_URI = the Jetson).
hw_provider: Optional[HardwareService] = None if MOCK else HardwareService()


class ConnectRequest(BaseModel):
    host: Optional[str] = None        # the Jetson's Wi-Fi address (hardware.yaml network.jetson_ip)
    ros_port: int = 11311             # its ROS master
    gcs_ip: Optional[str] = None      # this machine's address the Jetson reaches; None = auto
    drone_name: Optional[str] = None


class RadioRequest(BaseModel):
    # A serial port (telemetry radio: /dev/ttyUSB0, COM5), or "udpin:0.0.0.0:<port>",
    # "udpout:<host>:<port>", "tcp:<host>:<port>" for IP radios / MAVLink routers.
    device: str
    baud: int = 57600
    qgc_mirror: bool = True           # serial only: share the radio with QGroundControl (UDP 14550)


class CommandRequest(BaseModel):
    action: str                       # takeoff | abort | land


# ─── Lifespan ────────────────────────────────────────────────

@asynccontextmanager
async def lifespan(app: FastAPI):
    """Start background simulation telemetry and YOLO vision inference."""
    task = asyncio.create_task(sim_provider.run())
    hw_task = asyncio.create_task(hw_provider.run()) if hw_provider else None
    try:
        vision_service.start_camera()
    except Exception as e:
        print(f"[Vision] Camera start failed: {e}")
    yield
    task.cancel()
    if hw_task:
        hw_task.cancel()
    vision_service.stop_camera()
    try:
        await task
    except asyncio.CancelledError:
        pass
    # Stop only the ROS bridge. A running simulation is deliberately left up: restarting the
    # GCS must not crash a flight, and the next GCS instance re-attaches to it.
    if not MOCK:
        await sim_provider.link.stop()
        await hw_provider.ros.stop()    # only the links: the drone keeps flying its mission
        hw_provider.radio.stop()


# ─── App Setup ───────────────────────────────────────────────

app = FastAPI(
    title="OffGrid GCS API",
    description="OffGrid GCS — Autonomous GPS-Denied Search & Rescue Ground Control Station",
    version="1.1.0",
    default_response_class=ORJSONResponse,
    lifespan=lifespan,
)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)


# ─── System & Common Routes ──────────────────────────────────

@app.get("/api/health")
async def health() -> dict[str, Any]:
    return {"status": "ok", "timestamp": time.time(), "version": "1.1.0", "name": "OffGrid GCS"}


@app.get("/api/system/status")
async def system_status() -> dict[str, Any]:
    return {
        "hardware_connected": bool(hw_provider and hw_provider.link_status == "CONNECTED"),
        "simulation_running": sim_provider.get_state().get("sim_state") == "RUNNING",
        "sim_available": settings.SIM_AVAILABLE,
        "timestamp": time.time(),
    }


# ─── Hardware Routes (/api/hardware/*) ───────────────────────

def _hw_unavailable() -> JSONResponse:
    return JSONResponse(status_code=503, content={
        "connected": False, "status": "ERROR", "timestamp": time.time(),
        "error": "Hardware link unavailable in GCS_MOCK mode"})


def _hw_payload() -> dict[str, Any]:
    """What the Hardware dashboard shows: the simulation's telemetry shape plus the link and the
    onboard commander's pre-flight checks."""
    state = hw_provider.get_state()
    return {
        "drone": state["drone"].model_dump(),
        "mission_state": state["mission_state"],
        "mission_timer": state["mission_timer"],
        "mission_phases": state.get("mission_phases"),
        "health": {k: v.model_dump() for k, v in state["health"].items()},
        "autonomy": state["autonomy"].model_dump(),
        "survivors": [s.model_dump() for s in state["survivors"]],
        "clearance": state.get("clearance"),
        "next_waypoint": state.get("next_waypoint"),
        "link": state["link"],
        "onboard": state["onboard"],
        "armed": state["armed"],
        "aborted": hw_provider.aborted,
    }


@app.get("/api/hardware/defaults")
async def get_hardware_defaults() -> dict[str, Any]:
    """CONNECT form defaults from nidar_config/config/hardware.yaml."""
    return hardware_defaults()


@app.get("/api/hardware")
@app.get("/api/hardware/status")
async def get_hardware_status() -> Any:
    if hw_provider is None:
        return _hw_unavailable()
    p = _hw_payload()
    p.update(connected=p["link"]["status"] == "CONNECTED", status=p["link"]["status"],
             timestamp=time.time())
    return p


@app.post("/api/hardware/connect")
async def connect_hardware(req: Optional[ConnectRequest] = None) -> Any:
    if hw_provider is None:
        return _hw_unavailable()
    res = await hw_provider.connect((req or ConnectRequest()).model_dump())
    if not res["ok"]:
        return JSONResponse(status_code=503, content={
            "connected": False, "status": "ERROR", "error": res["detail"], "timestamp": time.time()})
    return {"connected": True, "status": "CONNECTED", "message": res["detail"],
            "config": hw_provider.config, "timestamp": time.time()}


@app.post("/api/hardware/disconnect")
async def disconnect_hardware() -> Any:
    if hw_provider is None:
        return _hw_unavailable()
    await hw_provider.disconnect()
    return {"connected": False, "status": "DISCONNECTED",
            "message": "GCS link closed; the drone's onboard stack keeps running",
            "timestamp": time.time()}


@app.post("/api/hardware/wifi/disconnect")
async def disconnect_wifi() -> Any:
    """Close only the Wi-Fi ROS link (the radio link, if open, carries on)."""
    if hw_provider is None:
        return _hw_unavailable()
    await hw_provider.disconnect_ros()
    return {"connected": False, "status": "DISCONNECTED", "timestamp": time.time()}


@app.get("/api/hardware/radio/ports")
async def get_radio_ports() -> dict[str, Any]:
    """Serial ports on this machine (a USB telemetry radio)."""
    return {"ports": serial_ports(), "timestamp": time.time()}


@app.post("/api/hardware/radio/connect")
async def connect_radio(req: RadioRequest) -> Any:
    """Open the MAVLink link (telemetry radio, UDP or TCP), beside or instead of the Wi-Fi link."""
    if hw_provider is None:
        return _hw_unavailable()
    res = await hw_provider.connect_radio(req.model_dump())
    if not res["ok"]:
        return JSONResponse(status_code=503, content={
            "connected": False, "status": "ERROR", "error": res["detail"], "timestamp": time.time()})
    return {"connected": True, "status": "CONNECTED", "message": res["detail"],
            "timestamp": time.time()}


@app.post("/api/hardware/radio/disconnect")
async def disconnect_radio() -> Any:
    if hw_provider is None:
        return _hw_unavailable()
    await hw_provider.disconnect_radio()
    return {"connected": False, "status": "DISCONNECTED", "timestamp": time.time()}


@app.post("/api/hardware/command")
async def hardware_command(req: CommandRequest) -> Any:
    """TAKEOFF / ABORT / LAND to the onboard commander (nidar_hardware mission_commander.py)."""
    if hw_provider is None:
        return _hw_unavailable()
    res = await hw_provider.command(req.action)
    return {"action": req.action, "ok": res["ok"], "detail": res["detail"], "timestamp": time.time()}


# ─── Simulation Routes (/api/simulation/*) ───────────────────

@app.get("/api/simulation")
@app.get("/api/simulation/status")
async def get_simulation_status() -> dict[str, Any]:
    state = sim_provider.get_state()
    return {
        "gazebo_connected": state.get("gazebo_connected", False),
        "px4_sitl_connected": state.get("px4_sitl_connected", False),
        "ros2_connected": state.get("ros2_connected", False),
        "sim_state": state.get("sim_state", "STOPPED"),
        "scenario": state.get("scenario", "scenario_01"),
        "timestamp": time.time(),
    }


@app.post("/api/simulation/control")
async def simulation_control(body: dict[str, Any]) -> dict[str, Any]:
    action = body.get("action", "")
    if MOCK:
        sim_provider.handle_sim_command(action, body)
        result: dict[str, Any] = {"ok": True}
    else:
        result = await sim_provider.handle_sim_command(action, body)
    return {"status": "OK" if result.get("ok") else "REJECTED", "action": action,
            "result": result, "sim_state": sim_provider.get_state().get("sim_state"),
            "timestamp": time.time()}


@app.get("/api/simulation/arena")
async def simulation_arena() -> dict[str, Any]:
    """Arena geometry the 3D view needs (bounds, entry door, launch pad, scenarios)."""
    if MOCK:
        return {"name": "mock", "bounds": {"x_min": -7.5, "x_max": 7.5, "y_min": -7.5, "y_max": 7.5},
                "entry": {"x": 0.0, "y": -7.2}, "launch_pad": {"x": 0.0, "y": -9.5},
                "scenarios": {"scenario_01": "mock"}}
    return sim_provider.arena_info


# ─── Mission Routes (/api/mission/*) ─────────────────────────

@app.get("/api/mission")
@app.get("/api/mission/status")
async def get_mission() -> dict[str, Any]:
    state = sim_provider.get_state()
    return {
        "state": state["mission_state"],
        "timer": state["mission_timer"],
        "phases": state.get("mission_phases"),
        "autonomy": state["autonomy"].model_dump(),
        "timestamp": time.time(),
    }


@app.post("/api/mission/abort")
async def abort_mission() -> dict[str, Any]:
    sim_provider.trigger_abort()
    return {"status": "ABORT_TRIGGERED", "timestamp": time.time()}


# ─── Survivors & Map Routes ──────────────────────────────────

@app.get("/api/survivors")
async def get_survivors() -> dict[str, Any]:
    state = sim_provider.get_state()
    return {
        "count": len(state["survivors"]),
        "survivors": [s.model_dump() for s in state["survivors"]],
        "timestamp": time.time(),
    }


@app.get("/api/map")
async def get_map() -> dict[str, Any]:
    if MOCK:
        return {
            "meta": {"width": 80, "height": 80, "resolution": 0.2, "originX": -8.0, "originY": -8.0},
            "data": sim_provider.get_map_data(),
            "timestamp": time.time(),
        }
    m = sim_provider.get_map()
    if m is None:
        return {"meta": None, "data": [], "timestamp": time.time() * 1000.0}
    return m


# ─── WebSocket Connection Manager ────────────────────────────

_MAP_HDR_STRUCT = struct.Struct("<4sIIfffd")


async def _ws_send_json(ws: WebSocket, data: Any) -> None:
    if orjson is not None:
        await ws.send_text(orjson.dumps(data).decode("utf-8"))
    else:
        await ws.send_json(data)


def encode_binary_map_frame(m: dict[str, Any]) -> bytes:
    """Pack an occupancy grid into a compact 32-byte NMAP header + Int8 cell bytes."""
    meta = m["meta"]
    w = int(meta["width"])
    h = int(meta["height"])
    expected = w * h
    if m.get("encoding") == "rle" and m.get("rle") is not None:
        rle = m["rle"]
        chunks = [
            bytes((int(rle[k]) & 0xFF,)) * int(rle[k + 1])
            for k in range(0, len(rle) - 1, 2)
        ]
        raw = b"".join(chunks)
    else:
        data = m.get("data") or []
        raw = bytes(int(v) & 0xFF for v in data)
    if len(raw) < expected:
        raw = raw + b"\xff" * (expected - len(raw))
    elif len(raw) > expected:
        raw = raw[:expected]
    header = _MAP_HDR_STRUCT.pack(
        b"NMAP",
        w,
        h,
        float(meta.get("resolution", 0.05)),
        float(meta.get("originX", 0.0)),
        float(meta.get("originY", 0.0)),
        float(m.get("timestamp") or time.time() * 1000.0),
    )
    return header + raw


class ConnectionManager:
    def __init__(self) -> None:
        self.active: dict[str, list[WebSocket]] = {
            "simulation": [],
            "hardware": [],
            "telemetry": [],
            "map": [],
            "camera": [],
            "events": [],
        }

    async def connect(self, ws: WebSocket, channel: str) -> None:
        await ws.accept()
        self.active.setdefault(channel, []).append(ws)

    def disconnect(self, ws: WebSocket, channel: str) -> None:
        ch = self.active.get(channel, [])
        if ws in ch:
            ch.remove(ws)

    async def broadcast(self, channel: str, data: dict[str, Any]) -> None:
        dead: list[WebSocket] = []
        for ws in list(self.active.get(channel, [])):
            try:
                await _ws_send_json(ws, data)
            except Exception:
                dead.append(ws)
        for ws in dead:
            self.disconnect(ws, channel)


manager = ConnectionManager()


# ─── WebSocket Endpoints ─────────────────────────────────────

# Channels that only send on change (events, map) also send a small ping this often: a closed
# client is only noticed when a write fails, and without it a handler for a closed tab would
# loop until the next event (forever, after a reset) and block server shutdown.
WS_HEARTBEAT_S = 2.0

@app.websocket("/api/ws/simulation")
@app.websocket("/api/ws/telemetry")
async def ws_simulation(ws: WebSocket):
    await manager.connect(ws, "simulation")
    try:
        while True:
            state = sim_provider.get_state()
            await _ws_send_json(ws, {
                "type": "telemetry",
                "mode": "SIMULATION",
                "payload": {
                    "drone": state["drone"].model_dump(),
                    "mission_state": state["mission_state"],
                    "mission_timer": state["mission_timer"],
                    "mission_phases": state.get("mission_phases"),
                    "health": {k: v.model_dump() for k, v in state["health"].items()},
                    "autonomy": state["autonomy"].model_dump(),
                    "survivors": [s.model_dump() for s in state["survivors"]],
                    "clearance": state.get("clearance"),
                    "next_waypoint": state.get("next_waypoint"),
                    "sim": {
                        "state": state.get("sim_state", "STOPPED"),
                        "scenario": state.get("scenario"),
                        "gazeboConnected": state.get("gazebo_connected", False),
                        "px4SitlConnected": state.get("px4_sitl_connected", False),
                        "ros2Connected": state.get("ros2_connected", False),
                    },
                },
                "timestamp": time.time(),
            })
            await asyncio.sleep(0.1)  # 10 Hz: the bridge snapshots the stack at 10 Hz
    except WebSocketDisconnect:
        manager.disconnect(ws, "simulation")


@app.websocket("/api/ws/hardware")
async def ws_hardware(ws: WebSocket):
    await manager.connect(ws, "hardware")
    try:
        while True:
            if hw_provider is None:
                await _ws_send_json(ws, {"type": "status", "connected": False,
                                         "payload": {"status": "DISCONNECTED"}, "timestamp": time.time()})
                await asyncio.sleep(1.0)
                continue
            await _ws_send_json(ws, {"type": "telemetry", "mode": "HARDWARE", "payload": _hw_payload(),
                                     "timestamp": time.time()})
            await asyncio.sleep(0.1)  # 10 Hz: the bridge snapshots the stack at 10 Hz
    except WebSocketDisconnect:
        manager.disconnect(ws, "hardware")


@app.websocket("/api/ws/map")
async def ws_map(ws: WebSocket):
    await _ws_map(ws, sim_provider, MOCK)


@app.websocket("/api/ws/hardware/map")
async def ws_hardware_map(ws: WebSocket):
    await _ws_map(ws, hw_provider, False)


async def _ws_map(ws: WebSocket, provider: Any, mock: bool) -> None:
    await manager.connect(ws, "map")
    use_binary = ws.query_params.get("format") == "binary"
    try:
        last_sent = None
        last_write = time.time()
        while True:
            if mock:
                payload = {
                    "meta": {"width": 80, "height": 80, "resolution": 0.2, "originX": -8.0, "originY": -8.0},
                    "data": provider.get_map_data(),
                    "timestamp": time.time() * 1000.0,
                }
                if use_binary:
                    await ws.send_bytes(encode_binary_map_frame(payload))
                else:
                    await _ws_send_json(ws, {"type": "map", "payload": payload, "timestamp": time.time()})
                await asyncio.sleep(0.2)  # 5 Hz
                continue
            m = provider.get_map() if provider is not None else None
            stamp = None if m is None else m["timestamp"]
            if stamp != last_sent:
                # /map_2d is published at 2 Hz and forwarded at most at 1 Hz; send only changes.
                # A null payload tells the UI the run's map is gone (simulation reset).
                last_sent = stamp
                last_write = time.time()
                if use_binary and m is not None and m.get("meta"):
                    await ws.send_bytes(encode_binary_map_frame(m))
                else:
                    await _ws_send_json(ws, {"type": "map", "payload": m, "timestamp": time.time()})
            elif time.time() - last_write > WS_HEARTBEAT_S:
                last_write = time.time()
                await _ws_send_json(ws, {"type": "ping", "timestamp": time.time()})
            await asyncio.sleep(0.5)
    except WebSocketDisconnect:
        manager.disconnect(ws, "map")


@app.websocket("/api/ws/events")
async def ws_events(ws: WebSocket):
    await _ws_events(ws, sim_provider, MOCK)


@app.websocket("/api/ws/hardware/events")
async def ws_hardware_events(ws: WebSocket):
    await _ws_events(ws, hw_provider, False)


async def _ws_events(ws: WebSocket, provider: Any, mock: bool) -> None:
    await manager.connect(ws, "events")
    last_event_count = 0
    last_seq = 0
    last_write = time.time()
    try:
        while True:
            if not mock:
                # Sequence-numbered: a (re)connecting client gets the backlog once, oldest
                # first, then only new events.
                for evt in (provider.events_since(last_seq) if provider is not None else []):
                    last_seq = int(evt.id.split("-")[1])
                    last_write = time.time()
                    await _ws_send_json(ws, {"type": "event", "payload": evt.model_dump(),
                                             "timestamp": time.time()})
                if time.time() - last_write > WS_HEARTBEAT_S:
                    last_write = time.time()
                    await _ws_send_json(ws, {"type": "ping", "timestamp": time.time()})
                await asyncio.sleep(0.1)
                continue
            state = provider.get_state()
            events = state["events"]
            if len(events) != last_event_count:
                new_events = events[: len(events) - last_event_count]
                last_event_count = len(events)
                for evt in reversed(new_events):
                    await _ws_send_json(ws, {
                        "type": "event",
                        "payload": evt.model_dump(),
                        "timestamp": time.time(),
                    })
            await asyncio.sleep(0.1)
    except WebSocketDisconnect:
        manager.disconnect(ws, "events")


@app.websocket("/api/ws/camera")
async def ws_camera(ws: WebSocket):
    await manager.connect(ws, "camera")
    frame = 0
    try:
        while True:
            frame += 1
            # Prefer real detections from vision_service
            bboxes = [
                {
                    "x": d["normalized_box"][0],
                    "y": d["normalized_box"][1],
                    "w": d["normalized_box"][2],
                    "h": d["normalized_box"][3],
                    "label": f"Person #{i+1}",
                    "confidence": d["confidence"],
                }
                for i, d in enumerate(vision_service.latest_detections)
            ] if vision_service.latest_detections else sim_provider.get_bboxes()

            await _ws_send_json(ws, {
                "type": "camera",
                "payload": {
                    "connected": vision_service.receiving_frames,
                    "camera_source": "FC / Jetson",
                    "camera_status": vision_service.camera_status,
                    "receiving_frames": vision_service.receiving_frames,
                    "fps": round(vision_service.fps, 1),
                    "latency_ms": round(vision_service.latest_latency_ms, 1),
                    "stream_url": vision_service.stream_url,
                    "width": 640,
                    "height": 480,
                    "frame": frame,
                    "bounding_boxes": bboxes,
                    "model": vision_service.model_name,
                    "model_status": "RUNNING ON LAPTOP",
                },
                "timestamp": time.time(),
            })
            await asyncio.sleep(1 / 30)
    except WebSocketDisconnect:
        manager.disconnect(ws, "camera")


# ─── FC / Jetson Camera & Laptop Vision REST Endpoints ───────

@app.get("/api/camera/stream")
async def get_camera_stream():
    """Live MJPEG video stream from FC/Jetson with laptop-side YOLO26s annotations.

    While a simulation is running, this is the simulated drone camera instead, annotated with
    the onboard detector's boxes (nidar_perception)."""
    if not MOCK and sim_provider.camera_live():
        return StreamingResponse(sim_provider.mjpeg(),
                                 media_type="multipart/x-mixed-replace; boundary=frame")
    if hw_provider is not None and hw_provider.camera_live():
        # The real drone: the onboard JPEG stream, annotated with the onboard detector's boxes.
        return StreamingResponse(hw_provider.mjpeg(),
                                 media_type="multipart/x-mixed-replace; boundary=frame")
    if not vision_service.is_running or (not vision_service.receiving_frames and vision_service.latest_annotated_jpeg is None):
        return JSONResponse(
            status_code=503,
            content={
                "status": "OFFLINE",
                "camera_source": "FC / Jetson",
                "error": "FC CAMERA OFFLINE",
                "message": f"Waiting for FC/Jetson camera stream at {vision_service.stream_url}",
                "stream_url": vision_service.stream_url,
                "fc_host": vision_service.fc_host,
            },
        )
    return StreamingResponse(
        vision_service.generate_mjpeg_stream(),
        media_type="multipart/x-mixed-replace; boundary=frame",
    )


@app.get("/api/camera/status")
async def get_camera_status() -> dict[str, Any]:
    """Status metrics of the camera panel's source, plus which views it can switch between
    (simulation only: the drone camera or the fixed Gazebo top view)."""
    st = dict(await _camera_status_base())
    if not MOCK and sim_provider.link.connected:
        st["views"] = ["drone", "top"]
        st["camera_view"] = sim_provider.link.state.get("camera_view", "drone")
    else:
        st["views"] = ["drone"]
        st["camera_view"] = "drone"
    return st


@app.post("/api/camera/view")
async def set_camera_view(body: dict[str, Any]) -> dict[str, Any]:
    """Simulation only: switch the camera panel between the drone camera ("drone") and the fixed
    Gazebo overhead camera ("top"; spawned into the world the first time it is picked)."""
    view = str(body.get("view", "drone"))
    if view not in ("drone", "top"):
        return JSONResponse(status_code=400, content={"ok": False, "detail": "view must be drone or top"})
    if MOCK or not sim_provider.link.connected:
        return JSONResponse(status_code=409, content={"ok": False, "detail": "no simulation running"})
    return await sim_provider.link.command({"cmd": "camera_view", "view": view}, timeout=10.0)


async def _camera_status_base() -> dict[str, Any]:
    """Status metrics of the FC/Jetson camera link and Laptop YOLO model (or of the simulated
    camera and the onboard detector while a simulation is running)."""
    if not MOCK and sim_provider.camera_live():
        return sim_provider.camera_status()
    if hw_provider is not None and hw_provider.camera_live():
        return hw_provider.camera_status()
    return vision_service.get_status()


@app.post("/api/camera/config")
async def update_camera_config(body: dict[str, Any]) -> dict[str, Any]:
    """Update FC camera stream URL and host dynamically from GCS UI."""
    stream_url = body.get("stream_url")
    fc_host = body.get("fc_host")
    vision_service.update_config(stream_url=stream_url, fc_host=fc_host)
    return vision_service.get_status()


@app.post("/api/camera/control")
async def control_camera(body: dict[str, Any]) -> dict[str, Any]:
    """Control camera receiver connection."""
    action = body.get("action", "")
    if action in ("start", "reconnect"):
        url = body.get("stream_url")
        vision_service.stop_camera()
        vision_service.start_camera(url)
    elif action == "stop":
        vision_service.stop_camera()
    return vision_service.get_status()



# ─── Web UI (built frontend) ─────────────────────────────────
# scripts/setup_gcs.sh builds the React app into frontend/dist; serving it from here means one
# process and one port (http://localhost:8000) for the whole GCS. Registered last so every /api
# route above wins; unknown paths fall back to index.html for the client-side router.

if os.path.isdir(settings.FRONTEND_DIST):
    _DIST = os.path.realpath(settings.FRONTEND_DIST)

    @app.get("/{full_path:path}", include_in_schema=False)
    async def web_ui(full_path: str):
        if full_path.startswith("api/"):
            return JSONResponse(status_code=404, content={"detail": "Not Found"})
        candidate = os.path.realpath(os.path.join(_DIST, full_path))
        if full_path and candidate.startswith(_DIST + os.sep) and os.path.isfile(candidate):
            return FileResponse(candidate)
        return FileResponse(os.path.join(_DIST, "index.html"))
