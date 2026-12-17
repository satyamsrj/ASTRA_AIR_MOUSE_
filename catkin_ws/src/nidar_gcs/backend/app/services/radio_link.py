"""RadioLink — MAVLink straight to PX4 over a telemetry radio (or UDP / TCP), beside the ROS link.

The Wi-Fi ROS link (RosLink, hardware profile) carries everything the Hardware dashboard shows.
This link is the second, independent path: a telemetry radio on the flight controller's TELEM1
(hardware.yaml fcu.radio_port / radio_baud; PX4 MAV_0_CONFIG), plugged into this laptop. It keeps working
when the Wi-Fi drops, and its LAND reaches PX4 even when the Jetson is down.

What crosses it (PX4 streams on TELEM1 + what the onboard commander forwards through PX4):
  HEARTBEAT            PX4 mode and armed
  ATTITUDE             roll / pitch / yaw
  LOCAL_POSITION_NED   position and velocity (PX4's local frame = FAST-LIO's camera_init)
  SYS_STATUS           battery
  STATUSTEXT           PX4 messages, and the commander's (nidar_hardware/mission_commander.py):
                         "NIDAR ST <phase>"              mission tree phase
                         "NIDAR RDY 1" / "NIDAR RDY 0 <why>"   TAKEOFF readiness (on the ground)
                         "NIDAR SV <id> <grid> <conf%> <x> <y>"  a survivor (arena world frame)
  RADIO_STATUS         SiK radio signal (rssi / remrssi), when the radio sends it
Commands:
  LAND      COMMAND_LONG MAV_CMD_DO_SET_MODE AUTO.LAND to PX4 itself
  TAKEOFF / ABORT  COMMAND_LONG MAV_CMD_USER_1 (param1 1 / 2) to the commander (MAVROS's
            component), forwarded by PX4 (MAV_0_FORWARD / MAV_1_FORWARD). The commander answers only
            with hardware.yaml commander.mavlink_commands: true.

The reader runs in a thread (pymavlink is blocking). `state` has the shape of the ROS bridge's
"state" message (scripts/gcs_ros_bridge.py), so SimulationService's views read either link.
"""

from __future__ import annotations

import collections
import math
import os
import re
import threading
import time
from typing import Any, Deque, Dict, List, Optional, Tuple

# MAVLink 2 parser (it reads MAVLink 1 frames too): PX4 switches a link to MAVLink 2.
os.environ.setdefault("MAVLINK20", "1")
try:
    from pymavlink import mavutil
    mavutil.set_dialect("common")
except ImportError:  # scripts/setup_gcs.sh installs it; without it the radio link reports why
    mavutil = None

MAV_CMD_DO_SET_MODE = 176
MAV_CMD_USER_1 = 31010
ACTION_CODE = {"takeoff": 1, "abort": 2, "land": 3}
COMMANDER_COMPID = 240               # MAVROS's component id: the commander answers as MAVROS
GCS_SYSID, GCS_COMPID = 254, 190     # this backend (QGroundControl uses 255)
HEARTBEAT_STALE_S = 5.0              # a SiK radio at 57600 delivers PX4's 1 Hz heartbeat late

# PX4 custom_mode: main mode in bits 16-23, sub mode in bits 24-31. Names as MAVROS prints them.
PX4_MAIN = {1: "MANUAL", 2: "ALTCTL", 3: "POSCTL", 5: "ACRO", 6: "OFFBOARD", 7: "STABILIZED",
            8: "RATTITUDE"}
PX4_AUTO = {1: "AUTO.READY", 2: "AUTO.TAKEOFF", 3: "AUTO.LOITER", 4: "AUTO.MISSION",
            5: "AUTO.RTL", 6: "AUTO.LAND", 7: "AUTO.RTGS", 8: "AUTO.FOLLOW_TARGET",
            9: "AUTO.PRECLAND"}

ST_RE = re.compile(r"^NIDAR ST (\S+)")
RDY_RE = re.compile(r"^NIDAR RDY ([01])\s*(.*)$")
SV_RE = re.compile(r"^NIDAR SV (\d+) (\S+) (\d+(?:\.\d+)?) (-?\d+(?:\.\d+)?) (-?\d+(?:\.\d+)?)")


def px4_mode(custom_mode: int) -> str:
    main = (custom_mode >> 16) & 0xFF
    sub = (custom_mode >> 24) & 0xFF
    if main == 4:
        return PX4_AUTO.get(sub, "AUTO")
    return PX4_MAIN.get(main, "MODE_%d" % main)


def grid_from_label(label: str) -> Tuple[int, int]:
    """'C4' -> (grid_x 3, grid_y 2): mission_view.grid_label() reversed. 'OFF' -> (-1, -1)."""
    m = re.match(r"^([A-Z])(\d+)$", label)
    if not m:
        return -1, -1
    return int(m.group(2)) - 1, ord(m.group(1)) - ord("A")


def parse_nidar_text(text: str) -> Optional[Tuple[str, Any]]:
    """A commander STATUSTEXT -> ("phase", str) | ("ready", (bool, why)) | ("survivor", dict)."""
    m = ST_RE.match(text)
    if m:
        return "phase", m.group(1)
    m = RDY_RE.match(text)
    if m:
        return "ready", (m.group(1) == "1", m.group(2).strip())
    m = SV_RE.match(text)
    if m:
        gx, gy = grid_from_label(m.group(2))
        return "survivor", {"id": int(m.group(1)), "grid_x": gx, "grid_y": gy,
                            "confidence": float(m.group(3)) / 100.0,
                            "x": float(m.group(4)), "y": float(m.group(5)), "z": 0.0}
    return None


def ned_to_world(T: Tuple[float, float, float, float], x: float, y: float, z: float
                 ) -> List[float]:
    """PX4 local NED -> camera_init ENU (as MAVROS converts) -> arena world (T = tx, ty, tz, yaw)."""
    e, n, u = y, x, -z
    tx, ty, tz, yaw = T
    c, s = math.cos(yaw), math.sin(yaw)
    return [round(tx + c * e - s * n, 3), round(ty + s * e + c * n, 3), round(tz + u, 3)]


class RadioLink:
    def __init__(self, world_from_local: Tuple[float, float, float, float]) -> None:
        self.T = world_from_local          # camera_init in the arena world frame: x, y, z, yaw
        self.device: str = ""
        self.baud: int = 57600
        self.status: str = "stopped"       # stopped | connecting | connected | error
        self.error: Optional[str] = None
        self.state: Dict[str, Any] = {}
        self.state_time: float = 0.0
        self.map = None                    # no map over the radio
        self.survivors: List[Dict[str, Any]] = []
        self.texts: Deque[Tuple[int, str]] = collections.deque(maxlen=200)  # (severity, text)
        self.rssi: Optional[Dict[str, int]] = None
        self.qgc_mirror = False
        self._sv: Dict[int, Dict[str, Any]] = {}
        self._last: Dict[str, float] = {}
        self._fc_sysid = 1
        self._acks: Dict[Tuple[int, int], Tuple[int, float]] = {}   # (command, compid) -> result
        self._conn = None
        self._qgc = None
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._wlock = threading.Lock()
        self._raw: Dict[str, Any] = {}

    # -- lifecycle --------------------------------------------------------------------------

    def start(self, device: str, baud: int = 57600, qgc_mirror: bool = True) -> Optional[str]:
        """Open the link (serial port, 'udpin:0.0.0.0:<port>', 'udpout:<host>:<port>' or
        'tcp:<host>:<port>'). None, or why it cannot be opened."""
        self.stop()
        if mavutil is None:
            return "pymavlink is not installed (run catkin_ws/src/nidar_gcs/scripts/setup_gcs.sh)"
        self.device, self.baud, self.qgc_mirror = device, int(baud), bool(qgc_mirror)
        try:
            self._conn = mavutil.mavlink_connection(device, baud=self.baud, source_system=GCS_SYSID,
                                                    source_component=GCS_COMPID, autoreconnect=True)
        except Exception as e:
            self.status, self.error = "error", str(e)
            return "%s: %s" % (device, e)
        if self.qgc_mirror and not device.startswith(("udpin:", "udpout:", "udp:", "tcp:")):
            # The serial port is ours now; QGroundControl gets the same traffic on its default
            # UDP port and its commands go back out on the radio.
            try:
                self._qgc = mavutil.mavlink_connection("udpout:127.0.0.1:14550",
                                                       source_system=GCS_SYSID)
            except Exception:
                self._qgc = None
        self._reset()
        self.status, self.error = "connecting", None
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="radio-link", daemon=True)
        self._thread.start()
        return None

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self._thread = None
        for c in (self._conn, self._qgc):
            try:
                if c is not None:
                    c.close()
            except Exception:
                pass
        self._conn = self._qgc = None
        self.status = "stopped"
        self._reset()

    def _reset(self) -> None:
        self.state, self.state_time = {}, 0.0
        self._last, self._raw, self._sv, self._acks = {}, {}, {}, {}
        self.survivors, self.rssi = [], None

    # -- reading -----------------------------------------------------------------------------

    def _run(self) -> None:
        last_hb_out = 0.0
        while not self._stop.is_set():
            try:
                now = time.time()
                if now - last_hb_out > 1.0:
                    last_hb_out = now
                    self._send(lambda m: m.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                                                          mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                                                          0, 0, 0))
                self._pump_qgc()
                msg = self._conn.recv_match(blocking=True, timeout=0.1)
                if msg is None:
                    self._publish()
                    continue
                if msg.get_type() == "BAD_DATA":
                    continue
                if self._qgc is not None:
                    try:
                        self._qgc.write(msg.get_msgbuf())
                    except Exception:
                        pass
                self._handle(msg)
                self._publish()
            except Exception as e:  # a pulled USB radio, a bad frame: keep going
                self.error = str(e)
                time.sleep(0.5)

    def _pump_qgc(self) -> None:
        if self._qgc is None:
            return
        for _ in range(20):
            m = self._qgc.recv_msg()
            if m is None:
                return
            if m.get_type() != "BAD_DATA":
                with self._wlock:
                    self._conn.write(m.get_msgbuf())

    def _handle(self, msg: Any) -> None:
        t = msg.get_type()
        src_c = msg.get_srcComponent()
        now = time.time()
        r = self._raw
        if t == "HEARTBEAT":
            if src_c != 1 or msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                return   # the commander/MAVROS, a camera, another GCS: not the autopilot
            self._fc_sysid = msg.get_srcSystem()
            self._last["mavros"] = now
            r["armed"] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            r["mode"] = px4_mode(msg.custom_mode)
            r["system_status"] = msg.system_status
        elif t == "ATTITUDE":
            self._last["imu"] = now
            # FRD/NED -> FLU/ENU as MAVROS does, then into the arena frame.
            yaw = math.pi / 2 - msg.yaw + self.T[3]
            r["attitude"] = [round(msg.roll, 4), round(-msg.pitch, 4),
                             round(math.atan2(math.sin(yaw), math.cos(yaw)), 4)]
        elif t == "LOCAL_POSITION_NED":
            self._last["pose"] = now
            r["position"] = ned_to_world(self.T, msg.x, msg.y, msg.z)
            r["local_position"] = [round(msg.y, 3), round(msg.x, 3), round(-msg.z, 3)]
            v = ned_to_world((0.0, 0.0, 0.0, self.T[3]), msg.vx, msg.vy, msg.vz)
            r["velocity"] = v
        elif t == "SYS_STATUS":
            r["battery"] = {
                "voltage": round(msg.voltage_battery / 1000.0, 2) if msg.voltage_battery not in (0, 65535) else None,
                "current": round(msg.current_battery / 100.0, 2) if msg.current_battery >= 0 else None,
                "percentage": msg.battery_remaining / 100.0 if msg.battery_remaining >= 0 else None}
        elif t == "STATUSTEXT":
            text = msg.text.rstrip("\x00").strip() if isinstance(msg.text, str) else str(msg.text)
            parsed = parse_nidar_text(text)
            if parsed is None:
                self.texts.append((int(msg.severity), text))
                return
            kind, value = parsed
            self._last["onboard"] = now
            if kind == "phase":
                r["edm_state"] = value
                self._last["edm"] = now
            elif kind == "ready":
                r["ready"], r["reason"] = value
                r["ready_time"] = now
            elif kind == "survivor":
                self._sv[value["id"]] = value
                self.survivors = sorted(self._sv.values(), key=lambda s: s["id"])
        elif t == "COMMAND_ACK":
            self._acks[(int(msg.command), src_c)] = (int(msg.result), now)
        elif t == "RADIO_STATUS":
            self.rssi = {"rssi": msg.rssi, "remrssi": msg.remrssi, "noise": msg.noise,
                         "remnoise": msg.remnoise}

    def _publish(self) -> None:
        """The bridge-shaped snapshot the dashboard reads (gcs_ros_bridge.py "state")."""
        now = time.time()
        r = self._raw
        hb = self._last.get("mavros")
        if hb is not None and self.status == "connecting":
            self.status = "connected"
        armed = bool(r.get("armed"))
        onboard = None
        # The commander reports readiness only on the ground; a report older than its 30 s
        # repeat is stale.
        if "ready" in r and not armed and now - r.get("ready_time", 0) < 45.0:
            onboard = {"ready": r["ready"], "reason": r["reason"], "busy": False,
                       "mission_phase": r.get("edm_state"), "armed": armed, "mode": r.get("mode"),
                       "ev_ctrl": None, "battery_pct": None, "checks": None, "via": "radio"}
        self.state = {
            "position": r.get("position"), "velocity": r.get("velocity"),
            "attitude": r.get("attitude"), "goal": None, "local_position": r.get("local_position"),
            "mavros": None if hb is None else {
                "connected": now - hb < HEARTBEAT_STALE_S, "armed": armed,
                "mode": r.get("mode"), "system_status": r.get("system_status")},
            "battery": r.get("battery"), "edm_state": r.get("edm_state"), "coverage": None,
            "exploration_done": False,
            "age": {k: round(now - v, 2) for k, v in self._last.items()},
            "camera_fps": 0.0, "detect_fps": 0.0, "detect_latency_ms": None, "detect_count": 0,
            "paused": None, "sim_time": now, "onboard": onboard,
        }
        self.state_time = now

    # -- the RosLink-like read interface the dashboard uses ------------------------------------

    @property
    def connected(self) -> bool:
        hb = self._last.get("mavros")
        return self.status == "connected" and hb is not None and time.time() - hb < HEARTBEAT_STALE_S

    def age(self, key: str) -> float:
        if not self.connected:
            return float("inf")
        t = self._last.get(key)
        return float("inf") if t is None else time.time() - t

    def camera_client(self, delta: int) -> None:
        """No camera over the radio."""

    # -- commands (blocking: call from an executor) ----------------------------------------------

    def _send(self, fn: Any) -> None:
        if self._conn is None:
            raise RuntimeError("radio link closed")
        with self._wlock:
            fn(self._conn.mav)

    def _command(self, compid: int, command: int, params: List[float], timeout: float
                 ) -> Tuple[Optional[int], str]:
        """COMMAND_LONG, resent every second until COMMAND_ACK or timeout -> (result, detail)."""
        sent_at = time.time()
        p = (list(params) + [0.0] * 7)[:7]
        for attempt in range(int(max(1, timeout))):
            self._send(lambda m: m.command_long_send(self._fc_sysid, compid, command, attempt, *p))
            t0 = time.time()
            while time.time() - t0 < 1.0:
                ack = self._acks.get((command, compid))
                if ack is not None and ack[1] >= sent_at:
                    return ack[0], ""
                time.sleep(0.05)
        return None, "no COMMAND_ACK within %.0f s" % timeout

    def set_mode_land(self) -> Tuple[bool, str]:
        """PX4 AUTO.LAND directly: needs only PX4 and the radio."""
        res, why = self._command(1, MAV_CMD_DO_SET_MODE,
                                 [mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 4, 6], 3.0)
        if res is None:
            return False, "AUTO.LAND over the radio: %s" % why
        return res == 0, "AUTO.LAND %s by PX4 (radio)" % ("accepted" if res == 0 else "refused (result %d)" % res)

    def commander(self, action: str) -> Tuple[bool, str]:
        """MAV_CMD_USER_1 to the onboard commander, through PX4's forwarding."""
        res, why = self._command(COMMANDER_COMPID, MAV_CMD_USER_1, [ACTION_CODE[action]], 3.0)
        if res is None:
            return False, ("no answer from the onboard commander over the radio (%s). It answers "
                           "only with hardware.yaml commander.mavlink_commands: true" % why)
        if res == 0:
            return True, "%s accepted by the onboard commander (radio)" % action
        return False, ("%s refused by the onboard commander (radio); its reason arrives as a "
                       "NIDAR message" % action)
