"""HardwareService — the real drone behind the Hardware dashboard.

The drone runs the whole stack on its Jetson (nidar_hardware, hw_bringup.sh), with the ROS master
there. This service links the GCS to it over the Wi-Fi: it runs the same ROS bridge as the
simulation, with ROS_MASTER_URI pointing at the Jetson and NIDAR_GCS_PROFILE=hardware, which keeps
the point clouds and raw images on the drone (scripts/gcs_ros_bridge.py, "Profiles").

Everything the Simulation dashboard shows is shaped the same way (SimulationService: pose in the
arena frame, health, mission phases, survivors, timeline). What differs:
  * there is nothing to start or stop: CONNECT links to a stack the drone already runs;
  * TAKEOFF / ABORT / LAND go to the onboard commander (nidar_hardware/mission_commander.py,
    /nidar/cmd/<action>), which runs its pre-flight checks before it arms;
  * the commander's checks (/nidar/onboard/status) are passed through for the checklist panel.

Two links, either or both (the Connect dialog):
  ros    the Wi-Fi ROS link (RosLink): everything, map and camera included. `self.ros`.
  radio  MAVLink over a telemetry radio on TELEM1, or UDP / TCP (RadioLink): telemetry, phase,
         readiness, survivors and the three commands, no map or camera. `self.radio`.
The dashboard reads `self.link`: the ROS link while it streams, else the radio. Commands go over
the ROS link when it is up and fall back to the radio; LAND over the radio is PX4's own AUTO.LAND,
so it needs neither the Wi-Fi nor the Jetson.
"""

from __future__ import annotations

import asyncio
import os
import re
import socket
import time
from typing import Any, Dict, Optional

from app.core.config import settings
from app.models.mission import AutonomyInfo
from app.models.telemetry import DroneState, SubsystemHealth, SubsystemStatus
from app.services.radio_link import RadioLink, grid_from_label as radio_grid
from app.services.ros_link import RosLink
from app.services.sim_service import SimulationService, _load_yaml

ACTIONS = ("takeoff", "abort", "land")
LINK_TIMEOUT_S = 20.0     # CONNECT: bridge attached and streaming state


def hardware_defaults() -> Dict[str, Any]:
    """Connection defaults from the drone's own config (nidar_config/config/hardware.yaml)."""
    hw = _load_yaml(settings.HARDWARE_CONFIG, "hardware")
    net = hw.get("network", {}) or {}
    return {"drone_name": hw.get("vehicle_name", "NIDAR-01"),
            "host": net.get("jetson_ip", "10.42.0.50"),
            "ros_port": 11311,
            "gcs_ip": net.get("gcs_ip", "")}


def world_from_local() -> tuple:
    """camera_init (PX4's local frame) in the arena world frame, (x, y, z, yaw), read from the
    static transform the onboard stack publishes (nidar_fuel_upstream.launch world_to_map_tf;
    map -> camera_init is the identity). The ROS link gets it from /tf_static; the radio cannot."""
    path = os.path.join(settings.NIDAR_ROOT, "catkin_ws", "src", "nidar_bringup", "launch",
                        "nidar_fuel_upstream.launch")
    try:
        with open(path) as f:
            m = re.search(r'name="world_to_map_tf"[^>]*args="([^"]+)"', f.read())
        a = m.group(1).split()
        return float(a[0]), float(a[1]), float(a[2]), float(a[3])
    except Exception as e:
        print("[HardwareService] world -> camera_init unknown (%s): radio positions are pad-relative" % e)
        return 0.0, 0.0, 0.0, 0.0


def serial_ports() -> list:
    """Serial ports on this machine, for the radio (a SiK radio shows as ttyUSB / COMn)."""
    try:
        import serial.tools.list_ports
        return [{"port": p.device, "description": p.description or p.device}
                for p in serial.tools.list_ports.comports()]
    except Exception:
        return []


def local_ip_towards(host: str) -> Optional[str]:
    """This machine's address on the interface that routes to `host` (no packet is sent)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((host, 11311))
        return s.getsockname()[0]
    except OSError:
        return None
    finally:
        s.close()


def master_reachable(host: str, port: int, timeout: float = 2.0) -> Optional[str]:
    """None if a TCP connection to the ROS master opens, else why not."""
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return None
    except socket.timeout:
        return "no answer from %s:%d (Jetson off, or not on this Wi-Fi?)" % (host, port)
    except OSError as e:
        return "%s:%d: %s (is the onboard stack up? jetson_onboard.sh bringup)" % (
            host, port, e.strerror or e)


class HardwareService(SimulationService):
    FC_LABEL = "PX4"

    def __init__(self) -> None:
        super().__init__()
        self.radio = RadioLink(world_from_local())
        self.radio_config: Dict[str, Any] = {}
        self.sim_state = "STOPPED"      # STOPPED = not linked; RUNNING = linked to the drone
        self.config: Dict[str, Any] = hardware_defaults()
        self.linked = False             # the operator pressed CONNECT (and not DISCONNECT)
        self.link_lost_at: Optional[float] = None
        self.last_command: Optional[Dict[str, Any]] = None
        self._connecting = False
        self._radio_was_up = False

    # SimulationService assigns and reads `self.link`. Here it is the link the dashboard shows.
    @property
    def link(self) -> Any:
        ros, radio = self.__dict__.get("ros"), self.__dict__.get("radio")
        if radio is not None and radio.connected and not (ros is not None and ros.connected):
            return radio
        return ros

    @link.setter
    def link(self, value: RosLink) -> None:
        self.__dict__["ros"] = value

    def _camera_link(self) -> RosLink:
        return self.ros

    # -- link ---------------------------------------------------------------------------------

    def _on_bridge_status(self, status: str) -> None:
        if not self.linked:
            return
        if status == "connected":
            self.add_event("ROS LINK UP — %s" % self.ros.env.get("ROS_MASTER_URI"), "SUCCESS")
        elif status == "stopped" and self.link_lost_at is None:
            # The drone's ROS master went away (Wi-Fi gone, stack restarted, Jetson rebooted).
            # The run is kept (a Wi-Fi drop mid-flight is not a new flight; the latched survivors
            # come back with the link); the next TAKEOFF starts a new one.
            self.link_lost_at = time.time()
            self.add_event("ROS LINK TO THE DRONE LOST — RECONNECTING%s" % (
                "; THE RADIO LINK CARRIES ON" if self.radio.connected else ""), "ERROR")

    async def connect(self, cfg: Dict[str, Any]) -> Dict[str, Any]:
        if self._connecting:
            return {"ok": False, "detail": "a connection attempt is already running"}
        self._connecting = True
        try:
            await self._disconnect_ros()
            host = str(cfg.get("host") or self.config["host"]).strip()
            port = int(cfg.get("ros_port") or 11311)
            gcs_ip = str(cfg.get("gcs_ip") or "").strip() or local_ip_towards(host)
            self.config = {"drone_name": cfg.get("drone_name") or self.config["drone_name"],
                           "host": host, "ros_port": port, "gcs_ip": gcs_ip or ""}
            self.add_event("CONNECTING TO %s — ROS MASTER %s:%d" % (
                self.config["drone_name"], host, port), "INFO")
            why = await asyncio.get_event_loop().run_in_executor(None, master_reachable, host, port)
            if why:
                self.add_event("CONNECTION FAILED: %s" % why, "ERROR")
                return {"ok": False, "detail": why}
            if not gcs_ip:
                why = "no network route to %s" % host
                self.add_event("CONNECTION FAILED: %s" % why, "ERROR")
                return {"ok": False, "detail": why}
            # ROS_IP: the Jetson connects back to this machine (XML-RPC) at this address.
            self.ros.env = {"ROS_MASTER_URI": "http://%s:%d" % (host, port), "ROS_IP": gcs_ip,
                            "ROS_HOSTNAME": None, "NIDAR_GCS_PROFILE": "hardware"}
            # No reset here: a link opened mid-flight keeps the run (survivors, phases, timer);
            # TAKEOFF and a full DISCONNECT start a new one.
            self.linked = True
            self.link_lost_at = None
            self.ros.start()
            t0 = time.time()
            while time.time() - t0 < LINK_TIMEOUT_S:
                if self.ros.connected:
                    self.sim_state = "RUNNING"
                    self.add_event("LINKED TO %s (GCS %s)" % (self.config["drone_name"], gcs_ip),
                                   "SUCCESS")
                    return {"ok": True, "detail": "linked to %s:%d" % (host, port)}
                await asyncio.sleep(0.2)
            await self._disconnect_ros()
            why = ("the ROS master answers but no data arrives: check that ROS_IP on the Jetson "
                   "is its Wi-Fi address and that this machine (%s) is reachable from it" % gcs_ip)
            self.add_event("CONNECTION FAILED: %s" % why, "ERROR")
            return {"ok": False, "detail": why}
        finally:
            self._connecting = False

    async def _disconnect_ros(self) -> None:
        self.linked = False
        await self.ros.stop()
        self.ros.map = None
        self.ros.survivors = []

    async def disconnect(self, quiet: bool = False) -> None:
        """Close every link (DISCONNECT on the page). The drone keeps running."""
        was = self.linked or self.radio.status != "stopped"
        await self._disconnect_ros()
        await self.disconnect_radio(quiet=True)
        self.sim_state = "STOPPED"
        self._reset_run()
        if was and not quiet:
            self.add_event("DISCONNECTED FROM %s (the drone keeps running)" % self.config["drone_name"],
                           "WARN")

    async def connect_radio(self, cfg: Dict[str, Any]) -> Dict[str, Any]:
        """The MAVLink link: cfg device = a serial port (the radio), 'udpin:0.0.0.0:<port>',
        'udpout:<host>:<port>' or 'tcp:<host>:<port>'; baud for a serial port."""
        device = str(cfg.get("device") or "").strip()
        if not device:
            return {"ok": False, "detail": "no radio port or address given"}
        baud = int(cfg.get("baud") or 57600)
        mirror = bool(cfg.get("qgc_mirror", True))
        self.add_event("OPENING THE MAVLINK LINK — %s%s" % (
            device, "" if ":" in device else " @ %d BAUD" % baud), "INFO")
        loop = asyncio.get_event_loop()
        why = await loop.run_in_executor(None, self.radio.start, device, baud, mirror)
        if why:
            self.add_event("MAVLINK LINK FAILED: %s" % why, "ERROR")
            return {"ok": False, "detail": why}
        self.radio_config = {"device": device, "baud": baud, "qgc_mirror": mirror}
        t0 = time.time()
        while time.time() - t0 < 8.0:
            if self.radio.connected:
                self.sim_state = "RUNNING"
                self._radio_was_up = True
                self.add_event("MAVLINK LINK UP — PX4 HEARTBEAT ON %s" % device, "SUCCESS")
                return {"ok": True, "detail": "PX4 heartbeat on %s" % device}
            await asyncio.sleep(0.2)
        await loop.run_in_executor(None, self.radio.stop)
        why = ("%s opened but no PX4 heartbeat in 8 s: check the radio pair is bound and powered, "
               "the baud (%d) matches the radio's serial speed, and PX4 MAV_0_CONFIG = TELEM1"
               % (device, baud) if ":" not in device else
               "%s opened but no PX4 heartbeat in 8 s: is PX4 or MAVROS sending to this port?" % device)
        self.add_event("MAVLINK LINK FAILED: %s" % why, "ERROR")
        return {"ok": False, "detail": why}

    async def disconnect_ros(self) -> None:
        """Close the Wi-Fi ROS link only."""
        was = self.linked
        await self._disconnect_ros()
        if was:
            self.add_event("WI-FI ROS LINK CLOSED%s" % (
                " — THE RADIO LINK CARRIES ON" if self.radio.connected else ""), "WARN")

    async def disconnect_radio(self, quiet: bool = False) -> None:
        was = self.radio.status != "stopped"
        await asyncio.get_event_loop().run_in_executor(None, self.radio.stop)
        self._radio_was_up = False
        if was and not quiet:
            self.add_event("MAVLINK LINK CLOSED", "WARN")

    @staticmethod
    def _status(linked: bool, up: bool) -> str:
        if not linked:
            return "DISCONNECTED"
        return "CONNECTED" if up else "DEGRADED"

    @property
    def ros_status(self) -> str:
        if self._connecting:
            return "CONNECTING"
        return self._status(self.linked, self.ros.connected)

    @property
    def radio_status(self) -> str:
        if self.radio.status == "connecting":
            return "CONNECTING"
        return self._status(self.radio.status != "stopped", self.radio.connected)

    @property
    def link_status(self) -> str:
        """Overall: CONNECTED while any link streams; DEGRADED when the links that were opened
        are all silent; CONNECTING / DISCONNECTED otherwise."""
        if self.ros.connected or self.radio.connected:
            return "CONNECTED"
        if self._connecting or self.radio.status == "connecting":
            return "CONNECTING"
        if self.linked or self.radio.status != "stopped":
            return "DEGRADED"
        return "DISCONNECTED"

    # -- commands -----------------------------------------------------------------------------

    async def command(self, action: str) -> Dict[str, Any]:
        if action not in ACTIONS:
            return {"ok": False, "detail": "unknown action %r" % action}
        if not (self.ros.connected or self.radio.connected):
            self.add_event("%s NOT SENT — NO LINK TO THE DRONE" % action.upper(), "ERROR")
            return {"ok": False, "detail": "no link to the drone"}
        via = "WI-FI" if self.ros.connected else "RADIO"
        self.add_event("%s REQUESTED BY OPERATOR (%s)" % (action.upper(), via),
                       "ERROR" if action == "abort" else "WARN")
        loop = asyncio.get_event_loop()
        ok, detail = False, "no link"
        if self.ros.connected:
            res = await self.ros.command({"cmd": "onboard", "action": action}, timeout=8.0)
            ok, detail = bool(res.get("ok")), res.get("detail") or ""
            if not ok and action in ("abort", "land") and self._armed():
                # ABORT is the mission tree's brake-and-land, LAND the commander's AUTO.LAND. If
                # either is not taken (tree not listening, commander down), land with PX4
                # straight through MAVROS rather than do nothing.
                self.add_event("%s NOT ACCEPTED (%s) — FALLING BACK TO PX4 AUTO.LAND VIA MAVROS"
                               % (action.upper(), detail), "ERROR")
                res = await self.ros.command({"cmd": "land"}, timeout=8.0)
                ok = bool(res.get("ok"))
                detail = "fallback AUTO.LAND %s" % ("sent" if ok else "failed: %s" % res.get("detail"))
        if not ok and self.radio.connected and (action != "takeoff" or not self.ros.connected):
            # Over the radio: LAND is PX4's own (no Wi-Fi or Jetson needed); TAKEOFF and ABORT
            # go to the commander, and an ABORT it does not take becomes PX4 AUTO.LAND.
            if self.ros.connected:
                self.add_event("%s FAILED OVER WI-FI (%s) — TRYING THE RADIO" % (action.upper(), detail),
                               "ERROR")
            if action == "land":
                ok, detail = await loop.run_in_executor(None, self.radio.set_mode_land)
            else:
                ok, detail = await loop.run_in_executor(None, self.radio.commander, action)
                if not ok and action == "abort" and self._armed():
                    self.add_event("ABORT NOT ACCEPTED OVER THE RADIO (%s) — PX4 AUTO.LAND" % detail,
                                   "ERROR")
                    ok, detail = await loop.run_in_executor(None, self.radio.set_mode_land)
        if ok:
            if action == "takeoff":
                self._reset_run()       # a new flight: fresh timer, phases and survivors
            elif action == "abort":
                self.aborted = True
            self.add_event("%s ACCEPTED — %s" % (action.upper(), detail), "SUCCESS")
        else:
            self.add_event("%s REFUSED — %s" % (action.upper(), detail), "ERROR")
        self.last_command = {"action": action, "ok": ok, "detail": detail, "time": time.time()}
        return {"ok": ok, "detail": detail}

    def trigger_abort(self) -> None:
        asyncio.get_event_loop().create_task(self.command("abort"))

    def _armed(self) -> bool:
        for link in (self.ros, self.radio):
            if link.connected:
                return bool((link.state.get("mavros") or {}).get("armed"))
        return False

    # -- periodic -----------------------------------------------------------------------------

    def _update(self) -> None:
        if self.ros.connected and self.link_lost_at is not None:
            self.add_event("ROS LINK TO THE DRONE RESTORED after %.0f s"
                           % (time.time() - self.link_lost_at), "SUCCESS")
            self.link_lost_at = None
        if self.radio.status != "stopped":
            up = self.radio.connected
            if up != self._radio_was_up:
                self.add_event("MAVLINK LINK %s" % ("RESTORED" if up else "LOST — NO PX4 HEARTBEAT"),
                               "SUCCESS" if up else "ERROR")
                self._radio_was_up = up
        # Radio-only: the radio is the dashboard's source; PX4 and commander texts go on the
        # timeline (with the ROS link up, they arrive through /rosout instead).
        while self.radio.texts:
            sev, text = self.radio.texts.popleft()
            if not self.ros.connected:
                self.add_event("FCU (RADIO): %s" % text, "ERROR" if sev <= 3 else "WARN" if sev == 4 else "INFO")
        if not self.ros.connected and self.radio.connected:
            self._merge_radio_survivors()
        if not (self.linked or self.radio.status != "stopped"):
            return
        if self.ros.connected or self.radio.connected:
            self.sim_state = "RUNNING"
        st = self.link.state if self.link is not None and self.link.connected else {}
        if st:
            self._narrate(st, st.get("mavros") or {})

    def _merge_radio_survivors(self) -> None:
        """Radio reports ("NIDAR SV") add to and update the list, never remove: the radio may
        have been opened after earlier survivors were reported (over Wi-Fi or before)."""
        snap = [(s["id"], s["grid_x"], s["grid_y"]) for s in self.radio.survivors]
        if snap == getattr(self, "_radio_sv_snap", None):
            return
        self._radio_sv_snap = snap
        merged = {}
        for sid, sv in self.survivors.items():
            gx, gy = radio_grid(sv.gridLabel)
            merged[sid] = {"id": sid, "grid_x": gx, "grid_y": gy, "x": sv.position.x,
                           "y": sv.position.y, "z": sv.position.z,
                           "confidence": sv.confidence / 100.0}
        for s in self.radio.survivors:
            merged[s["id"]] = s
        self._on_survivors(sorted(merged.values(), key=lambda s: s["id"]))

    async def run(self) -> None:
        # The bridge starts on CONNECT, not here.
        while True:
            try:
                self._update()
            except Exception as e:
                print("[HardwareService] update error: %r" % e)
            await asyncio.sleep(0.1)

    # -- views --------------------------------------------------------------------------------

    def onboard(self) -> Optional[Dict[str, Any]]:
        return self.link.state.get("onboard") if self.link is not None and self.link.connected else None

    def drone(self) -> DroneState:
        d = super().drone()
        d.id = self.config["drone_name"]
        return d

    def health(self) -> Dict[str, SubsystemHealth]:
        h = super().health()
        # LiDAR liveness is livox_restamp's 1 Hz report on the drone, not the point clouds.
        a = self.link.age("lidar")
        h["lidar"].status = SubsystemStatus.ONLINE if a < 2.5 else (
            SubsystemStatus.DEGRADED if a < 5.0 else SubsystemStatus.OFFLINE)
        h["lidar"].name = "Mid-360"
        t = h["px4"].lastUpdate
        h["ros2"] = SubsystemHealth(name="Wi-Fi (ROS)", status=SubsystemStatus.CONNECTED
                                    if self.ros.connected else SubsystemStatus.OFFLINE, lastUpdate=t)
        h["radio"] = SubsystemHealth(name="Radio (MAVLink)", status=SubsystemStatus.CONNECTED
                                     if self.radio.connected else SubsystemStatus.OFFLINE, lastUpdate=t)
        return h

    def autonomy(self) -> AutonomyInfo:
        a = super().autonomy()
        ob = self.onboard()
        if a.state == "IDLE":
            a.reason = "Not linked. CONNECT to the drone: Wi-Fi (ROS) and/or the telemetry radio."
        elif a.state == "INIT":
            if not (self.ros.connected or self.radio.connected):
                a.reason = "Waiting for a link to the drone"
            elif ob is None:
                a.reason = ("Waiting for the onboard commander (/nidar/onboard/status)"
                            if self.ros.connected else
                            "Radio only: waiting for the commander's NIDAR RDY message (every 30 s)")
            elif ob.get("busy"):
                a.reason = "Takeoff sequence running: AUTO.TAKEOFF → arm → OFFBOARD"
            elif ob.get("ready"):
                a.reason = "READY FOR TAKEOFF — every pre-flight check passes"
            else:
                a.reason = "Not ready: %s" % ob.get("reason")
        elif a.state == "TAKEOFF":
            a.reason = "Armed — the mission tree is climbing to cruise altitude"
        elif a.state == "ABORT":
            a.reason = "Operator abort — the mission tree brakes and lands in place"
        return a

    def get_state(self) -> Dict[str, Any]:
        s = super().get_state()
        s["mode"] = "HARDWARE"
        s["onboard"] = self.onboard()
        s["armed"] = self._armed()
        s["link"] = {"status": self.link_status, "config": self.config,
                     "last_command": self.last_command,
                     "ros": {"status": self.ros_status},
                     "radio": {"status": self.radio_status, "config": self.radio_config,
                               "rssi": self.radio.rssi, "error": self.radio.error}}
        return s

    def camera_status(self) -> Dict[str, Any]:
        s = super().camera_status()
        s.update(camera_source="SIYI A8 mini — /nidar/gcs/camera/compressed (onboard JPEG)",
                 fc_host="%s (Jetson)" % self.config["host"],
                 model_status="RUNNING ONBOARD (Jetson, NCNN)")
        return s
