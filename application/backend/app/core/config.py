import os
import sys
from pathlib import Path

try:
    from pydantic_settings import BaseSettings
except ImportError:
    from pydantic import BaseModel as BaseSettings

# backend/app/core/config.py -> backend/ -> nidar_gcs/
_BACKEND_DIR = Path(__file__).resolve().parents[2]
_GCS_DIR = Path(__file__).resolve().parents[3]
BUNDLE_DIR = Path(
    os.environ.get("NIDAR_GCS_BUNDLE_DIR")
    or getattr(sys, "_MEIPASS", _GCS_DIR)
)
_REPO_ROOT = os.path.abspath(
    os.environ.get("NIDAR_ROOT")
    or os.path.join(str(_GCS_DIR), "..", "..", "..")
)


def _resolve_config_dir() -> str:
    """Resolve nidar_config/config from repo checkout first, then packaged bundle."""
    repo_cfg = os.path.join(_REPO_ROOT, "catkin_ws", "src", "nidar_config", "config")
    if os.path.isdir(repo_cfg):
        return repo_cfg
    bundled_cfg = BUNDLE_DIR / "nidar_config" / "config"
    if bundled_cfg.is_dir():
        return str(bundled_cfg)
    return repo_cfg


def _resolve_weights_path() -> str:
    """Locate YOLO ONNX weights inside bundle or backend/weights."""
    for candidate in (
        BUNDLE_DIR / "backend" / "weights" / "best.onnx",
        BUNDLE_DIR / "weights" / "best.onnx",
        _BACKEND_DIR / "weights" / "best.onnx",
    ):
        if candidate.is_file():
            return str(candidate)
    return str(BUNDLE_DIR / "backend" / "weights" / "best.onnx")


_CONFIG_DIR = _resolve_config_dir()


class Settings(BaseSettings):
    # Backend
    HOST: str = "0.0.0.0"
    PORT: int = 8000
    RELOAD: bool = False
    LOG_LEVEL: str = "info"

    # Mode: DEVELOPMENT | SIMULATION | HARDWARE
    MODE: str = "DEVELOPMENT"

    # ── NIDAR simulation integration ───────────────────────────
    # Repo checkout and this package. Derived from this file's location unless NIDAR_ROOT /
    # NIDAR_GCS_BUNDLE_DIR are set (e.g. inside the packaged Electron desktop app).
    NIDAR_ROOT: str = _REPO_ROOT
    NIDAR_GCS_DIR: str = str(BUNDLE_DIR)
    # Orchestrator the START button runs (the same one used from a terminal) and the teardown
    # RESET runs (the same kill list test_takeoff.sh uses for its clean slate).
    SIM_START_SCRIPT: str = os.path.join(_REPO_ROOT, "scripts", "test_takeoff.sh")
    SIM_STOP_SCRIPT: str = os.path.join(_REPO_ROOT, "catkin_ws", "src", "nidar_bringup",
                                        "scripts", "stop_sim.sh")
    MISSION_CONFIG: str = os.path.join(_CONFIG_DIR, "mission_config.yaml")
    # The real drone's config (Hardware page CONNECT defaults: Jetson address, vehicle name).
    HARDWARE_CONFIG: str = os.path.join(_CONFIG_DIR, "hardware.yaml")
    ARENA_GRID_CONFIG: str = os.path.join(_CONFIG_DIR, "arena_grid.yaml")
    # Open the Gazebo client window as well as the web UI. Off by default: the web UI is the
    # operator display, and gzclient costs CPU that FAST-LIO and FUEL need.
    SIM_GAZEBO_GUI: bool = False
    # Seconds the stack may take from START to a connected PX4 before the UI reports ERROR.
    SIM_START_TIMEOUT_S: float = 300.0
    # Serve the original browser-side mock data instead of the simulation (UI development
    # without ROS). The real simulation path is the default.
    GCS_MOCK: bool = False
    # Built web UI, served at / when present (scripts/setup_gcs.sh builds it).
    FRONTEND_DIST: str = str(BUNDLE_DIR / "frontend" / "dist")
    WEIGHTS_PATH: str = _resolve_weights_path()

    @property
    def SIM_AVAILABLE(self) -> bool:
        return os.path.isfile(self.SIM_START_SCRIPT)

    # ROS 2 topics (used in SIMULATION/HARDWARE modes)
    ROS_ODOM_TOPIC: str = "/Odometry"
    ROS_MAP_TOPIC: str = "/projected_map"
    ROS_CAMERA_TOPIC: str = "/camera/image_raw"
    ROS_MISSION_TOPIC: str = "/nidar/mission_state"
    ROS_SURVIVOR_TOPIC: str = "/nidar/survivors"

    # CORS / frontend
    FRONTEND_URL: str = "http://localhost:5173"

    # FC / Jetson Camera Network Stream Configuration
    FC_HOST: str = "192.168.1.100"
    FC_CAMERA_PORT: int = 8554
    FC_CAMERA_URL: str = "rtsp://192.168.1.100:8554/live"
    FC_CAMERA_TYPE: str = "rtsp"  # rtsp | http | udp | tcp
    FC_RECONNECT_INTERVAL: float = 3.0

    class Config:
        env_file = str(_BACKEND_DIR / ".env")
        case_sensitive = True
        extra = "ignore"


settings = Settings()
