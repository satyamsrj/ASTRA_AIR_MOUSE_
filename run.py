#!/usr/bin/env python3
"""
ASTRA AIR MOUSE 2026 - Master Cross-Platform Project Runner
Single-command entrypoint for running simulation, Web GCS, and hardware checks.

Usage:
  python run.py                  # Full simulation (Docker / ROS) with GUI
  python run.py headless         # Headless simulation without Gazebo GUI
  python run.py rviz             # Simulation with RViz 3D visualization
  python run.py gcs              # Launch Web GCS UI on http://localhost:8000
  python run.py --hardware       # Hardware node unit tests (or Jetson G2 check)
  python run.py build            # Build PX4 SITL & Catkin workspace only
  python run.py clean            # Terminate lingering ROS / PX4 / Gazebo processes
  python run.py help             # Show this help message
"""
import sys
import os
import subprocess
import shutil
import shlex

REPO_ROOT = os.path.dirname(os.path.abspath(__file__))


def print_help():
    print("=" * 80)
    print("       ASTRA AIR MOUSE 2026 — MASTER AUTONOMOUS DRONE RUNNER")
    print("=" * 80)
    print("Usage: python run.py [COMMAND / OPTION]")
    print("")
    print("Commands:")
    print("  (no args)             Auto-build & run full autonomous flight mission in Gazebo SITL")
    print("  sim, --sim            Run full autonomous flight mission with Gazebo GUI (default)")
    print("  headless, --headless  Run full simulation headlessly (no Gazebo GUI, saves CPU)")
    print("  rviz, --rviz          Run simulation with RViz 3D point cloud & trajectory visualization")
    print("  gcs, --gcs            Launch Web GCS backend & UI on http://localhost:8000")
    print("  hardware, --hardware  Run hardware node unit tests (or Jetson G2 check on Linux)")
    print("  build, --build-only   Compile PX4 SITL target & Catkin workspace without launching")
    print("  clean, --clean        Stop all simulation, Gazebo, PX4, FAST-LIO, and FUEL processes")
    print("  help, -h, --help      Display this help reference")
    print("")
    print("Examples:")
    print("  python run.py                # Launch complete end-to-end mission")
    print("  python run.py headless       # Run headlessly on low-resource machines / CI")
    print("  python run.py gcs            # Open Web GCS UI at http://localhost:8000")
    print("  python run.py --hardware     # Run offline hardware node unit tests")
    print("=" * 80)


def main():
    args = sys.argv[1:]

    # 0. Help output (cross-platform, works without Docker)
    if len(args) >= 1 and args[0] in ["help", "--help", "-h"]:
        print_help()
        sys.exit(0)

    # 1. Unix / Linux / macOS / WSL: Delegate directly to ./run.sh
    if sys.platform != "win32":
        run_sh = os.path.join(REPO_ROOT, "run.sh")
        sys.exit(subprocess.call(["bash", run_sh] + args))

    # 2. Windows native hardware unit tests (no ROS/Docker required)
    if any(a in ["hardware", "--hardware", "-hw"] for a in args):
        hw_args = [a for a in args if a not in ["hardware", "--hardware", "-hw"]]
        hw_test = os.path.join(REPO_ROOT, "catkin_ws", "src", "nidar_hardware", "test", "test_hw_nodes.py")
        sys.exit(subprocess.call([sys.executable, hw_test] + hw_args))

    # 3. Windows Host Execution via Docker Desktop
    docker_cmd = shutil.which("docker")

    if docker_cmd:
        print("=" * 80)
        print(" ASTRA AIR MOUSE 2026 — DOCKER SIMULATION RUNNER (WINDOWS HOST)")
        print("=" * 80)
        container_name = "ros_workspace"
        image_name = "ros-noetic-workspace"
        internal_args = " ".join(shlex.quote(a) for a in args) if args else ""

        check = subprocess.run(["docker", "container", "inspect", container_name], capture_output=True)
        if check.returncode == 0:
            print(f"Starting and attaching to existing container '{container_name}'...")
            subprocess.run(["docker", "start", container_name], capture_output=True)
            cmd = ["docker", "exec", "-it", container_name, "/bin/bash", "-c", f"cd /home/developer/NIDAR && ./run.sh --internal {internal_args}"]
        else:
            print(f"Creating persistent container '{container_name}'...")
            cmd = [
                "docker", "run", "-it",
                "--name", container_name,
                "--ipc=host",
                "--privileged",
                "-p", "8000:8000",
                "-e", "LIBGL_ALWAYS_SOFTWARE=0",
                "-e", "QT_X11_NO_MITSHM=1",
                "-v", f"{REPO_ROOT}:/home/developer/NIDAR",
                "-w", "/home/developer/NIDAR",
                image_name,
                "/bin/bash", "-c", f"cd /home/developer/NIDAR && ./run.sh --internal {internal_args}"
            ]
        sys.exit(subprocess.call(cmd))
    else:
        print("=" * 80)
        print(" ASTRA AIR MOUSE 2026 — SINGLE COMMAND MASTER RUNNER")
        print("=" * 80)
        print(" Host Environment: Windows (Native)")
        print(" Docker was not detected in system PATH.")
        print("")
        print(" The full autonomous simulation (Gazebo Classic + PX4 SITL + FAST-LIO2 + FUEL)")
        print(" and Web GCS run inside the official Ubuntu/ROS container.")
        print("")
        print(" Quick Setup:")
        print("   1. Install Docker Desktop: https://docs.docker.com/desktop/setup/install/windows-install/")
        print("   2. Re-run: python run.py (or ./run.sh)")
        print("")
        print(" Standalone Hardware Node Unit Tests (No ROS/Docker Required):")
        print("   python run.py --hardware")
        print("   python catkin_ws/src/nidar_hardware/test/test_hw_nodes.py")
        print("")
        print(" Run 'python run.py help' to view all CLI commands.")
        print("=" * 80)


if __name__ == "__main__":
    main()
