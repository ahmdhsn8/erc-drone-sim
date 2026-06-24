#!/usr/bin/env python3
"""
erc_screenshot_capture.py
--------------------------
Automated screenshot capture for ERC drone simulation documentation.

Connects to PX4 via MAVSDK, runs a scripted scenario (arm → takeoff → hover
→ yaw scan → waypoints → land), and takes Gazebo screenshots at each phase
using either:
  - scrot (native Linux screenshot)
  - gz service /gui/screenshot  (Gazebo built-in, if GUI is running)

Usage:
    python3 erc_screenshot_capture.py [--mode gazebo|scrot] [--output-dir ~/screenshots]

Requirements:
    pip3 install mavsdk asyncio

Run alongside the simulation:
    Terminal 1:  PX4_GZ_WORLD=erc_cage make px4_sitl gz_x500_mono_cam
    Terminal 2:  python3 erc_screenshot_capture.py
"""

import asyncio
import os
import subprocess
import time
import argparse
from datetime import datetime
from pathlib import Path

try:
    from mavsdk import System
    from mavsdk.action import ActionError
    from mavsdk.offboard import OffboardError, VelocityBodyYawspeed, PositionNedYaw
    MAVSDK_AVAILABLE = True
except ImportError:
    print("[WARN] mavsdk not installed. Running in SCREENSHOT-ONLY mode.")
    MAVSDK_AVAILABLE = False


# ─── Configuration ────────────────────────────────────────────────────────────

MAVSDK_SERVER_ADDRESS = "udp://:14540"
OUTPUT_DIR = Path.home() / "erc_screenshots"

# Phase definitions: (name, description, pre_delay_sec, post_delay_sec)
PHASES = [
    ("00_arena_overview",      "Wide arena top-down — full cage before takeoff",  2.0, 3.0),
    ("01_armed_ground",        "Drone armed on ground",                            1.0, 2.0),
    ("02_takeoff_ascending",   "Drone ascending to 2m",                            1.0, 3.0),
    ("03_hover_2m",            "Stable hover at 2m centre",                        2.0, 3.0),
    ("04_yaw_scan_start",      "Start of yaw scan — 0 deg",                       1.0, 2.0),
    ("05_yaw_scan_90",         "Yaw scan at ~90 deg",                              1.0, 2.0),
    ("06_yaw_scan_180",        "Yaw scan at ~180 deg",                             1.0, 2.0),
    ("07_nav_to_probe1",       "Navigating to Probe 1 (red)",                      1.0, 4.0),
    ("08_at_probe1",           "Hovering over Probe 1",                            1.0, 3.0),
    ("09_nav_to_probe2",       "Navigating to Probe 2 (green)",                    1.0, 4.0),
    ("10_at_probe2",           "Hovering over Probe 2",                            1.0, 3.0),
    ("11_nav_to_probe3",       "Navigating to Probe 3 (blue)",                     1.0, 4.0),
    ("12_at_probe3",           "Hovering over Probe 3",                            1.0, 3.0),
    ("13_approach_landing",    "Approaching ArUco 102 landing target",             1.0, 4.0),
    ("14_final_descent",       "Final descent over landing marker",                1.0, 3.0),
    ("15_landed",              "Mission complete — drone landed",                  1.0, 3.0),
]


# ─── Screenshot Backends ──────────────────────────────────────────────────────

def screenshot_scrot(filepath: Path, display: str = ":0") -> bool:
    """Take screenshot using scrot (X11 tool)."""
    try:
        env = os.environ.copy()
        env["DISPLAY"] = display
        result = subprocess.run(
            ["scrot", "-z", str(filepath)],
            env=env, capture_output=True, text=True, timeout=5
        )
        if result.returncode == 0:
            print(f"  [scrot] Saved: {filepath.name}")
            return True
        else:
            print(f"  [scrot] Error: {result.stderr.strip()}")
            return False
    except FileNotFoundError:
        print("  [scrot] not installed. Try: sudo apt install scrot")
        return False
    except subprocess.TimeoutExpired:
        print("  [scrot] Timeout")
        return False


def screenshot_gz(filepath: Path) -> bool:
    """Take screenshot using Gazebo's built-in screenshot service."""
    try:
        result = subprocess.run(
            [
                "gz", "service",
                "-s", "/gui/screenshot",
                "--reqtype", "gz.msgs.StringMsg",
                "--reptype", "gz.msgs.Boolean",
                "--timeout", "3000",
                "--req", f'data: "{str(filepath)}"'
            ],
            capture_output=True, text=True, timeout=8
        )
        if "data: true" in result.stdout:
            print(f"  [gz] Saved: {filepath.name}")
            return True
        else:
            print(f"  [gz] Response: {result.stdout.strip()} | err: {result.stderr.strip()}")
            return False
    except FileNotFoundError:
        print("  [gz] gz command not found in PATH")
        return False
    except subprocess.TimeoutExpired:
        print("  [gz] Timeout")
        return False


def take_screenshot(phase_name: str, mode: str, output_dir: Path) -> Path:
    """Take a screenshot and return the saved path."""
    output_dir.mkdir(parents=True, exist_ok=True)
    timestamp = datetime.now().strftime("%H%M%S")
    filename = f"{phase_name}_{timestamp}.png"
    filepath = output_dir / filename

    success = False
    if mode == "gz":
        success = screenshot_gz(filepath)
    if not success:  # fallback to scrot
        success = screenshot_scrot(filepath)

    if not success:
        # Last resort: blank placeholder so the script doesn't block
        filepath.touch()
        print(f"  [WARN] Screenshot failed for {phase_name}, created empty placeholder")

    return filepath


# ─── Flight Scenario ──────────────────────────────────────────────────────────

async def run_scenario(drone, mode: str, output_dir: Path):
    """Full scripted scenario with screenshots at each phase."""

    # Waypoints in NED relative to home (metres)
    PROBE_1   = ( 1.0,  1.5, -2.0, 0.0)   # N, E, Down, yaw_deg
    PROBE_2   = (-1.2,  0.8, -2.0, 0.0)
    PROBE_3   = ( 0.5, -2.0, -2.0, 0.0)
    LANDING_T = ( 1.5,  1.0, -2.0, 0.0)

    log = []

    def capture(phase_idx: int):
        name, desc, pre, post = PHASES[phase_idx]
        print(f"\n📸 Phase {phase_idx}: {desc}")
        time.sleep(pre)
        path = take_screenshot(name, mode, output_dir)
        log.append((name, desc, str(path)))
        time.sleep(post)

    # ── Phase 0: Arena overview (before arm) ──
    capture(0)

    # ── Connect & wait for GPS ──
    print("\n[MAVSDK] Waiting for drone connection...")
    async for health in drone.telemetry.health():
        print(f"  GPS ok={health.is_global_position_ok}  Home ok={health.is_home_position_ok}")
        if health.is_global_position_ok and health.is_home_position_ok:
            break

    # ── Arm ──
    print("[MAVSDK] Arming...")
    await drone.action.arm()
    capture(1)  # armed on ground

    # ── Takeoff to 2m ──
    print("[MAVSDK] Taking off...")
    await drone.action.set_takeoff_altitude(2.0)
    await drone.action.takeoff()
    capture(2)  # ascending
    await asyncio.sleep(4)
    capture(3)  # stable hover at 2m

    # ── Yaw scan ──
    print("[MAVSDK] Starting yaw scan...")
    capture(4)  # 0 deg

    await drone.action.goto_location(
        *(await _get_ned_as_global(drone, 0, 0, -2.0)), 90.0
    )
    await asyncio.sleep(3)
    capture(5)  # 90 deg

    await drone.action.goto_location(
        *(await _get_ned_as_global(drone, 0, 0, -2.0)), 180.0
    )
    await asyncio.sleep(3)
    capture(6)  # 180 deg

    # Reset heading
    await drone.action.goto_location(
        *(await _get_ned_as_global(drone, 0, 0, -2.0)), 0.0
    )
    await asyncio.sleep(2)

    # ── Waypoint navigation ──
    for phase_fly, phase_at, wp in [
        (7, 8, PROBE_1),
        (9, 10, PROBE_2),
        (11, 12, PROBE_3),
    ]:
        n, e, d, yaw = wp
        print(f"[MAVSDK] Navigating to NED ({n}, {e}, {d})...")
        capture(phase_fly)
        global_lat, global_lon, global_alt = await _get_ned_as_global(drone, n, e, d)
        await drone.action.goto_location(global_lat, global_lon, global_alt, yaw)
        await asyncio.sleep(5)
        capture(phase_at)

    # ── Approach landing target ──
    n, e, d, yaw = LANDING_T
    print("[MAVSDK] Approaching landing target...")
    capture(13)
    global_lat, global_lon, global_alt = await _get_ned_as_global(drone, n, e, d)
    await drone.action.goto_location(global_lat, global_lon, global_alt, yaw)
    await asyncio.sleep(4)

    # Final descent
    capture(14)
    print("[MAVSDK] Landing...")
    await drone.action.land()
    await asyncio.sleep(6)
    capture(15)

    # ── Summary ──
    print("\n" + "="*60)
    print(f"✅ Scenario complete. {len(log)} screenshots saved to:")
    print(f"   {output_dir}")
    print("="*60)
    for name, desc, path in log:
        print(f"  {name:40s}  {Path(path).name}")

    # Copy to Windows if in WSL2
    win_path = Path("/mnt/c/Users") / os.environ.get("USER", "ahmad") / "Downloads" / "erc_screenshots"
    if win_path.parent.parent.exists():
        print(f"\n📂 Copying to Windows: {win_path}")
        win_path.mkdir(parents=True, exist_ok=True)
        subprocess.run(["cp", "-r", str(output_dir) + "/.", str(win_path)], check=False)


async def _get_ned_as_global(drone, north_m: float, east_m: float, down_m: float):
    """
    Convert NED offset from home into absolute lat/lon/alt.
    Simple flat-earth approximation — valid for small distances (<500m).
    """
    async for pos in drone.telemetry.position():
        home_lat = pos.latitude_deg
        home_lon = pos.longitude_deg
        home_alt = pos.absolute_altitude_m
        break

    EARTH_R = 6_371_000.0
    import math
    d_lat = math.degrees(north_m / EARTH_R)
    d_lon = math.degrees(east_m / (EARTH_R * math.cos(math.radians(home_lat))))

    target_lat = home_lat + d_lat
    target_lon = home_lon + d_lon
    target_alt = home_alt - down_m  # NED down is negative altitude

    return target_lat, target_lon, target_alt


# ─── Screenshot-only mode (no MAVSDK) ─────────────────────────────────────────

def run_timed_screenshots(mode: str, output_dir: Path, interval: float = 5.0):
    """
    Fallback mode: just take a screenshot every N seconds.
    Useful for manual flight or when MAVSDK isn't available.
    """
    print(f"[Screenshot mode] Taking a screenshot every {interval}s.")
    print(f"Output dir: {output_dir}")
    print("Press Ctrl+C to stop.\n")

    output_dir.mkdir(parents=True, exist_ok=True)
    counter = 0
    try:
        while True:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            filename = f"frame_{counter:04d}_{timestamp}.png"
            filepath = output_dir / filename
            print(f"[{counter}] Capturing {filename} ...", end=" ")
            if mode == "gz":
                ok = screenshot_gz(filepath)
            else:
                ok = screenshot_scrot(filepath)
            if not ok:
                screenshot_scrot(filepath)
            counter += 1
            time.sleep(interval)
    except KeyboardInterrupt:
        print(f"\nStopped. {counter} screenshots saved to {output_dir}")


# ─── Main ─────────────────────────────────────────────────────────────────────

async def main():
    parser = argparse.ArgumentParser(description="ERC Gazebo simulation screenshot tool")
    parser.add_argument("--mode", choices=["gazebo", "gz", "scrot"], default="scrot",
                        help="Screenshot backend: 'gz' uses Gazebo service, 'scrot' uses X11 scrot")
    parser.add_argument("--output-dir", default=str(OUTPUT_DIR),
                        help=f"Where to save screenshots (default: {OUTPUT_DIR})")
    parser.add_argument("--interval-only", type=float, default=None, metavar="SECONDS",
                        help="Skip flight scenario, just take screenshots every N seconds")
    parser.add_argument("--mavsdk-address", default=MAVSDK_SERVER_ADDRESS,
                        help=f"MAVSDK connection string (default: {MAVSDK_SERVER_ADDRESS})")
    args = parser.parse_args()

    mode = "gz" if args.mode in ("gz", "gazebo") else "scrot"
    output_dir = Path(args.output_dir).expanduser()

    print("┌─────────────────────────────────────────────┐")
    print("│  ERC Drone — Gazebo Screenshot Capture Tool │")
    print("└─────────────────────────────────────────────┘")
    print(f"  Mode       : {mode}")
    print(f"  Output dir : {output_dir}")

    if args.interval_only is not None:
        run_timed_screenshots(mode, output_dir, args.interval_only)
        return

    if not MAVSDK_AVAILABLE:
        print("\n[INFO] MAVSDK not available. Switching to timed screenshot mode (5s interval).")
        run_timed_screenshots(mode, output_dir, 5.0)
        return

    print(f"  MAVSDK     : {args.mavsdk_address}\n")
    drone = System()
    await drone.connect(system_address=args.mavsdk_address)

    print("[MAVSDK] Connecting", end="")
    async for state in drone.core.connection_state():
        if state.is_connected:
            print(" ✓")
            break
        print(".", end="", flush=True)

    await run_scenario(drone, mode, output_dir)


if __name__ == "__main__":
    asyncio.run(main())
