#!/usr/bin/env python3
"""
erc_screenshot_capture_fixed.py
--------------------------------
Runs a documentation flight and captures screenshots at useful phases.

Examples:
  python3 erc_screenshot_capture_fixed.py --mode gz
  python3 erc_screenshot_capture_fixed.py --mode scrot --output-dir ~/erc_screenshots
  python3 erc_screenshot_capture_fixed.py --interval-only 5
"""

import argparse
import asyncio
import csv
import math
import os
import subprocess
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

try:
    from mavsdk import System
    MAVSDK_AVAILABLE = True
except ImportError:
    MAVSDK_AVAILABLE = False


@dataclass
class Home:
    lat: float
    lon: float
    alt: float


WAYPOINTS_NED = {
    "probe1": (1.0, 1.5, -2.0, 0.0),
    "probe2": (-1.2, 0.8, -2.0, 90.0),
    "probe3": (0.5, -2.0, -2.0, 180.0),
    "landing": (1.5, 1.0, -2.0, 0.0),
}


def ned_to_global(home: Home, north_m: float, east_m: float, down_m: float):
    earth_r = 6_371_000.0
    d_lat = math.degrees(north_m / earth_r)
    d_lon = math.degrees(east_m / (earth_r * math.cos(math.radians(home.lat))))
    return home.lat + d_lat, home.lon + d_lon, home.alt - down_m


def screenshot_scrot(filepath: Path, display: str | None = None) -> bool:
    env = os.environ.copy()
    if display:
        env["DISPLAY"] = display
    try:
        result = subprocess.run(["scrot", "-z", str(filepath)], env=env, capture_output=True, text=True, timeout=8)
    except FileNotFoundError:
        print("[scrot] missing. Install with: sudo apt install scrot")
        return False
    except subprocess.TimeoutExpired:
        print("[scrot] timeout")
        return False
    if result.returncode == 0 and filepath.exists() and filepath.stat().st_size > 0:
        print(f"  saved {filepath.name}")
        return True
    print(f"[scrot] failed: {result.stderr.strip()}")
    return False


def screenshot_gz(filepath: Path) -> bool:
    try:
        result = subprocess.run([
            "gz", "service", "-s", "/gui/screenshot",
            "--reqtype", "gz.msgs.StringMsg",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "5000",
            "--req", f'data: "{filepath}"'
        ], capture_output=True, text=True, timeout=10)
    except FileNotFoundError:
        print("[gz] command missing from PATH")
        return False
    except subprocess.TimeoutExpired:
        print("[gz] screenshot service timeout")
        return False
    ok = "data: true" in result.stdout
    if ok and filepath.exists() and filepath.stat().st_size > 0:
        print(f"  saved {filepath.name}")
        return True
    print(f"[gz] failed: stdout={result.stdout.strip()} stderr={result.stderr.strip()}")
    return False


def take_screenshot(label: str, mode: str, output_dir: Path, display: str | None = None) -> Path:
    output_dir.mkdir(parents=True, exist_ok=True)
    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    path = output_dir / f"{label}_{ts}.png"
    ok = False
    if mode == "gz":
        ok = screenshot_gz(path)
    if not ok:
        ok = screenshot_scrot(path, display)
    if not ok:
        print(f"[WARN] screenshot failed: {label}")
    return path


async def wait_connected(drone):
    print("[MAVSDK] connecting", end="", flush=True)
    async for state in drone.core.connection_state():
        if state.is_connected:
            print(" ✓")
            return
        print(".", end="", flush=True)


async def wait_health(drone, timeout_s: float = 45.0):
    print("[MAVSDK] waiting for health/home...")
    try:
        async with asyncio.timeout(timeout_s):
            async for health in drone.telemetry.health():
                print(f"  global={health.is_global_position_ok} home={health.is_home_position_ok}")
                if health.is_global_position_ok and health.is_home_position_ok:
                    return
    except TimeoutError:
        print("[WARN] health wait timed out; continuing for SITL documentation scenario")


async def get_home(drone) -> Home:
    async for pos in drone.telemetry.position():
        return Home(pos.latitude_deg, pos.longitude_deg, pos.absolute_altitude_m)
    raise RuntimeError("No telemetry position received")


async def maybe_set_params(drone):
    int_params = {"EKF2_MAG_TYPE": 0, "EKF2_GPS_CHECK": 0, "COM_DISARM_PRFLT": 0}
    float_params = {"COM_ARM_MAG_ANG": 180.0}
    for name, val in int_params.items():
        try:
            await drone.param.set_param_int(name, val)
            print(f"  set {name}={val}")
        except Exception as exc:
            print(f"  [WARN] {name} not set: {exc}")
    for name, val in float_params.items():
        try:
            await drone.param.set_param_float(name, val)
            print(f"  set {name}={val}")
        except Exception as exc:
            print(f"  [WARN] {name} not set: {exc}")


async def goto_ned(drone, home: Home, n: float, e: float, d: float, yaw: float):
    lat, lon, alt = ned_to_global(home, n, e, d)
    await drone.action.goto_location(lat, lon, alt, yaw)


async def capture_phase(log, label, description, mode, outdir, display, settle_s=1.0):
    print(f"\n📸 {label}: {description}")
    await asyncio.sleep(settle_s)
    path = take_screenshot(label, mode, outdir, display)
    log.append((label, description, str(path)))
    return path


async def run_documentation_scenario(args):
    if not MAVSDK_AVAILABLE:
        print("[WARN] MAVSDK not installed. Falling back to interval screenshot mode.")
        run_interval_only(args)
        return

    outdir = Path(args.output_dir).expanduser()
    drone = System()
    await drone.connect(system_address=args.mavsdk_address)
    await wait_connected(drone)

    if args.set_params:
        print("[MAVSDK] setting documentation SITL params...")
        await maybe_set_params(drone)

    log = []
    await capture_phase(log, "00_arena_overview", "wide top-down / before arming", args.mode, outdir, args.display, 1.0)

    await wait_health(drone)
    home = await get_home(drone)
    print(f"[MAVSDK] home reference lat={home.lat:.7f}, lon={home.lon:.7f}, alt={home.alt:.2f}")

    print("[MAVSDK] arming")
    await drone.action.arm()
    await capture_phase(log, "01_armed_ground", "armed on ground", args.mode, outdir, args.display, 1.0)

    print("[MAVSDK] takeoff to 2 m")
    await drone.action.set_takeoff_altitude(2.0)
    await drone.action.takeoff()
    await capture_phase(log, "02_takeoff_ascending", "ascending to 2 m", args.mode, outdir, args.display, 2.0)
    await asyncio.sleep(4.0)
    await capture_phase(log, "03_hover_2m", "stable hover at arena centre", args.mode, outdir, args.display, 1.0)

    for yaw, label in [(0, "04_yaw_scan_000"), (90, "05_yaw_scan_090"), (180, "06_yaw_scan_180"), (270, "07_yaw_scan_270")]:
        await goto_ned(drone, home, 0, 0, -2.0, yaw)
        await capture_phase(log, label, f"yaw scan heading {yaw} deg at 2 m", args.mode, outdir, args.display, 2.0)

    sequence = [
        ("08_midflight_to_probe1", "mid-flight to red probe 1", WAYPOINTS_NED["probe1"]),
        ("09_at_probe1", "hovering over red probe 1", WAYPOINTS_NED["probe1"]),
        ("10_midflight_to_probe2", "mid-flight to green probe 2", WAYPOINTS_NED["probe2"]),
        ("11_at_probe2", "hovering over green probe 2", WAYPOINTS_NED["probe2"]),
        ("12_midflight_to_probe3", "mid-flight to blue probe 3", WAYPOINTS_NED["probe3"]),
        ("13_at_probe3", "hovering over blue probe 3", WAYPOINTS_NED["probe3"]),
        ("14_precision_landing_approach", "approaching ArUco 102 landing target", WAYPOINTS_NED["landing"]),
    ]

    for label, description, wp in sequence:
        n, e, d, yaw = wp
        await goto_ned(drone, home, n, e, d, yaw)
        # For "midflight" labels capture early; for "at" labels capture after more settling.
        settle = 2.0 if "midflight" in label or "approach" in label else 5.0
        await capture_phase(log, label, description, args.mode, outdir, args.display, settle)

    print("[MAVSDK] final descent / land")
    await capture_phase(log, "15_final_descent", "last view before land command", args.mode, outdir, args.display, 1.0)
    await drone.action.land()
    await asyncio.sleep(6.0)
    await capture_phase(log, "16_landed", "mission complete, landed", args.mode, outdir, args.display, 1.0)

    try:
        await drone.action.disarm()
    except Exception:
        pass

    csv_path = outdir / "erc_screenshot_manifest.csv"
    with csv_path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["label", "description", "path"])
        writer.writerows(log)
    print(f"\nSaved manifest: {csv_path}")

    if args.copy_to_windows:
        win_dir = Path(args.copy_to_windows).expanduser()
        win_dir.mkdir(parents=True, exist_ok=True)
        subprocess.run(["cp", "-r", str(outdir) + "/.", str(win_dir)], check=False)
        print(f"Copied screenshots to: {win_dir}")


def run_interval_only(args):
    outdir = Path(args.output_dir).expanduser()
    outdir.mkdir(parents=True, exist_ok=True)
    print(f"Manual screenshot mode every {args.interval_only}s. Ctrl+C to stop.")
    i = 0
    try:
        while True:
            take_screenshot(f"manual_{i:04d}", args.mode, outdir, args.display)
            i += 1
            time.sleep(args.interval_only)
    except KeyboardInterrupt:
        print(f"Stopped. Screenshots in {outdir}")


def main():
    parser = argparse.ArgumentParser(description="ERC Gazebo documentation screenshot scenario")
    parser.add_argument("--mode", choices=["gz", "gazebo", "scrot"], default="gz")
    parser.add_argument("--output-dir", default=str(Path.home() / "erc_screenshots"))
    parser.add_argument("--mavsdk-address", default="udp://:14540")
    parser.add_argument("--display", default=os.environ.get("DISPLAY", ":0"), help="X11 display for scrot fallback")
    parser.add_argument("--interval-only", type=float, default=None, help="Only take screenshots every N seconds")
    parser.add_argument("--set-params", action="store_true", help="Try to set common SITL arming params through MAVSDK")
    parser.add_argument("--copy-to-windows", default=None, help="Optional Windows/WSL path, e.g. /mnt/c/Users/ahmad/Downloads/erc_screenshots")
    args = parser.parse_args()
    args.mode = "gz" if args.mode in ("gz", "gazebo") else "scrot"

    if args.interval_only is not None:
        run_interval_only(args)
        return
    asyncio.run(run_documentation_scenario(args))


if __name__ == "__main__":
    main()
