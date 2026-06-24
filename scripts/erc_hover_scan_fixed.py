#!/usr/bin/env python3
"""
erc_hover_scan_fixed.py
-----------------------
Minimal documentation scenario:
  connect -> optionally set SITL params -> arm -> takeoff 2 m -> hover -> yaw scan -> land

Run with:
  python3 erc_hover_scan_fixed.py
"""

import argparse
import asyncio
import math
from dataclasses import dataclass


@dataclass
class Home:
    lat: float
    lon: float
    alt: float


def ned_to_global(home: Home, north_m: float, east_m: float, down_m: float):
    earth_r = 6_371_000.0
    d_lat = math.degrees(north_m / earth_r)
    d_lon = math.degrees(east_m / (earth_r * math.cos(math.radians(home.lat))))
    return home.lat + d_lat, home.lon + d_lon, home.alt - down_m


async def set_px4_doc_params(drone):
    params_int = {
        "EKF2_MAG_TYPE": 0,
        "EKF2_GPS_CHECK": 0,
        "COM_DISARM_PRFLT": 0,
    }
    params_float = {"COM_ARM_MAG_ANG": 180.0}
    for name, value in params_int.items():
        try:
            await drone.param.set_param_int(name, value)
            print(f"param {name}={value}")
        except Exception as exc:
            print(f"[WARN] could not set int param {name}: {exc}")
    for name, value in params_float.items():
        try:
            await drone.param.set_param_float(name, value)
            print(f"param {name}={value}")
        except Exception as exc:
            print(f"[WARN] could not set float param {name}: {exc}")


async def wait_connected(drone):
    print("Connecting to drone", end="", flush=True)
    async for state in drone.core.connection_state():
        if state.is_connected:
            print(" ✓")
            return
        print(".", end="", flush=True)


async def wait_health(drone, timeout_s: float = 45.0):
    print("Waiting for global position + home position...")
    try:
        async with asyncio.timeout(timeout_s):
            async for health in drone.telemetry.health():
                print(f"  global={health.is_global_position_ok} home={health.is_home_position_ok}")
                if health.is_global_position_ok and health.is_home_position_ok:
                    print("  health ready ✓")
                    return
    except TimeoutError:
        print("[WARN] health wait timed out. Continuing anyway because this is SITL/documentation mode.")


async def get_home(drone) -> Home:
    async for pos in drone.telemetry.position():
        home = Home(pos.latitude_deg, pos.longitude_deg, pos.absolute_altitude_m)
        print(f"Home/global reference: lat={home.lat:.7f}, lon={home.lon:.7f}, alt={home.alt:.2f}m")
        return home
    raise RuntimeError("No telemetry position received")


async def main():
    parser = argparse.ArgumentParser(description="ERC hover + yaw scan documentation flight")
    parser.add_argument("--mavsdk-address", default="udp://:14540")
    parser.add_argument("--alt", type=float, default=2.0, help="Hover altitude above home, metres")
    parser.add_argument("--hover-time", type=float, default=8.0)
    parser.add_argument("--yaw-hold", type=float, default=3.0, help="Seconds to hold each yaw heading")
    parser.add_argument("--set-params", action="store_true", help="Try to set common PX4 SITL arming params through MAVSDK")
    args = parser.parse_args()

    try:
        from mavsdk import System
    except ImportError:
        raise SystemExit("Install MAVSDK first: pip3 install mavsdk")

    drone = System()
    await drone.connect(system_address=args.mavsdk_address)
    await wait_connected(drone)

    if args.set_params:
        await set_px4_doc_params(drone)

    await wait_health(drone)
    home = await get_home(drone)
    hover_lat, hover_lon, hover_alt = ned_to_global(home, 0, 0, -args.alt)

    print("Arming...")
    await drone.action.arm()
    await asyncio.sleep(1.0)

    print(f"Taking off to {args.alt:.1f}m...")
    await drone.action.set_takeoff_altitude(args.alt)
    await drone.action.takeoff()
    await asyncio.sleep(max(5.0, args.alt * 2.5))

    print(f"Hovering for {args.hover_time:.1f}s — capture wide / QGC / camera-feed shots now.")
    await asyncio.sleep(args.hover_time)

    for heading, label in [(0, "North"), (90, "East"), (180, "South"), (270, "West"), (0, "North reset")]:
        print(f"Yaw -> {label} ({heading} deg)")
        await drone.action.goto_location(hover_lat, hover_lon, hover_alt, float(heading))
        await asyncio.sleep(args.yaw_hold)

    print("Landing...")
    await drone.action.land()
    async for in_air in drone.telemetry.in_air():
        if not in_air:
            print("Landed ✓")
            break

    try:
        await drone.action.disarm()
    except Exception as exc:
        print(f"[INFO] disarm skipped/failed, usually OK after auto-disarm: {exc}")
    print("Done.")


if __name__ == "__main__":
    asyncio.run(main())
