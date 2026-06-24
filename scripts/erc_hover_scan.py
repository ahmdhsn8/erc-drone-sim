#!/usr/bin/env python3
"""
erc_hover_scan.py
------------------
Minimal scenario for clean documentation screenshots:
  Arm → Takeoff 2m → Hover 5s → Yaw scan 360° → Land

Use this when you just want the drone in the air for Gazebo screenshots
without running the full waypoint mission.

Run alongside simulation:
    PX4_GZ_WORLD=erc_cage make px4_sitl gz_x500_mono_cam

Then:
    python3 erc_hover_scan.py
"""

import asyncio
import time

async def main():
    try:
        from mavsdk import System
    except ImportError:
        print("Install mavsdk: pip3 install mavsdk")
        return

    drone = System()
    await drone.connect(system_address="udp://:14540")

    print("Connecting to drone", end="")
    async for state in drone.core.connection_state():
        if state.is_connected:
            print(" ✓")
            break
        print(".", end="", flush=True)

    # Wait for GPS + home
    print("Waiting for GPS lock and home position...")
    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_home_position_ok:
            print("  GPS ready ✓")
            break

    # Get home position
    async for pos in drone.telemetry.position():
        home_lat = pos.latitude_deg
        home_lon = pos.longitude_deg
        home_alt_m = pos.absolute_altitude_m
        break

    hover_alt = home_alt_m + 2.0   # 2m above ground

    print("Arming...")
    await drone.action.arm()
    await asyncio.sleep(1)

    print("Taking off to 2m...")
    await drone.action.set_takeoff_altitude(2.0)
    await drone.action.takeoff()
    await asyncio.sleep(5)

    print("Hovering at 2m — take your screenshots now!")
    print("  (waiting 8 seconds)")
    await asyncio.sleep(8)

    # Yaw scan — 4 headings, 3 seconds each
    for heading, label in [(0, "North"), (90, "East"), (180, "South"), (270, "West")]:
        print(f"  Yaw → {label} ({heading}°) — screenshot opportunity")
        await drone.action.goto_location(home_lat, home_lon, hover_alt, float(heading))
        await asyncio.sleep(3)

    # Return to centre heading
    await drone.action.goto_location(home_lat, home_lon, hover_alt, 0.0)
    await asyncio.sleep(2)

    print("Landing...")
    await drone.action.land()

    async for in_air in drone.telemetry.in_air():
        if not in_air:
            print("Landed ✓")
            break

    await drone.action.disarm()
    print("Done.")

if __name__ == "__main__":
    asyncio.run(main())
