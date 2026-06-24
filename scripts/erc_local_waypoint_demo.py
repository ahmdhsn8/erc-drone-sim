#!/usr/bin/env python3
"""
erc_local_waypoint_demo.py
--------------------------
Minimal ERC Gazebo/PX4 SITL scenario using LOCAL NED waypoints.

Mission:
  connect -> wait for local position -> arm -> takeoff to 2 m -> fly simple waypoints
  around the probes -> move above ArUco 102 landing marker -> land.

Coordinate convention:
  PX4 local NED:  North = +X, East = +Y, Down = +Z
  World/SDF positions are used directly as N/E positions.

Known ERC world targets:
  Start / ArUco 101:       N=0.0,  E=0.0
  Probe 1:                 N=1.0,  E=1.5
  Probe 2:                 N=-1.2, E=0.8
  Probe 3:                 N=0.5,  E=-2.0
  Landing ArUco 102:       N=1.5,  E=1.0

Run:
  python3 erc_local_waypoint_demo.py

Requirements:
  pip3 install mavsdk
"""

import argparse
import asyncio
import math
import sys
from dataclasses import dataclass

from mavsdk import System
from mavsdk.action import ActionError
from mavsdk.offboard import OffboardError, PositionNedYaw


@dataclass(frozen=True)
class Waypoint:
    name: str
    north_m: float
    east_m: float
    down_m: float
    yaw_deg: float = 0.0
    hold_s: float = 2.0


DEFAULT_WAYPOINTS = [
    Waypoint("takeoff_hover_center", 0.0, 0.0, -2.0, 0.0, 3.0),
    Waypoint("probe_1", 1.0, 1.5, -2.0, 35.0, 2.0),
    Waypoint("probe_2", -1.2, 0.8, -2.0, 120.0, 2.0),
    Waypoint("probe_3", 0.5, -2.0, -2.0, -70.0, 2.0),
    Waypoint("landing_marker_102_high", 1.5, 1.0, -2.0, 0.0, 3.0),
    Waypoint("landing_marker_102_low", 1.5, 1.0, -0.8, 0.0, 2.0),
]


def ned_distance(a: Waypoint, b: Waypoint) -> float:
    return math.sqrt(
        (a.north_m - b.north_m) ** 2
        + (a.east_m - b.east_m) ** 2
        + (a.down_m - b.down_m) ** 2
    )


async def wait_connected(drone: System) -> None:
    print("[MAVSDK] Waiting for drone connection", end="", flush=True)
    async for state in drone.core.connection_state():
        if state.is_connected:
            print(" ✓")
            return
        print(".", end="", flush=True)


async def wait_local_position(drone: System, timeout_s: float) -> bool:
    print(f"[MAVSDK] Waiting for local position estimate, timeout={timeout_s:.0f}s")
    start = asyncio.get_event_loop().time()
    async for health in drone.telemetry.health():
        if health.is_local_position_ok:
            print("[MAVSDK] Local position OK ✓")
            return True
        if asyncio.get_event_loop().time() - start > timeout_s:
            print("[WARN] Timed out waiting for local position.")
            return False
        await asyncio.sleep(0.5)


async def goto_ned(drone: System, wp: Waypoint, travel_speed_mps: float) -> None:
    print(
        f"[MISSION] {wp.name:24s}  "
        f"N={wp.north_m:+.2f} E={wp.east_m:+.2f} D={wp.down_m:+.2f} yaw={wp.yaw_deg:+.0f}°"
    )
    await drone.offboard.set_position_ned(
        PositionNedYaw(wp.north_m, wp.east_m, wp.down_m, wp.yaw_deg)
    )
    await asyncio.sleep(wp.hold_s)


async def main() -> int:
    parser = argparse.ArgumentParser(description="Minimal ERC local-NED waypoint scenario")
    parser.add_argument("--connection", default="udp://:14540", help="MAVSDK connection string")
    parser.add_argument("--health-timeout", type=float, default=30.0, help="Seconds to wait for local position")
    parser.add_argument("--no-health-wait", action="store_true", help="Do not wait for local position before arming")
    parser.add_argument("--speed", type=float, default=0.7, help="Approx travel speed used for timing only")
    args = parser.parse_args()

    drone = System()
    print(f"[MAVSDK] Connecting on {args.connection}")
    await drone.connect(system_address=args.connection)
    await wait_connected(drone)

    if not args.no_health_wait:
        ok = await wait_local_position(drone, args.health_timeout)
        if not ok:
            print("[ERROR] PX4 has no valid local position. Fix EKF/GPS/flow before running this mission.")
            return 2

    # Send one initial setpoint before starting Offboard mode.
    initial = PositionNedYaw(0.0, 0.0, 0.0, 0.0)
    await drone.offboard.set_position_ned(initial)

    try:
        print("[ACTION] Arming")
        await drone.action.arm()
    except ActionError as e:
        print(f"[ERROR] Arm failed: {e}")
        print("        Check QGC/PX4 health. For sim only, you may need arming checks fixed first.")
        return 3

    # PX4 requires an initial setpoint stream before Offboard starts.
    for _ in range(10):
        await drone.offboard.set_position_ned(initial)
        await asyncio.sleep(0.1)

    try:
        print("[ACTION] Starting Offboard local position control")
        await drone.offboard.start()
    except OffboardError as e:
        print(f"[ERROR] Offboard start failed: {e}")
        print("        This usually means PX4 still has no valid local position estimate.")
        try:
            await drone.action.disarm()
        except Exception:
            pass
        return 4

    previous = Waypoint("home", 0.0, 0.0, 0.0, 0.0, 0.0)
    for wp in DEFAULT_WAYPOINTS:
        # Estimate travel time so the vehicle has time to reach the waypoint.
        travel_time = max(2.0, ned_distance(previous, wp) / max(args.speed, 0.1))
        await drone.offboard.set_position_ned(
            PositionNedYaw(wp.north_m, wp.east_m, wp.down_m, wp.yaw_deg)
        )
        print(
            f"[MISSION] Moving to {wp.name:24s} "
            f"N={wp.north_m:+.2f} E={wp.east_m:+.2f} D={wp.down_m:+.2f}; "
            f"travel ~{travel_time:.1f}s"
        )
        await asyncio.sleep(travel_time)
        print(f"[MISSION] Holding {wp.name} for {wp.hold_s:.1f}s")
        await asyncio.sleep(wp.hold_s)
        previous = wp

    print("[ACTION] Landing over ArUco 102 marker at N=1.5, E=1.0")
    try:
        await drone.action.land()
    except ActionError as e:
        print(f"[WARN] land command failed while in offboard: {e}. Trying to stop offboard first.")
        try:
            await drone.offboard.stop()
        except Exception:
            pass
        await drone.action.land()

    print("[ACTION] Waiting until landed")
    async for in_air in drone.telemetry.in_air():
        if not in_air:
            break

    try:
        await drone.offboard.stop()
    except Exception:
        pass

    try:
        await drone.action.disarm()
    except Exception:
        pass

    print("[DONE] Mission finished.")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(asyncio.run(main()))
    except KeyboardInterrupt:
        print("\n[ABORTED] Ctrl+C")
        sys.exit(130)
