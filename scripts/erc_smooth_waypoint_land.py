#!/usr/bin/env python3
"""
erc_smooth_waypoint_land.py
---------------------------
Smooth local-NED ERC demo mission for PX4 Gazebo SITL.

Mission:
  connect -> wait for local position -> arm -> start offboard -> smooth takeoff
  -> smooth waypoint path -> smooth descent over ArUco 102 -> land.

This is NOT camera-based precision landing yet. It lands at the known world/SDF
ArUco 102 coordinate, with optional tuning arguments if the local NED frame is
slightly shifted.

Default known targets from the ERC cage SDF:
  Start / ArUco 101:       N=0.0,  E=0.0
  Probe 1:                 N=1.0,  E=1.5
  Probe 2:                 N=-1.2, E=0.8
  Probe 3:                 N=0.5,  E=-2.0
  Landing ArUco 102:       N=1.5,  E=1.0

Run:
  /root/erc_mavsdk_venv/bin/python /root/erc_smooth_waypoint_land.py

Useful tuning:
  --speed 0.35              slower/smoother horizontal movement
  --land-north 1.5 --land-east 1.0
  --land-yaw 0
  --final-hover-alt 0.25    descend to 25 cm before PX4 land command
"""

import argparse
import asyncio
import math
import sys
from dataclasses import dataclass
from typing import Optional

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


PROBE_PATH = [
    Waypoint("center_hover", 0.0, 0.0, -2.0, 0.0, 2.0),
    Waypoint("probe_1_pass", 1.0, 1.5, -2.0, 35.0, 2.0),
    Waypoint("probe_2_pass", -1.2, 0.8, -2.0, 120.0, 2.0),
    Waypoint("probe_3_pass", 0.5, -2.0, -2.0, -70.0, 2.0),
]


def wrap_angle_deg(angle: float) -> float:
    while angle > 180.0:
        angle -= 360.0
    while angle < -180.0:
        angle += 360.0
    return angle


def interp_yaw_deg(start: float, end: float, t: float) -> float:
    delta = wrap_angle_deg(end - start)
    return start + delta * t


def smoothstep(t: float) -> float:
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


def dist3(a: Waypoint, b: Waypoint) -> float:
    return math.sqrt(
        (a.north_m - b.north_m) ** 2
        + (a.east_m - b.east_m) ** 2
        + (a.down_m - b.down_m) ** 2
    )


def dist_xy(a: Waypoint, b: Waypoint) -> float:
    return math.hypot(a.north_m - b.north_m, a.east_m - b.east_m)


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
        await asyncio.sleep(0.25)


async def get_current_ned(drone: System, fallback: Optional[Waypoint] = None) -> Waypoint:
    try:
        async for pv in drone.telemetry.position_velocity_ned():
            return Waypoint(
                "current",
                pv.position.north_m,
                pv.position.east_m,
                pv.position.down_m,
                0.0,
                0.0,
            )
    except Exception:
        pass

    if fallback is not None:
        return fallback
    return Waypoint("current_unknown", 0.0, 0.0, 0.0, 0.0, 0.0)


async def hold_position(drone: System, wp: Waypoint, seconds: float, rate_hz: float) -> None:
    dt = 1.0 / rate_hz
    steps = max(1, int(seconds * rate_hz))
    for _ in range(steps):
        await drone.offboard.set_position_ned(
            PositionNedYaw(wp.north_m, wp.east_m, wp.down_m, wp.yaw_deg)
        )
        await asyncio.sleep(dt)


async def move_smooth(
    drone: System,
    start: Waypoint,
    target: Waypoint,
    speed_mps: float,
    vertical_speed_mps: float,
    rate_hz: float,
    min_time_s: float = 3.0,
) -> Waypoint:
    distance_xy = dist_xy(start, target)
    distance_z = abs(target.down_m - start.down_m)
    t_xy = distance_xy / max(speed_mps, 0.05)
    t_z = distance_z / max(vertical_speed_mps, 0.05)
    duration = max(min_time_s, t_xy, t_z)

    print(
        f"[MISSION] Smooth move -> {target.name:24s} "
        f"N={target.north_m:+.2f} E={target.east_m:+.2f} D={target.down_m:+.2f} "
        f"yaw={target.yaw_deg:+.0f}° duration={duration:.1f}s"
    )

    dt = 1.0 / rate_hz
    steps = max(2, int(duration * rate_hz))
    for i in range(steps + 1):
        u = smoothstep(i / steps)
        n = start.north_m + (target.north_m - start.north_m) * u
        e = start.east_m + (target.east_m - start.east_m) * u
        d = start.down_m + (target.down_m - start.down_m) * u
        y = interp_yaw_deg(start.yaw_deg, target.yaw_deg, u)
        await drone.offboard.set_position_ned(PositionNedYaw(n, e, d, y))
        await asyncio.sleep(dt)

    await hold_position(drone, target, target.hold_s, rate_hz)
    return target


async def main() -> int:
    parser = argparse.ArgumentParser(description="Smooth ERC local-NED waypoint + landing demo")
    parser.add_argument("--connection", default="udp://:14540", help="MAVSDK connection string")
    parser.add_argument("--health-timeout", type=float, default=45.0, help="Seconds to wait for local position")
    parser.add_argument("--no-health-wait", action="store_true", help="Skip MAVSDK local-position health wait")
    parser.add_argument("--speed", type=float, default=0.35, help="Horizontal speed for smooth moves, m/s")
    parser.add_argument("--vertical-speed", type=float, default=0.22, help="Vertical speed for climb/descent, m/s")
    parser.add_argument("--rate", type=float, default=12.0, help="Offboard setpoint rate, Hz")
    parser.add_argument("--alt", type=float, default=2.0, help="Cruise altitude above ground, metres")
    parser.add_argument("--land-north", type=float, default=1.5, help="Landing ArUco 102 local north coordinate")
    parser.add_argument("--land-east", type=float, default=1.0, help="Landing ArUco 102 local east coordinate")
    parser.add_argument("--land-yaw", type=float, default=0.0, help="Yaw while landing")
    parser.add_argument("--final-hover-alt", type=float, default=0.25, help="Height above ground before land command")
    parser.add_argument("--no-action-land", action="store_true", help="Do not call PX4 land; descend low and disarm instead")
    args = parser.parse_args()

    cruise_down = -abs(args.alt)
    final_down = -abs(args.final_hover_alt)

    drone = System()
    print(f"[MAVSDK] Connecting on {args.connection}")
    await drone.connect(system_address=args.connection)
    await wait_connected(drone)

    if not args.no_health_wait:
        ok = await wait_local_position(drone, args.health_timeout)
        if not ok:
            print("[ERROR] PX4 has no valid local position. Fix EKF/GPS/flow first, or use --no-health-wait only for forced SITL tests.")
            return 2

    initial = Waypoint("initial", 0.0, 0.0, 0.0, 0.0, 0.0)
    await drone.offboard.set_position_ned(PositionNedYaw(0.0, 0.0, 0.0, 0.0))

    try:
        print("[ACTION] Arming")
        await drone.action.arm()
    except ActionError as e:
        print(f"[ERROR] Arm failed: {e}")
        return 3

    for _ in range(15):
        await drone.offboard.set_position_ned(PositionNedYaw(0.0, 0.0, 0.0, 0.0))
        await asyncio.sleep(0.1)

    try:
        print("[ACTION] Starting Offboard")
        await drone.offboard.start()
    except OffboardError as e:
        print(f"[ERROR] Offboard start failed: {e}")
        try:
            await drone.action.disarm()
        except Exception:
            pass
        return 4

    current = await get_current_ned(drone, initial)
    current = Waypoint("current_start", current.north_m, current.east_m, current.down_m, 0.0, 0.0)

    # Smooth vertical takeoff first, then horizontal movement.
    takeoff_wp = Waypoint("smooth_takeoff_center", 0.0, 0.0, cruise_down, 0.0, 3.0)
    current = await move_smooth(drone, current, takeoff_wp, args.speed, args.vertical_speed, args.rate, min_time_s=5.0)

    for wp in PROBE_PATH[1:]:
        wp2 = Waypoint(wp.name, wp.north_m, wp.east_m, cruise_down, wp.yaw_deg, wp.hold_s)
        current = await move_smooth(drone, current, wp2, args.speed, args.vertical_speed, args.rate, min_time_s=5.0)

    # Approach landing marker slowly at cruise altitude.
    land_high = Waypoint("aruco_102_overhead_high", args.land_north, args.land_east, cruise_down, args.land_yaw, 4.0)
    current = await move_smooth(drone, current, land_high, args.speed * 0.75, args.vertical_speed, args.rate, min_time_s=6.0)

    # Controlled vertical descent over marker in steps. This reduces lateral drift before final land.
    for idx, alt in enumerate([1.4, 1.0, 0.65, 0.40, args.final_hover_alt]):
        step = Waypoint(f"precision_descent_{idx}_{alt:.2f}m", args.land_north, args.land_east, -abs(alt), args.land_yaw, 2.5)
        current = await move_smooth(drone, current, step, args.speed * 0.35, args.vertical_speed * 0.75, args.rate, min_time_s=4.0)

    print(f"[MISSION] Final hold over ArUco 102 at N={args.land_north:.2f}, E={args.land_east:.2f}")
    await hold_position(drone, current, 4.0, args.rate)

    if args.no_action_land:
        print("[ACTION] no-action-land enabled: stopping offboard and disarming after low hover")
        try:
            await drone.offboard.stop()
        except Exception:
            pass
        await asyncio.sleep(0.5)
        try:
            await drone.action.disarm()
        except Exception:
            pass
        print("[DONE] Low-hover/disarm sequence finished.")
        return 0

    print("[ACTION] PX4 land command from low hover over marker")
    try:
        # Stop Offboard only after the vehicle is already low and centered.
        try:
            await drone.offboard.stop()
        except Exception:
            pass
        await asyncio.sleep(0.5)
        await drone.action.land()
    except ActionError as e:
        print(f"[WARN] land command failed: {e}; holding low and disarming for SITL documentation.")
        try:
            await drone.action.disarm()
        except Exception:
            pass
        return 5

    print("[ACTION] Waiting until landed")
    async for in_air in drone.telemetry.in_air():
        if not in_air:
            break

    try:
        await drone.action.disarm()
    except Exception:
        pass

    print("[DONE] Smooth mission finished.")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(asyncio.run(main()))
    except KeyboardInterrupt:
        print("\n[ABORTED] Ctrl+C")
        sys.exit(130)
