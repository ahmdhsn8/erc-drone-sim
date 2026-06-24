#!/usr/bin/env python3
"""
erc_search_path_no_probe_hover_fast_land.py
----------------------------------
Smooth local-NED ERC documentation mission for PX4 + Gazebo.

Purpose:
  Show a search/inspection mission WITHOUT hovering directly over probe coordinates.

Mission:
  connect -> wait local position -> arm -> offboard -> smooth takeoff at center
  -> center yaw scan
  -> smooth pass NEAR probes using offset observation points, without long holds
  -> move to ArUco 102 landing marker coordinate
  -> hold/settle over marker
  -> slow stepped descent
  -> optional PX4 land or low-hover disarm.

Known SDF coordinates:
  Start / ArUco 101:       N=0.0,  E=0.0
  Probe 1:                 N=1.0,  E=1.5
  Probe 2:                 N=-1.2, E=0.8
  Probe 3:                 N=0.5,  E=-2.0
  Landing ArUco 102:       N=1.5,  E=1.0

Default search path points are intentionally offset from the probes:
  Near Probe 1: N=0.45,  E=1.05   (~0.71 m from probe)
  Near Probe 2: N=-0.65, E=0.35   (~0.71 m from probe)
  Near Probe 3: N=0.15,  E=-1.35  (~0.74 m from probe)

Run:
  /root/erc_mavsdk_venv/bin/python /root/erc_search_path_no_probe_hover_fast_land.py

Smooth faster landing run:
  /root/erc_mavsdk_venv/bin/python /root/erc_search_path_no_probe_hover_fast_land.py \
    --speed 0.22 --vertical-speed 0.18 --search-hold 0 --pre-land-hold 7 \
    --descent-hold 2.5 --final-hover-alt 0.12
"""

import argparse
import asyncio
import math
import sys
from dataclasses import dataclass
from typing import Optional, Tuple, List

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
    hold_s: float = 0.0


# These are NOT the real probe coordinates. They are deliberately offset search-pass points.
SEARCH_PASS_POINTS = [
    Waypoint("center_pre_scan",       0.00,  0.00, -2.0,   0.0, 0.0),
    Waypoint("near_probe_1_offset",   0.45,  1.05, -2.0,  45.0, 0.0),
    Waypoint("between_probe_1_2",    -0.10,  0.75, -2.0,  95.0, 0.0),
    Waypoint("near_probe_2_offset",  -0.65,  0.35, -2.0, 130.0, 0.0),
    Waypoint("center_cross",         -0.10, -0.35, -2.0, 180.0, 0.0),
    Waypoint("near_probe_3_offset",   0.15, -1.35, -2.0, -75.0, 0.0),
    Waypoint("exit_search_path",      0.85, -0.35, -2.0,   0.0, 0.0),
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
    return fallback if fallback is not None else Waypoint("current_unknown", 0.0, 0.0, 0.0, 0.0, 0.0)


async def get_current_error(drone: System, target: Waypoint) -> Tuple[float, float, float, float]:
    async for pv in drone.telemetry.position_velocity_ned():
        dn = pv.position.north_m - target.north_m
        de = pv.position.east_m - target.east_m
        dd = pv.position.down_m - target.down_m
        return dn, de, dd, math.hypot(dn, de)
    return 999.0, 999.0, 999.0, 999.0


async def hold_position(drone: System, wp: Waypoint, seconds: float, rate_hz: float) -> None:
    if seconds <= 0:
        return
    dt = 1.0 / rate_hz
    steps = max(1, int(seconds * rate_hz))
    for _ in range(steps):
        await drone.offboard.set_position_ned(PositionNedYaw(wp.north_m, wp.east_m, wp.down_m, wp.yaw_deg))
        await asyncio.sleep(dt)


async def yaw_scan_at_position(
    drone: System,
    position: Waypoint,
    headings: List[float],
    hold_each_s: float,
    rate_hz: float,
) -> Waypoint:
    print(f"[SCAN] Center yaw scan at N={position.north_m:.2f}, E={position.east_m:.2f}")
    current = position
    for hdg in headings:
        target = Waypoint(f"scan_yaw_{hdg:.0f}", position.north_m, position.east_m, position.down_m, hdg, hold_each_s)
        print(f"[SCAN] yaw {hdg:+.0f}°")
        # yaw-only interpolation for smooth camera movement
        steps = max(2, int(2.0 * rate_hz))
        for i in range(steps + 1):
            u = smoothstep(i / steps)
            y = interp_yaw_deg(current.yaw_deg, target.yaw_deg, u)
            await drone.offboard.set_position_ned(PositionNedYaw(target.north_m, target.east_m, target.down_m, y))
            await asyncio.sleep(1.0 / rate_hz)
        await hold_position(drone, target, hold_each_s, rate_hz)
        current = target
    return current


async def hold_until_settled(
    drone: System,
    target: Waypoint,
    rate_hz: float,
    min_hold_s: float,
    timeout_s: float,
    xy_tolerance_m: float,
    z_tolerance_m: float,
) -> None:
    print(
        f"[HOLD] Settling over {target.name}: min={min_hold_s:.1f}s, "
        f"timeout={timeout_s:.1f}s, xy_tol={xy_tolerance_m:.2f}m"
    )
    loop = asyncio.get_event_loop()
    start = loop.time()
    last_print = start
    dt = 1.0 / rate_hz

    while True:
        await drone.offboard.set_position_ned(PositionNedYaw(target.north_m, target.east_m, target.down_m, target.yaw_deg))
        now = loop.time()
        dn, de, dd, exy = await get_current_error(drone, target)
        elapsed = now - start

        if now - last_print > 1.0:
            print(f"[HOLD] t={elapsed:4.1f}s  err N={dn:+.2f} E={de:+.2f} Z={dd:+.2f}  XY={exy:.2f}m")
            last_print = now

        inside = exy <= xy_tolerance_m and abs(dd) <= z_tolerance_m
        if elapsed >= min_hold_s and inside:
            print(f"[HOLD] Settled ✓ XY error={exy:.2f}m")
            return

        if elapsed >= timeout_s:
            print(f"[HOLD] Timeout, continuing. Last XY error={exy:.2f}m")
            return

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
    parser = argparse.ArgumentParser(description="Smooth ERC search path that avoids hovering at probe coordinates")
    parser.add_argument("--connection", default="udp://:14540", help="MAVSDK connection string")
    parser.add_argument("--health-timeout", type=float, default=45.0, help="Seconds to wait for local position")
    parser.add_argument("--no-health-wait", action="store_true", help="Skip MAVSDK local-position health wait")
    parser.add_argument("--speed", type=float, default=0.22, help="Horizontal speed for smooth moves, m/s")
    parser.add_argument("--vertical-speed", type=float, default=0.18, help="Vertical speed for climb/descent, m/s")
    parser.add_argument("--rate", type=float, default=20.0, help="Offboard setpoint rate, Hz")
    parser.add_argument("--alt", type=float, default=2.0, help="Cruise altitude above ground, metres")
    parser.add_argument("--center-hold", type=float, default=4.0, help="General center hover after takeoff")
    parser.add_argument("--scan-hold", type=float, default=1.5, help="Hold at each center yaw scan heading")
    parser.add_argument("--search-hold", type=float, default=0.0, help="Hold at offset observation points; keep 0 to avoid probe-hover appearance")
    parser.add_argument("--land-north", type=float, default=1.5, help="Landing ArUco 102 local north coordinate")
    parser.add_argument("--land-east", type=float, default=1.0, help="Landing ArUco 102 local east coordinate")
    parser.add_argument("--land-yaw", type=float, default=0.0, help="Yaw while landing")
    parser.add_argument("--pre-land-hold", type=float, default=7.0, help="Minimum hold over marker before descent")
    parser.add_argument("--descent-hold", type=float, default=2.5, help="Minimum hold at each descent step")
    parser.add_argument("--settle-timeout", type=float, default=9.0, help="Max time waiting for position to settle at each hold")
    parser.add_argument("--xy-tolerance", type=float, default=0.16, help="XY error tolerance for settle hold")
    parser.add_argument("--z-tolerance", type=float, default=0.12, help="Z/down error tolerance for settle hold")
    parser.add_argument("--final-hover-alt", type=float, default=0.12, help="Height above ground before land/disarm")
    parser.add_argument("--land-correction-north", type=float, default=0.0, help="Correction added to landing north coordinate if NED/world frame is offset")
    parser.add_argument("--land-correction-east", type=float, default=0.0, help="Correction added to landing east coordinate if NED/world frame is offset")
    parser.add_argument("--use-action-land", action="store_true", help="Use PX4 land() after low hover. Default is low-hover disarm to avoid sideways drift.")
    args = parser.parse_args()

    cruise_down = -abs(args.alt)
    final_down = -abs(args.final_hover_alt)

    # PX4 local NED origin can be slightly shifted relative to the SDF/world coordinates.
    # These corrected coordinates are the actual setpoints used for landing.
    land_north = args.land_north + args.land_correction_north
    land_east = args.land_east + args.land_correction_east
    print(f"[CONFIG] Landing target setpoint: N={land_north:.2f}, E={land_east:.2f} "
          f"(base {args.land_north:.2f},{args.land_east:.2f} + correction "
          f"{args.land_correction_north:+.2f},{args.land_correction_east:+.2f})")

    # Apply requested observation hold to all search points except center_pre_scan.
    search_path = []
    for wp in SEARCH_PASS_POINTS:
        hold = args.center_hold if wp.name == "center_pre_scan" else args.search_hold
        search_path.append(Waypoint(wp.name, wp.north_m, wp.east_m, cruise_down, wp.yaw_deg, hold))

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

    # Required setpoint stream before starting offboard.
    for _ in range(25):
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

    # Smooth vertical takeoff at center only.
    center = Waypoint("center_takeoff_hover", 0.0, 0.0, cruise_down, 0.0, args.center_hold)
    current = await move_smooth(drone, current, center, args.speed, args.vertical_speed, args.rate, min_time_s=8.0)

    # General yaw scan at the center/search location, not above any probe.
    current = await yaw_scan_at_position(
        drone,
        current,
        headings=[0.0, 60.0, 120.0, 180.0, -120.0, -60.0, 0.0],
        hold_each_s=args.scan_hold,
        rate_hz=args.rate,
    )

    # Smooth continuous search path near probes, but not on top of them.
    print("[MISSION] Starting offset search path. No probe-coordinate hover points are used.")
    for wp in search_path[1:]:
        current = await move_smooth(drone, current, wp, args.speed, args.vertical_speed, args.rate, min_time_s=6.0)

    # Approach landing marker slowly at cruise altitude.
    land_high = Waypoint("aruco_102_overhead_high", land_north, land_east, cruise_down, args.land_yaw, 0.0)
    current = await move_smooth(drone, current, land_high, args.speed * 0.55, args.vertical_speed, args.rate, min_time_s=9.0)

    # Strong settle hold before starting descent.
    await hold_until_settled(
        drone,
        land_high,
        args.rate,
        min_hold_s=args.pre_land_hold,
        timeout_s=max(args.settle_timeout, args.pre_land_hold),
        xy_tolerance_m=args.xy_tolerance,
        z_tolerance_m=args.z_tolerance,
    )

    # Controlled vertical descent over marker in small steps. Each step holds before continuing.
    descent_alts = [1.5, 1.0, 0.65, 0.40, 0.24, args.final_hover_alt]
    descent_alts = [a for i, a in enumerate(descent_alts) if a < args.alt and (i == 0 or abs(a - descent_alts[i-1]) > 1e-6)]

    for idx, alt in enumerate(descent_alts):
        step = Waypoint(f"settled_descent_{idx}_{alt:.2f}m", land_north, land_east, -abs(alt), args.land_yaw, 0.0)
        current = await move_smooth(
            drone,
            current,
            step,
            speed_mps=args.speed * 0.15,
            vertical_speed_mps=args.vertical_speed,
            rate_hz=args.rate,
            min_time_s=5.0,
        )
        await hold_until_settled(
            drone,
            step,
            args.rate,
            min_hold_s=args.descent_hold,
            timeout_s=max(args.settle_timeout, args.descent_hold),
            xy_tolerance_m=args.xy_tolerance,
            z_tolerance_m=args.z_tolerance,
        )

    print(f"[MISSION] Final low hold over ArUco 102 setpoint N={land_north:.2f}, E={land_east:.2f}, alt={args.final_hover_alt:.2f}m")
    await hold_position(drone, current, max(2.0, args.descent_hold), args.rate)
    dn, de, dd, exy = await get_current_error(drone, current)
    print(f"[LAND_CHECK] Final setpoint error before disarm/land: N={dn:+.2f} E={de:+.2f} Z={dd:+.2f} XY={exy:.2f}m")

    if not args.use_action_land:
        print("[ACTION] Default landing mode: low hover then disarm, avoiding PX4 land() sideways drift")
        try:
            await drone.offboard.stop()
        except Exception:
            pass
        await asyncio.sleep(0.5)
        try:
            await drone.action.disarm()
        except Exception:
            pass
        print("[DONE] Search path + low-hover/disarm landing sequence finished.")
        return 0

    print("[ACTION] PX4 land command from settled low hover")
    try:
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

    print("[DONE] Search path + landing mission finished.")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(asyncio.run(main()))
    except KeyboardInterrupt:
        print("\n[ABORTED] Ctrl+C")
        sys.exit(130)
