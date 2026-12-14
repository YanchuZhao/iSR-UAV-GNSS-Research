
import asyncio
import math
import csv
import time

from datetime import datetime
from pathlib import Path

from mavsdk import System
from mavsdk.offboard import PositionNedYaw


# ==========================================
# 1. Experiment Configuration
# ==========================================

TAKEOFF_ALTITUDE = 5.0
POSITION_TOLERANCE = 0.5
WAYPOINT_TIMEOUT = 60
HOVER_TIME = 2
LOG_INTERVAL = 0.2

WAYPOINTS = [
    (20.0, 0.0, -5.0),
    (20.0, 20.0, -5.0),
    (0.0, 20.0, -5.0),
    (0.0, 0.0, -5.0)
]

DATA_DIR = Path(__file__).resolve().parent / "data"
DATA_DIR.mkdir(exist_ok=True)

CSV_FILE = DATA_DIR / (
    f"baseline_{datetime.now():%Y%m%d_%H%M%S}.csv"
)


# ==========================================
# 2. Shared Experiment State
# ==========================================

state = {
    "phase": "GROUND",
    "waypoint_id": 0,
    "target": None,
    "segment_start": None,
    "flight_mode": "UNKNOWN",
    "latest_data": None
}


# ==========================================
# 3. Cross-track Error
# ==========================================

def cross_track_error(position, start, end):

    if start is None or end is None:
        return None

    pn, pe = position[:2]
    an, ae = start[:2]
    bn, be = end[:2]

    vn = bn - an
    ve = be - ae

    length_squared = vn ** 2 + ve ** 2

    if length_squared == 0:
        return math.hypot(pn - an, pe - ae)

    t = (
        (pn - an) * vn
        + (pe - ae) * ve
    ) / length_squared

    t = max(0.0, min(1.0, t))

    nearest_n = an + t * vn
    nearest_e = ae + t * ve

    return math.hypot(
        pn - nearest_n,
        pe - nearest_e
    )


# ==========================================
# 4. Telemetry Collection
# ==========================================

async def collect_telemetry(drone):

    async for data in drone.telemetry.position_velocity_ned():

        state["latest_data"] = (
            time.monotonic(),
            data
        )


async def collect_flight_mode(drone):

    async for mode in drone.telemetry.flight_mode():
        state["flight_mode"] = str(mode)


# ==========================================
# 5. CSV Data Logging
# ==========================================

async def log_trajectory():

    start_time = time.monotonic()
    last_sample = None

    with open(CSV_FILE, "w", newline="") as file:

        writer = csv.writer(file)

        writer.writerow([
            "timestamp_s",
            "phase",
            "waypoint_id",
            "north_m",
            "east_m",
            "down_m",
            "velocity_north_m_s",
            "velocity_east_m_s",
            "velocity_down_m_s",
            "speed_m_s",
            "target_north_m",
            "target_east_m",
            "target_down_m",
            "segment_start_north_m",
            "segment_start_east_m",
            "segment_start_down_m",
            "cross_track_error_m",
            "flight_mode"
        ])

        print(f"Logging data to: {CSV_FILE}")

        while True:

            sample = state["latest_data"]

            if sample is not None:

                sample_time, data = sample

                if sample_time != last_sample:

                    last_sample = sample_time

                    p = data.position
                    v = data.velocity

                    position = (
                        p.north_m,
                        p.east_m,
                        p.down_m
                    )

                    speed = math.sqrt(
                        v.north_m_s ** 2
                        + v.east_m_s ** 2
                        + v.down_m_s ** 2
                    )

                    target = state["target"]
                    segment_start = state["segment_start"]

                    error = cross_track_error(
                        position,
                        segment_start,
                        target
                    )

                    writer.writerow([
                        round(sample_time - start_time, 3),
                        state["phase"],
                        state["waypoint_id"],
                        *position,
                        v.north_m_s,
                        v.east_m_s,
                        v.down_m_s,
                        speed,
                        *(target or (None, None, None)),
                        *(segment_start or (None, None, None)),
                        error,
                        state["flight_mode"]
                    ])

                    file.flush()

            await asyncio.sleep(LOG_INTERVAL)


# ==========================================
# 6. Waypoint Arrival Detection
# ==========================================

async def wait_for_waypoint(target):

    async with asyncio.timeout(WAYPOINT_TIMEOUT):

        while True:

            sample = state["latest_data"]

            if sample is not None:

                sample_time, data = sample

                if time.monotonic() - sample_time > 2:
                    raise RuntimeError("Telemetry is stale")

                p = data.position

                distance = math.sqrt(
                    (p.north_m - target[0]) ** 2
                    + (p.east_m - target[1]) ** 2
                    + (p.down_m - target[2]) ** 2
                )

                print(
                    f"N={p.north_m:6.2f} | "
                    f"E={p.east_m:6.2f} | "
                    f"D={p.down_m:6.2f} | "
                    f"Distance={distance:.2f} m"
                )

                if distance <= POSITION_TOLERANCE:
                    return

            await asyncio.sleep(LOG_INTERVAL)


# ==========================================
# 7. Main Flight Mission
# ==========================================

async def run():

    drone = System()

    offboard_started = False
    armed = False
    completed = 0

    print("Connecting to drone...")

    await drone.connect(
        system_address="udpin://0.0.0.0:14540"
    )

    async with asyncio.timeout(30):

        async for connection in drone.core.connection_state():

            if connection.is_connected:
                print("Drone connected!")
                break

    print("Checking system health...")

    async with asyncio.timeout(60):

        async for health in drone.telemetry.health():

            if (
                health.is_local_position_ok
                and health.is_global_position_ok
                and health.is_home_position_ok
                and health.is_armable
            ):
                print("Drone is ready!")
                break

    # Start background tasks
    telemetry_task = asyncio.create_task(
        collect_telemetry(drone)
    )

    mode_task = asyncio.create_task(
        collect_flight_mode(drone)
    )

    logging_task = asyncio.create_task(
        log_trajectory()
    )

    tasks = [
        telemetry_task,
        mode_task,
        logging_task
    ]

    try:

        await asyncio.sleep(2)

        # Takeoff
        state["phase"] = "TAKEOFF"

        await drone.action.set_takeoff_altitude(
            TAKEOFF_ALTITUDE
        )

        await drone.action.arm()
        armed = True

        print("Taking off...")
        await drone.action.takeoff()

        async with asyncio.timeout(40):

            async for position in drone.telemetry.position():

                altitude = position.relative_altitude_m

                print(f"Altitude: {altitude:.2f} m")

                if altitude >= TAKEOFF_ALTITUDE - 0.2:
                    break

        await asyncio.sleep(2)

        # Read current position
        async with asyncio.timeout(5):

            while state["latest_data"] is None:
                await asyncio.sleep(0.1)

        sample_time, data = state["latest_data"]

        if time.monotonic() - sample_time > 2:
            raise RuntimeError("Telemetry is stale")

        p = data.position

        initial_position = (
            p.north_m,
            p.east_m,
            p.down_m
        )

        print(f"Initial position: {initial_position}")

        # Initialize Offboard
        state["phase"] = "HOVER"

        await drone.offboard.set_position_ned(
            PositionNedYaw(*initial_position, 0.0)
        )

        await asyncio.sleep(2)

        await drone.offboard.start()
        offboard_started = True

        print("Offboard mode started!")

        # Execute waypoint mission
        print("\n===== MISSION STARTED =====")

        previous_waypoint = initial_position

        for index, waypoint in enumerate(
            WAYPOINTS, start=1
        ):

            state["phase"] = "MISSION"
            state["waypoint_id"] = index
            state["target"] = waypoint
            state["segment_start"] = previous_waypoint

            print(f"\nFlying to WP{index}: {waypoint}")

            await drone.offboard.set_position_ned(
                PositionNedYaw(*waypoint, 0.0)
            )

            await wait_for_waypoint(waypoint)

            completed += 1

            print(f"WP{index} reached!")
            print(f"Progress: {completed}/{len(WAYPOINTS)}")

            await asyncio.sleep(HOVER_TIME)

            previous_waypoint = waypoint

        print("\nAll waypoints reached!")

    finally:

        state["phase"] = "LANDING"
        state["target"] = None
        state["segment_start"] = None

        try:

            try:
                if offboard_started:
                    await drone.offboard.stop()
            finally:
                if armed:
                    print("Landing...")
                    await drone.action.land()

            if armed:

                async with asyncio.timeout(60):

                    async for in_air in drone.telemetry.in_air():

                        if not in_air:
                            print("Drone landed!")
                            break

            state["phase"] = "GROUND"

            await asyncio.sleep(2)

        finally:

            for task in tasks:
                task.cancel()

            await asyncio.gather(
                *tasks,
                return_exceptions=True
            )

            print("\n===== EXPERIMENT SUMMARY =====")

            print(
                f"Waypoints completed: "
                f"{completed}/{len(WAYPOINTS)}"
            )

            print(
                f"Completion rate: "
                f"{completed / len(WAYPOINTS) * 100:.1f}%"
            )

            print(f"Data saved to: {CSV_FILE}")


if __name__ == "__main__":
    asyncio.run(run())
