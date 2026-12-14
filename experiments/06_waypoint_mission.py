
import asyncio
import math
from mavsdk import System
from mavsdk.offboard import PositionNedYaw


# ==============================
# Experiment configuration
# ==============================

TAKEOFF_ALTITUDE = 5.0
POSITION_TOLERANCE = 0.5
WAYPOINT_TIMEOUT = 60
HOVER_TIME = 2

WAYPOINTS = [
    (20.0, 0.0, -5.0),
    (20.0, 20.0, -5.0),
    (0.0, 20.0, -5.0),
    (0.0, 0.0, -5.0)
]


async def wait_for_waypoint(drone, target):
    """Wait until the drone reaches a waypoint."""

    north, east, down = target

    async with asyncio.timeout(WAYPOINT_TIMEOUT):

        async for data in drone.telemetry.position_velocity_ned():

            p = data.position

            distance = math.sqrt(
                (p.north_m - north) ** 2
                + (p.east_m - east) ** 2
                + (p.down_m - down) ** 2
            )

            print(
                f"N={p.north_m:6.2f} | "
                f"E={p.east_m:6.2f} | "
                f"D={p.down_m:6.2f} | "
                f"Distance={distance:.2f} m"
            )

            if distance <= POSITION_TOLERANCE:
                return


async def run():

    drone = System()
    offboard_started = False
    completed_waypoints = 0

    # 1. Connect to PX4
    print("Connecting to drone...")

    await drone.connect(
        system_address="udpin://0.0.0.0:14540"
    )

    async with asyncio.timeout(30):
        async for state in drone.core.connection_state():
            if state.is_connected:
                print("Drone connected!")
                break

    # 2. Check system health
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

    # 3. Arm and takeoff
    await drone.action.set_takeoff_altitude(
        TAKEOFF_ALTITUDE
    )

    print("Arming drone...")
    await drone.action.arm()


    try:

        print("Taking off...")
        await drone.action.takeoff()

        # Wait for takeoff altitude
        async with asyncio.timeout(40):
            async for position in drone.telemetry.position():

                altitude = position.relative_altitude_m
                print(f"Altitude: {altitude:.2f} m")

                if altitude >= TAKEOFF_ALTITUDE - 0.2:
                    print("Target altitude reached!")
                    break

        await asyncio.sleep(2)

        print("Takeoff completed!")

        # 4. Initialize Offboard mode
        async with asyncio.timeout(5):
            async for data in drone.telemetry.position_velocity_ned():
                p = data.position
                break

        print(
            f"Initial position: "
            f"N={p.north_m:.2f}, "
            f"E={p.east_m:.2f}, "
            f"D={p.down_m:.2f}"
        )

        await drone.offboard.set_position_ned(
            PositionNedYaw(
                p.north_m,
                p.east_m,
                p.down_m,
                0.0
            )
        )

        await asyncio.sleep(2)

        await drone.offboard.start()
        offboard_started = True

        print("Offboard mode started!")

        # 5. Execute waypoint mission
        print("\n===== MISSION STARTED =====")

        for index, waypoint in enumerate(
            WAYPOINTS, start=1
        ):

            north, east, down = waypoint

            print(
                f"\nFlying to WP{index}: "
                f"({north}, {east}, {down})"
            )

            await drone.offboard.set_position_ned(
                PositionNedYaw(
                    north, east, down, 0.0
                )
            )

            await wait_for_waypoint(drone, waypoint)

            completed_waypoints += 1

            print(f"WP{index} reached!")

            print(
                f"Mission progress: "
                f"{completed_waypoints}/{len(WAYPOINTS)}"
            )

            await asyncio.sleep(HOVER_TIME)

        print("\nAll waypoints reached!")

    finally:

        # 6. Stop Offboard and land
        try:
            if offboard_started:
                print("Stopping Offboard mode...")
                await drone.offboard.stop()
        finally:
            print("Landing...")
            await drone.action.land()

    # 7. Confirm landing
    async with asyncio.timeout(60):
        async for in_air in drone.telemetry.in_air():
            if not in_air:
                print("Drone landed successfully!")
                break

    # 8. Mission summary
    print("\n===== MISSION SUMMARY =====")

    print(f"Total waypoints: {len(WAYPOINTS)}")
    print(f"Completed waypoints: {completed_waypoints}")

    completion_rate = (
        completed_waypoints / len(WAYPOINTS) * 100
    )

    print(f"Completion rate: {completion_rate:.1f}%")

    print("Mission completed!")


if __name__ == "__main__":
    asyncio.run(run())
