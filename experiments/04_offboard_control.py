
import asyncio
import math
from mavsdk import System
from mavsdk.offboard import PositionNedYaw


async def wait_for_position(drone, north, east, down):
    """Wait until the drone reaches the target position."""

    async with asyncio.timeout(40):
        async for data in drone.telemetry.position_velocity_ned():

            p = data.position

            distance = math.sqrt(
                (p.north_m - north) ** 2
                + (p.east_m - east) ** 2
                + (p.down_m - down) ** 2
            )

            print(
                f"N: {p.north_m:.2f}, "
                f"E: {p.east_m:.2f}, "
                f"D: {p.down_m:.2f}, "
                f"Error: {distance:.2f} m"
            )

            if distance < 0.5:
                print("Target position reached!")
                return


async def run():

    drone = System()
    offboard_started = False

    # 1. Connect
    print("Connecting to drone...")
    await drone.connect(
        system_address="udpin://0.0.0.0:14540"
    )

    async for state in drone.core.connection_state():
        if state.is_connected:
            print("Drone connected!")
            break

    # 2. Health check
    print("Checking system health...")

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
    await drone.action.set_takeoff_altitude(5.0)
    await drone.action.arm()

    try:
        print("Taking off...")
        await drone.action.takeoff()

        await wait_for_position(drone, 0, 0, -5)

        # 4. Initial Offboard setpoint
        print("Preparing Offboard mode...")

        await drone.offboard.set_position_ned(
            PositionNedYaw(0.0, 0.0, -5.0, 0.0)
        )

        await asyncio.sleep(2)

        # 5. Start Offboard mode
        await drone.offboard.start()
        offboard_started = True

        print("Offboard mode started!")

        # 6. Fly north by 10 metres
        print("Flying north...")

        await drone.offboard.set_position_ned(
            PositionNedYaw(10.0, 0.0, -5.0, 0.0)
        )

        await wait_for_position(drone, 10, 0, -5)

        print("Hovering...")
        await asyncio.sleep(3)

        # 7. Return to origin
        print("Returning to origin...")

        await drone.offboard.set_position_ned(
            PositionNedYaw(0.0, 0.0, -5.0, 0.0)
        )

        await wait_for_position(drone, 0, 0, -5)

    finally:
        # 8. Stop Offboard and land
        try:
            if offboard_started:
                print("Stopping Offboard mode...")
                await drone.offboard.stop()
        finally:
            print("Landing...")
            await drone.action.land()

    # 9. Confirm landing
    async with asyncio.timeout(60):
        async for in_air in drone.telemetry.in_air():
            if not in_air:
                print("Drone landed successfully!")
                break

    print("Offboard experiment completed!")


if __name__ == "__main__":
    asyncio.run(run())
