
import asyncio
from mavsdk import System
from mavsdk.offboard import VelocityNedYaw


async def fly_velocity(drone, north, east, down, duration):
    """Send a velocity command for a specified duration."""

    print(
        f"\nVelocity command: "
        f"N={north}, E={east}, D={down} m/s"
    )

    # Update velocity command at 5 Hz
    for _ in range(int(duration * 5)):

        await drone.offboard.set_velocity_ned(
            VelocityNedYaw(
                north,
                east,
                down,
                0.0
            )
        )

        await asyncio.sleep(0.2)


async def print_position(drone):
    """Read current local position."""

    async with asyncio.timeout(5):
        async for data in drone.telemetry.position_velocity_ned():

            p = data.position

            print(
                f"Current position: "
                f"N={p.north_m:.2f}, "
                f"E={p.east_m:.2f}, "
                f"D={p.down_m:.2f}"
            )

            break


async def run():

    drone = System()
    offboard_started = False

    # 1. Connect
    print("Connecting to drone...")

    await drone.connect(
        system_address="udpin://0.0.0.0:14540"
    )

    async with asyncio.timeout(30):
        async for state in drone.core.connection_state():
            if state.is_connected:
                print("Drone connected!")
                break

    # 2. Health check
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
    await drone.action.set_takeoff_altitude(5.0)
    await drone.action.arm()

    try:
        print("Taking off...")
        await drone.action.takeoff()

        async with asyncio.timeout(30):
            async for position in drone.telemetry.position():
                if position.relative_altitude_m >= 4.8:
                    print("Target altitude reached!")
                    break

        await asyncio.sleep(2)

        # 4. Initial velocity setpoint
        await drone.offboard.set_velocity_ned(
            VelocityNedYaw(0.0, 0.0, 0.0, 0.0)
        )

        await asyncio.sleep(2)

        # 5. Start Offboard mode
        await drone.offboard.start()
        offboard_started = True

        print("Offboard mode started!")

        await print_position(drone)

        # 6. Fly north
        print("\nFlying NORTH...")
        await fly_velocity(drone, 2.0, 0.0, 0.0, 5)
        await fly_velocity(drone, 0.0, 0.0, 0.0, 2)
        await print_position(drone)

        # 7. Fly east
        print("\nFlying EAST...")
        await fly_velocity(drone, 0.0, 2.0, 0.0, 5)
        await fly_velocity(drone, 0.0, 0.0, 0.0, 2)
        await print_position(drone)

        # 8. Fly south
        print("\nFlying SOUTH...")
        await fly_velocity(drone, -2.0, 0.0, 0.0, 5)
        await fly_velocity(drone, 0.0, 0.0, 0.0, 2)
        await print_position(drone)

        # 9. Fly west
        print("\nFlying WEST...")
        await fly_velocity(drone, 0.0, -2.0, 0.0, 5)
        await fly_velocity(drone, 0.0, 0.0, 0.0, 2)
        await print_position(drone)

    finally:
        # 10. Stop Offboard and land
        try:
            if offboard_started:

                await drone.offboard.set_velocity_ned(
                    VelocityNedYaw(0.0, 0.0, 0.0, 0.0)
                )

                print("\nStopping Offboard mode...")
                await drone.offboard.stop()

        finally:
            print("Landing...")
            await drone.action.land()

    # 11. Confirm landing
    async with asyncio.timeout(60):
        async for in_air in drone.telemetry.in_air():
            if not in_air:
                print("Drone landed successfully!")
                break

    print("Velocity control experiment completed!")


if __name__ == "__main__":
    asyncio.run(run())
