
import asyncio
from mavsdk import System


async def run():
    drone = System()

    # Step 1: Connect to PX4
    print("Connecting to drone...")
    await drone.connect(
        system_address="udpin://0.0.0.0:14540"
    )

    async for state in drone.core.connection_state():
        if state.is_connected:
            print("Drone connected!")
            break

    # Step 2: Check system health
    print("Checking system health...")

    async for health in drone.telemetry.health():
        if (
            health.is_global_position_ok
            and health.is_home_position_ok
            and health.is_armable
        ):
            print("Drone is ready for takeoff!")
            break

    # Step 3: Set takeoff altitude
    await drone.action.set_takeoff_altitude(5.0)

    # Step 4: Arm the drone
    print("Arming drone...")
    await drone.action.arm()

    try:
        # Step 5: Takeoff
        print("Taking off...")
        await drone.action.takeoff()

        # Wait until target altitude is reached
        async with asyncio.timeout(30):
            async for position in drone.telemetry.position():
                altitude = position.relative_altitude_m
                print(f"Altitude: {altitude:.2f} m")

                if altitude >= 4.8:
                    print("Target altitude reached!")
                    break

        # Step 6: Hover
        print("Hovering for 10 seconds...")
        await asyncio.sleep(10)

    finally:
        # Step 7: Land
        print("Landing...")
        await drone.action.land()

    # Step 8: Confirm landing
    async with asyncio.timeout(60):
        async for in_air in drone.telemetry.in_air():
            if not in_air:
                print("Drone has landed successfully!")
                break

    print("Flight experiment completed!")


if __name__ == "__main__":
    asyncio.run(run())
