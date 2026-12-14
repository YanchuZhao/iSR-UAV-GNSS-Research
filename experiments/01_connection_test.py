import asyncio
from mavsdk import System


async def run():
    # Create a drone instance
    drone = System()

    # Connect to PX4 SITL
    print("Connecting to drone...")
    await drone.connect(system_address="udpin://0.0.0.0:14540")

    # Wait for connection
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("Drone connected successfully!")
            break

    # Read the current flight mode
    async for flight_mode in drone.telemetry.flight_mode():
        print(f"Flight mode: {flight_mode}")
        break

    print("Connection test completed.")


if __name__ == "__main__":
    asyncio.run(run())
