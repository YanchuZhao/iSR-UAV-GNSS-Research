
import asyncio
from mavsdk import System


async def run():
    drone = System()

    print("Connecting to drone...")
    await drone.connect(system_address="udpin://0.0.0.0:14540")

    async for state in drone.core.connection_state():
        if state.is_connected:
            print("Drone connected successfully!")
            break

    # GPS position
    async for position in drone.telemetry.position():
        print("\n--- GPS Position ---")
        print(f"Latitude: {position.latitude_deg}")
        print(f"Longitude: {position.longitude_deg}")
        print(f"Absolute altitude: {position.absolute_altitude_m} m")
        print(f"Relative altitude: {position.relative_altitude_m} m")
        break

    # GPS status
    async for gps in drone.telemetry.gps_info():
        print("\n--- GPS Status ---")
        print(f"Satellites: {gps.num_satellites}")
        print(f"Fix type: {gps.fix_type}")
        break

    # Local position and velocity
    async for data in drone.telemetry.position_velocity_ned():
        print("\n--- Local Position (NED) ---")
        print(f"North: {data.position.north_m:.3f} m")
        print(f"East: {data.position.east_m:.3f} m")
        print(f"Down: {data.position.down_m:.3f} m")

        print("\n--- Velocity (NED) ---")
        print(f"North: {data.velocity.north_m_s:.3f} m/s")
        print(f"East: {data.velocity.east_m_s:.3f} m/s")
        print(f"Down: {data.velocity.down_m_s:.3f} m/s")
        break

    # System health
    async for health in drone.telemetry.health():
        print("\n--- System Health ---")
        print(f"Local position OK: {health.is_local_position_ok}")
        print(f"Global position OK: {health.is_global_position_ok}")
        print(f"Home position OK: {health.is_home_position_ok}")
        print(f"Armable: {health.is_armable}")
        break

    print("\nTelemetry test completed.")


if __name__ == "__main__":
    asyncio.run(run())
