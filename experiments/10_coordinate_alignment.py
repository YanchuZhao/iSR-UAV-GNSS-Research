
import asyncio
import math
import time
import importlib

from mavsdk import System


# ==========================================
# 1. Import Ground Truth Functions
# ==========================================

gt = importlib.import_module("09_ground_truth_test")


# ==========================================
# 2. Read PX4 Estimated Position
# ==========================================

async def get_estimated_position(drone):

    async with asyncio.timeout(5):

        async for data in drone.telemetry.position_velocity_ned():

            p = data.position

            return (
                p.north_m,
                p.east_m,
                p.down_m
            )


# ==========================================
# 3. Compare Positions
# ==========================================

async def run():

    drone = System()

    print("Connecting to PX4...")

    await drone.connect(
        system_address="udpin://0.0.0.0:14540"
    )

    async with asyncio.timeout(30):

        async for state in drone.core.connection_state():

            if state.is_connected:
                print("PX4 connected!")
                break

    print("\n===== COORDINATE ALIGNMENT TEST =====")
    print("Press Ctrl+C to stop.\n")

    start_time = time.monotonic()

    while True:

        # Read both data sources concurrently
        gazebo_xyz, estimated_ned = await asyncio.gather(

            asyncio.to_thread(
                gt.get_ground_truth
            ),

            get_estimated_position(drone)
        )

        # Convert Gazebo ENU to NED
        ground_truth_ned = gt.enu_to_ned(
            *gazebo_xyz
        )

        # Calculate coordinate differences
        error_n = (
            estimated_ned[0] - ground_truth_ned[0]
        )

        error_e = (
            estimated_ned[1] - ground_truth_ned[1]
        )

        error_d = (
            estimated_ned[2] - ground_truth_ned[2]
        )

        horizontal_error = math.hypot(
            error_n,
            error_e
        )

        total_error = math.sqrt(
            error_n ** 2
            + error_e ** 2
            + error_d ** 2
        )

        elapsed = time.monotonic() - start_time

        print(f"\nTime: {elapsed:.2f} s")

        print(
            f"Ground Truth : "
            f"N={ground_truth_ned[0]:7.3f} | "
            f"E={ground_truth_ned[1]:7.3f} | "
            f"D={ground_truth_ned[2]:7.3f}"
        )

        print(
            f"PX4 Estimate : "
            f"N={estimated_ned[0]:7.3f} | "
            f"E={estimated_ned[1]:7.3f} | "
            f"D={estimated_ned[2]:7.3f}"
        )

        print(
            f"Difference   : "
            f"N={error_n:7.3f} | "
            f"E={error_e:7.3f} | "
            f"D={error_d:7.3f}"
        )

        print(
            f"Horizontal difference: "
            f"{horizontal_error:.3f} m"
        )

        print(
            f"3D difference: "
            f"{total_error:.3f} m"
        )

        print("-" * 65)

        await asyncio.sleep(1)


if __name__ == "__main__":

    try:
        asyncio.run(run())

    except KeyboardInterrupt:
        print("\nAlignment test stopped.")
