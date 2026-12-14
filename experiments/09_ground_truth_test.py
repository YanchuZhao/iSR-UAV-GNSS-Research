
import subprocess
import re
import time
import os


# ==========================================
# 1. Configuration
# ==========================================

TOPIC = "/world/default/dynamic_pose/info"
MODEL_NAME = "x500_0"

os.environ["GZ_IP"] = "127.0.0.1"


# ==========================================
# 2. Read Gazebo Ground Truth
# ==========================================

def get_ground_truth():

    result = subprocess.run(
        [
            "gz", "topic",
            "-e",
            "-t", TOPIC,
            "-n", "1"
        ],
        capture_output=True,
        text=True,
        timeout=5,
        check=True
    )

    output = result.stdout

    # Find the target model and its position
    pattern = (
        rf'name:\s*"{re.escape(MODEL_NAME)}"'
        r'\s+id:\s*\d+'
        r'\s+position\s*\{([^}]*)\}'
    )

    match = re.search(pattern, output)

    if match is None:
        raise RuntimeError(
            f"Position of {MODEL_NAME} not found"
        )

    position_text = match.group(1)

    # Extract XYZ values
    coordinates = {
        "x": 0.0,
        "y": 0.0,
        "z": 0.0
    }

    for axis, value in re.findall(
        r'([xyz]):\s*([-+\d.eE]+)',
        position_text
    ):
        coordinates[axis] = float(value)

    return (
        coordinates["x"],
        coordinates["y"],
        coordinates["z"]
    )


# ==========================================
# 3. ENU to NED Conversion
# ==========================================

def enu_to_ned(x, y, z):

    north = y
    east = x
    down = -z

    return north, east, down


# ==========================================
# 4. Ground Truth Test
# ==========================================

def run():

    print("===== GAZEBO GROUND TRUTH TEST =====")
    print(f"Model: {MODEL_NAME}")
    print(f"Topic: {TOPIC}")
    print("Press Ctrl+C to stop.\n")

    try:

        while True:

            x, y, z = get_ground_truth()

            north, east, down = enu_to_ned(x, y, z)

            print(
                f"Gazebo XYZ: "
                f"X={x:8.3f} | "
                f"Y={y:8.3f} | "
                f"Z={z:8.3f}"
            )

            print(
                f"Converted NED: "
                f"N={north:8.3f} | "
                f"E={east:8.3f} | "
                f"D={down:8.3f}"
            )

            print("-" * 60)

            time.sleep(1)

    except KeyboardInterrupt:

        print("\nGround truth test stopped.")

    except Exception as error:

        print(f"\nError: {error}")


if __name__ == "__main__":
    run()
