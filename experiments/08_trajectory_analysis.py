
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

from pathlib import Path


# ==========================================
# 1. Load Experiment Data
# ==========================================

BASE_DIR = Path(__file__).resolve().parent
DATA_DIR = BASE_DIR / "data"
FIGURE_DIR = BASE_DIR / "figures"

FIGURE_DIR.mkdir(exist_ok=True)

files = list(DATA_DIR.glob("baseline_*.csv"))

if not files:
    raise FileNotFoundError("No baseline CSV file found.")

csv_file = max(files, key=lambda f: f.stat().st_mtime)

df = pd.read_csv(csv_file)

print(f"Loading: {csv_file.name}")
print(f"Total samples: {len(df)}")

mission = df[df["phase"] == "MISSION"].copy()

if mission.empty:
    raise ValueError("No mission flight data found.")

output_dir = FIGURE_DIR / csv_file.stem
output_dir.mkdir(exist_ok=True)


# ==========================================
# 2. Planned Trajectory
# ==========================================

segments = mission.drop_duplicates("waypoint_id")

start = segments.iloc[0]

planned_north = [
    start["segment_start_north_m"]
] + segments["target_north_m"].tolist()

planned_east = [
    start["segment_start_east_m"]
] + segments["target_east_m"].tolist()

planned_down = [
    start["segment_start_down_m"]
] + segments["target_down_m"].tolist()


# ==========================================
# 3. Figure Settings
# ==========================================

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 11,
    "axes.titlesize": 14,
    "axes.labelsize": 12,
    "figure.dpi": 120,
    "savefig.dpi": 300
})


def save_figure(name):

    plt.tight_layout()

    plt.savefig(
        output_dir / name,
        bbox_inches="tight"
    )

    print(f"Saved: {name}")


# ==========================================
# 4. Figure 1: 2D Trajectory
# ==========================================

plt.figure(figsize=(8, 7))

plt.plot(
    planned_east,
    planned_north,
    "--o",
    label="Planned trajectory"
)

plt.plot(
    mission["east_m"],
    mission["north_m"],
    linewidth=1.8,
    label="Estimated trajectory"
)

for i in range(1, len(planned_north)):

    plt.annotate(
        f"WP{i}",
        (planned_east[i], planned_north[i]),
        xytext=(6, 6),
        textcoords="offset points"
    )

plt.xlabel("East (m)")
plt.ylabel("North (m)")
plt.title("Baseline Flight: 2D Trajectory")
plt.axis("equal")
plt.grid(alpha=0.3)
plt.legend()

save_figure("01_trajectory_2d.png")


# ==========================================
# 5. Figure 2: 3D Trajectory
# ==========================================

fig = plt.figure(figsize=(9, 7))

ax = fig.add_subplot(111, projection="3d")

ax.plot(
    df["east_m"],
    df["north_m"],
    -df["down_m"],
    label="Estimated trajectory"
)

ax.plot(
    planned_east,
    planned_north,
    -np.array(planned_down),
    "--o",
    label="Planned mission"
)

ax.set_xlabel("East (m)")
ax.set_ylabel("North (m)")
ax.set_zlabel("Height above NED origin (m)")

ax.set_title("Baseline Flight: 3D Trajectory")

ax.legend()

save_figure("02_trajectory_3d.png")


# ==========================================
# 6. Figure 3: Cross-track Error
# ==========================================

plt.figure(figsize=(10, 5))

plt.plot(
    mission["timestamp_s"],
    mission["cross_track_error_m"],
    label="Cross-track error"
)

mean_error = mission["cross_track_error_m"].mean()

plt.axhline(
    mean_error,
    linestyle="--",
    label=f"Mean error: {mean_error:.3f} m"
)

plt.xlabel("Time (s)")
plt.ylabel("Cross-track error (m)")
plt.title("Baseline Flight: Path Deviation")

plt.grid(alpha=0.3)
plt.legend()

save_figure("03_cross_track_error.png")


# ==========================================
# 7. Figure 4: Velocity Profile
# ==========================================

plt.figure(figsize=(10, 5))

plt.plot(
    df["timestamp_s"],
    df["speed_m_s"],
    label="Total speed",
    linewidth=2
)

plt.plot(
    df["timestamp_s"],
    df["velocity_north_m_s"],
    label="North velocity",
    alpha=0.7
)

plt.plot(
    df["timestamp_s"],
    df["velocity_east_m_s"],
    label="East velocity",
    alpha=0.7
)

plt.plot(
    df["timestamp_s"],
    df["velocity_down_m_s"],
    label="Down velocity",
    alpha=0.7
)

plt.xlabel("Time (s)")
plt.ylabel("Velocity (m/s)")
plt.title("Baseline Flight: Velocity Profile")

plt.grid(alpha=0.3)
plt.legend()

save_figure("04_velocity_profile.png")


# ==========================================
# 8. Figure 5: Altitude Profile
# ==========================================

plt.figure(figsize=(10, 5))

plt.plot(
    df["timestamp_s"],
    -df["down_m"],
    label="Estimated height"
)

plt.axhline(
    5.0,
    linestyle="--",
    label="Mission target height: 5 m"
)

plt.xlabel("Time (s)")
plt.ylabel("Height above NED origin (m)")
plt.title("Baseline Flight: Altitude Profile")

plt.grid(alpha=0.3)
plt.legend()

save_figure("05_altitude_profile.png")


# ==========================================
# 9. Calculate Experiment Metrics
# ==========================================

errors = mission["cross_track_error_m"].dropna()

if errors.empty:
    raise ValueError("No cross-track error data found.")

duration = (
    df["timestamp_s"].iloc[-1]
    - df["timestamp_s"].iloc[0]
)

mission_duration = (
    mission["timestamp_s"].iloc[-1]
    - mission["timestamp_s"].iloc[0]
)

sample_rate = (
    (len(df) - 1) / duration
    if duration > 0 else np.nan
)

position = mission[
    ["north_m", "east_m", "down_m"]
].to_numpy()

distance = np.linalg.norm(
    np.diff(position, axis=0),
    axis=1
).sum()

planned_distance = np.linalg.norm(
    np.diff(
        np.column_stack([
            planned_north,
            planned_east,
            planned_down
        ]),
        axis=0
    ),
    axis=1
).sum()

metrics = {
    "total_samples": len(df),
    "mission_samples": len(mission),
    "recording_duration_s": duration,
    "mission_duration_s": mission_duration,
    "average_sampling_rate_hz": sample_rate,
    "planned_distance_m": planned_distance,
    "estimated_mission_distance_m": distance,
    "mean_cross_track_error_m": errors.mean(),
    "max_cross_track_error_m": errors.max(),
    "rmse_cross_track_error_m": np.sqrt(
        np.mean(errors ** 2)
    ),
    "p95_cross_track_error_m": errors.quantile(0.95),
    "max_speed_m_s": mission["speed_m_s"].max(),
    "mean_speed_m_s": mission["speed_m_s"].mean(),
    "mean_mission_height_m": -mission["down_m"].mean(),
    "height_rmse_m": np.sqrt(
        np.mean((-mission["down_m"] - 5.0) ** 2)
    )
}


# ==========================================
# 10. Save Experiment Summary
# ==========================================

print("\n===== BASELINE EXPERIMENT SUMMARY =====\n")

for name, value in metrics.items():
    print(f"{name:35s}: {value:.3f}")

summary = pd.DataFrame(
    list(metrics.items()),
    columns=["metric", "value"]
)

summary.to_csv(
    output_dir / "experiment_summary.csv",
    index=False
)

print("\nFlight phases:")
print(df["phase"].value_counts())

print("\nFlight modes:")
print(df["flight_mode"].value_counts())

print("\nWaypoints recorded:")
print(sorted(mission["waypoint_id"].unique()))

print(f"\nAll results saved to:\n{output_dir}")

plt.show()
