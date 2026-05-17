#!/usr/bin/env python3

import csv
import matplotlib.pyplot as plt
from pathlib import Path


def read_velocity_log(path):
    rows = []
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            rows.append({
                "time_s": float(row["time_s"]),
                "cmd_linear_x": float(row["cmd_linear_x"]),
                "cmd_angular_z": float(row["cmd_angular_z"]),
                "actual_linear_x": float(row["actual_linear_x"]),
                "actual_angular_z": float(row["actual_angular_z"]),
                "error_linear_x": float(row["error_linear_x"]),
                "error_angular_z": float(row["error_angular_z"]),
            })
    return rows


def plot_velocity_log(path):
    data = read_velocity_log(path)
    t = [row["time_s"] for row in data]

    cmd_lin = [row["cmd_linear_x"] for row in data]
    act_lin = [row["actual_linear_x"] for row in data]
    err_lin = [row["error_linear_x"] for row in data]

    cmd_ang = [row["cmd_angular_z"] for row in data]
    act_ang = [row["actual_angular_z"] for row in data]
    err_ang = [row["error_angular_z"] for row in data]

    fig, axes = plt.subplots(2, 1, figsize=(10, 8), sharex=True)

    axes[0].plot(t, cmd_lin, label="cmd_linear_x", color="tab:blue", linewidth=1)
    axes[0].plot(t, act_lin, label="actual_linear_x", color="tab:orange", linewidth=1)
    axes[0].plot(t, err_lin, label="error_linear_x", color="tab:red", linewidth=1, linestyle="--")
    axes[0].set_ylabel("Linear velocity (m/s)")
    axes[0].legend(loc="upper right")
    axes[0].grid(True)
    axes[0].set_title("Linear Velocity Tracking")

    axes[1].plot(t, cmd_ang, label="cmd_angular_z", color="tab:green", linewidth=1)
    axes[1].plot(t, act_ang, label="actual_angular_z", color="tab:purple", linewidth=1)
    axes[1].plot(t, err_ang, label="error_angular_z", color="tab:red", linewidth=1, linestyle="--")
    axes[1].set_ylabel("Angular velocity (rad/s)")
    axes[1].set_xlabel("Time (s)")
    axes[1].legend(loc="upper right")
    axes[1].grid(True)
    axes[1].set_title("Angular Velocity Tracking")

    fig.tight_layout()
    fig.suptitle(f"Velocity Log: {Path(path).name}", y=1.02)
    plt.show()


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Plot velocity log CSV")
    parser.add_argument(
        "csv_path",
        nargs="?",
        default="/home/giang/IFROS/Hands_on_Planning/lab_1_ws/src/online_motion_planning/velocity_log.csv",
        help="Path to velocity_log.csv",
    )
    args = parser.parse_args()
    plot_velocity_log(args.csv_path)