#!/usr/bin/env python3
"""
CanSat / PocketQube Telemetry Log Plotter & Stats Generator
Usage: python3 run_logs.py <file_name.csv>
"""

import argparse
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")  # Non-interactive backend for fast batch rendering
import matplotlib.pyplot as plt


AUTHOR_LABELS = {
    1: "author_1_PocketQube",
    2: "author_2_CanSat",
}

MULTI_AXIS_GROUPS = {
    "accelerometer": {
        "cols": ["Ax_g", "Ay_g", "Az_g"],
        "labels": ["Ax (g)", "Ay (g)", "Az (g)"],
        "title": "Accelerometer (Ax, Ay, Az)",
        "colors": ["#e6194b", "#3cb44b", "#4363d8"],
    },
    "gyroscope": {
        "cols": ["Gx_dps", "Gy_dps", "Gz_dps"],
        "labels": ["Gx (deg/s)", "Gy (deg/s)", "Gz (deg/s)"],
        "title": "Gyroscope (Gx, Gy, Gz)",
        "colors": ["#f58231", "#911eb4", "#008080"],
    },
}

# Distinct, high-contrast color palette so every single curve looks unique
CURVE_COLORS = [
    "#e6194b",  # Crimson Red
    "#3cb44b",  # Emerald Green
    "#4363d8",  # Royal Blue
    "#f58231",  # Bright Orange
    "#911eb4",  # Vivid Purple
    "#42d4f4",  # Cyan
    "#f032e6",  # Magenta
    "#bfef45",  # Lime
    "#fabed4",  # Rose
    "#469990",  # Teal
    "#dcbeff",  # Lavender
    "#9a6324",  # Sienna Brown
    "#800000",  # Maroon
    "#808000",  # Olive
    "#000075",  # Navy
    "#e6beff",  # Orchid
    "#ff6f61",  # Coral
    "#2a9d8f",  # Persian Green
    "#e9c46a",  # Saffron
    "#6a4c93",  # Indigo
]

# Columns used as axes, identifiers, or non-plotted metadata
EXCLUDE_COLS = {"PC_Time", "Elapsed_s", "Author"}


def get_color_for_col(col_name: str, col_index: int) -> str:
    """Return a deterministic, distinct hex color for each telemetry column."""
    return CURVE_COLORS[col_index % len(CURVE_COLORS)]


def is_changing(series: pd.Series, tol: float = 1e-9) -> bool:
    """Return True if the numeric series has more than one distinct value."""
    valid = series.dropna()
    if len(valid) < 2:
        return False
    return (valid.max() - valid.min()) > tol


def sanitize_filename(name: str) -> str:
    return "".join(c if c.isalnum() or c in ("_", "-") else "_" for c in name)


def compute_packet_loss(df: pd.DataFrame) -> dict:
    """
    Count packet loss by summing every skip in the flight computer's Packet sequence counter.
    Any jump (pkt[i] - pkt[i-1]) > 1 adds (jump - 1) skipped packets.
    """
    if "Packet" not in df.columns:
        return {"available": False}

    pkts = df["Packet"].dropna().astype(np.int64).to_numpy()
    if len(pkts) == 0:
        return {"available": False}

    skipped_packets = 0
    skip_events = 0
    max_skip = 0
    duplicates = 0
    resets = 0
    skip_details = []

    for i in range(1, len(pkts)):
        prev_p = int(pkts[i - 1])
        curr_p = int(pkts[i])
        diff = curr_p - prev_p

        if diff == 1:
            continue
        elif diff > 1:
            gap = diff - 1
            skipped_packets += gap
            skip_events += 1
            if gap > max_skip:
                max_skip = gap
            skip_details.append((prev_p, curr_p, gap))
        elif diff == 0:
            duplicates += 1
        else:
            # Handle 16-bit counter rollover (65535 -> 0) vs mid-flight microcontroller reset
            if prev_p > 60000 and curr_p < 5000:
                gap = (65536 - prev_p) + curr_p - 1
                if gap > 0:
                    skipped_packets += gap
                    skip_events += 1
                    max_skip = max(max_skip, gap)
                    skip_details.append((prev_p, curr_p, gap))
            else:
                resets += 1

    received_rows = len(pkts)
    # Total packets transmitted during the logged window = received + skipped (excluding duplicates)
    unique_received = received_rows - duplicates
    total_transmitted = unique_received + skipped_packets
    loss_pct = (skipped_packets / total_transmitted * 100.0) if total_transmitted > 0 else 0.0

    return {
        "available": True,
        "first_pkt": int(pkts[0]),
        "last_pkt": int(pkts[-1]),
        "received_rows": received_rows,
        "unique_received": unique_received,
        "duplicates": duplicates,
        "resets": resets,
        "total_transmitted": total_transmitted,
        "skipped_packets": skipped_packets,
        "loss_pct": loss_pct,
        "skip_events": skip_events,
        "max_skip": max_skip,
        "skip_details": skip_details,
    }


def write_stats_log(df: pd.DataFrame, author_tag: str, out_dir: Path) -> None:
    """Generate stats.log summarizing skip-based packet loss, IMU extrema (including |a|), and GPS sats."""
    lines = [
        f"Telemetry Summary Statistics — {author_tag}",
        "=" * 60,
        f"Total logged rows : {len(df)}",
    ]

    if "Elapsed_s" in df.columns and len(df["Elapsed_s"].dropna()) >= 2:
        t_min = df["Elapsed_s"].min()
        t_max = df["Elapsed_s"].max()
        duration = t_max - t_min
        avg_hz = (len(df) - 1) / duration if duration > 0 else 0.0
        lines.append(
            f"Elapsed time span : {t_min:.3f} s -> {t_max:.3f} s (duration: {duration:.3f} s, ~{avg_hz:.2f} Hz)"
        )

    # 1. Packet Loss (skip-based)
    lines.extend(["", "--- Packet Loss (Sequence Skip Count) ---"])
    pkt_stats = compute_packet_loss(df)
    if pkt_stats["available"]:
        lines.extend([
            f"First packet seq    : {pkt_stats['first_pkt']}",
            f"Last packet seq     : {pkt_stats['last_pkt']}",
            f"Received (unique)   : {pkt_stats['unique_received']} (duplicates: {pkt_stats['duplicates']}, resets: {pkt_stats['resets']})",
            f"Skipped packets     : {pkt_stats['skipped_packets']}",
            f"Total expected span : {pkt_stats['total_transmitted']} packets",
            f"Packet loss (%)     : {pkt_stats['loss_pct']:.2f}%",
            f"Skip events         : {pkt_stats['skip_events']} (largest single skip: {pkt_stats['max_skip']} packets)",
        ])
        if pkt_stats["skip_details"]:
            preview = ", ".join(
                f"{p1}->{p2} (missed {g})" for p1, p2, g in pkt_stats["skip_details"][:10]
            )
            if len(pkt_stats["skip_details"]) > 10:
                preview += f", ... (+{len(pkt_stats['skip_details']) - 10} more)"
            lines.append(f"Skip breakdown      : {preview}")
    else:
        lines.append("Packet column unavailable or empty.")

    # 2. IMU Extrema (Gyroscope, Accelerometer Axes & Acceleration Magnitude)
    lines.extend(["", "--- IMU Extrema (Min / Max) ---"])
    imu_cols = [
        ("Gx_dps", "deg/s"),
        ("Gy_dps", "deg/s"),
        ("Gz_dps", "deg/s"),
        ("Ax_g", "g"),
        ("Ay_g", "g"),
        ("Az_g", "g"),
    ]
    for col, unit in imu_cols:
        if col in df.columns and df[col].notna().any():
            c_min = df[col].min()
            c_max = df[col].max()
            lines.append(f"{col:<14}: min = {c_min:>10.4f} {unit:<6} | max = {c_max:>10.4f} {unit}")
        else:
            lines.append(f"{col:<14}: N/A")

    # Acceleration magnitude: report logged Atotal_g and computed sqrt(Ax^2 + Ay^2 + Az^2)
    if "Atotal_g" in df.columns and df["Atotal_g"].notna().any():
        lines.append(
            f"{'Atotal_g':<14}: min = {df['Atotal_g'].min():>10.4f} {'g':<6} | max = {df['Atotal_g'].max():>10.4f} g"
        )
    if all(c in df.columns for c in ("Ax_g", "Ay_g", "Az_g")):
        acc_mag = np.sqrt(df["Ax_g"] ** 2 + df["Ay_g"] ** 2 + df["Az_g"] ** 2).dropna()
        if len(acc_mag) > 0:
            lines.append(
                f"{'|Acc|_calc':<14}: min = {acc_mag.min():>10.4f} {'g':<6} | max = {acc_mag.max():>10.4f} g"
            )

    # 3. GPS Satellites
    lines.extend(["", "--- GPS Satellites ---"])
    if "Sats" in df.columns and df["Sats"].notna().any():
        s_min = int(df["Sats"].min())
        s_max = int(df["Sats"].max())
        lines.append(f"{'Sats':<14}: min = {s_min} | max = {s_max}")
    else:
        lines.append(f"{'Sats':<14}: N/A")

    stats_path = out_dir / "stats.log"
    stats_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def plot_single_reading(
    df: pd.DataFrame, col: str, color: str, author_tag: str, out_dir: Path
) -> None:
    sub = df[["Elapsed_s", col]].dropna()
    if not is_changing(sub[col]):
        return

    fig, ax = plt.subplots(figsize=(10, 4.5), dpi=150)
    ax.plot(sub["Elapsed_s"], sub[col], linewidth=1.6, color=color)
    ax.set_title(f"{col} vs Time ({author_tag})", fontsize=12, fontweight="bold")
    ax.set_xlabel("Elapsed Time (s)", fontsize=10)
    ax.set_ylabel(col, fontsize=10)
    ax.grid(True, linestyle="--", alpha=0.5)
    fig.tight_layout()

    fig.savefig(out_dir / f"{sanitize_filename(col)}.png")
    plt.close(fig)


def plot_three_axis_group(
    df: pd.DataFrame,
    group_name: str,
    spec: dict,
    author_tag: str,
    out_dir: Path,
) -> None:
    cols = [c for c in spec["cols"] if c in df.columns]
    if not cols:
        return

    if not any(is_changing(df[c]) for c in cols):
        return

    fig, axes = plt.subplots(len(cols), 1, figsize=(10, 8), dpi=150, sharex=True)
    if len(cols) == 1:
        axes = [axes]

    colors = spec["colors"]
    for ax, col, label, color in zip(axes, cols, spec["labels"], colors):
        sub = df[["Elapsed_s", col]].dropna()
        ax.plot(sub["Elapsed_s"], sub[col], linewidth=1.5, color=color)
        ax.set_ylabel(label, fontsize=10)
        ax.grid(True, linestyle="--", alpha=0.5)

    axes[0].set_title(f"{spec['title']} vs Time ({author_tag})", fontsize=12, fontweight="bold")
    axes[-1].set_xlabel("Elapsed Time (s)", fontsize=10)
    fig.tight_layout()

    fig.savefig(out_dir / f"{sanitize_filename(group_name)}.png")
    plt.close(fig)


def plot_altitude_and_temp_comparison(df: pd.DataFrame, author_tag: str, out_dir: Path) -> None:
    """
    Compare the two relative altitudes (Rel_alt_m vs GPS_rel_alt_m)
    and the two temperatures (BMP_temp_C vs Temperature_C) in one figure.
    """
    alt_cols = [c for c in ("Rel_alt_m", "GPS_rel_alt_m") if c in df.columns]
    temp_cols = [c for c in ("BMP_temp_C", "Temperature_C") if c in df.columns]

    if not alt_cols and not temp_cols:
        return

    fig, (ax_alt, ax_temp) = plt.subplots(2, 1, figsize=(10, 7.5), dpi=150, sharex=True)

    # Top subplot: Barometric vs GPS Relative Altitude
    alt_styles = [
        ("Rel_alt_m", "Barometric Rel Alt (Rel_alt_m)", "#4363d8", "-"),
        ("GPS_rel_alt_m", "GPS Rel Alt (GPS_rel_alt_m)", "#f58231", "--"),
    ]
    for col, label, color, ls in alt_styles:
        if col in df.columns:
            sub = df[["Elapsed_s", col]].dropna()
            ax_alt.plot(sub["Elapsed_s"], sub[col], label=label, color=color, linestyle=ls, linewidth=1.6)
    ax_alt.set_title(f"Altitude & Temperature Comparison ({author_tag})", fontsize=12, fontweight="bold")
    ax_alt.set_ylabel("Relative Altitude (m)", fontsize=10)
    ax_alt.grid(True, linestyle="--", alpha=0.5)
    ax_alt.legend(loc="best", fontsize=9)

    # Bottom subplot: BMP Temperature vs System/External Temperature
    temp_styles = [
        ("BMP_temp_C", "BMP Temp (BMP_temp_C)", "#e6194b", "-"),
        ("Temperature_C", "Temperature (Temperature_C)", "#3cb44b", "--"),
    ]
    for col, label, color, ls in temp_styles:
        if col in df.columns:
            sub = df[["Elapsed_s", col]].dropna()
            ax_temp.plot(sub["Elapsed_s"], sub[col], label=label, color=color, linestyle=ls, linewidth=1.6)
    ax_temp.set_ylabel("Temperature (°C)", fontsize=10)
    ax_temp.set_xlabel("Elapsed Time (s)", fontsize=10)
    ax_temp.grid(True, linestyle="--", alpha=0.5)
    ax_temp.legend(loc="best", fontsize=9)

    fig.tight_layout()
    fig.savefig(out_dir / "altitude_and_temp_comparison.png")
    plt.close(fig)


def plot_cross_author_lat_temp(df: pd.DataFrame, out_dir: Path) -> None:
    """
    If multiple authors exist in the log, generate a top-level comparison
    of Latitude (Lat) and Temperatures across authors with distinct colors per curve.
    """
    authors = sorted(df["Author"].unique())
    if len(authors) < 2:
        return

    fig, (ax_lat, ax_temp) = plt.subplots(2, 1, figsize=(10, 7.5), dpi=150, sharex=True)
    lat_colors = ["#4363d8", "#f58231", "#911eb4", "#008080"]
    temp_colors = [
        ("#e6194b", "#f032e6"),
        ("#3cb44b", "#42d4f4"),
        ("#9a6324", "#e9c46a"),
    ]

    for idx, author_id in enumerate(authors):
        tag = AUTHOR_LABELS.get(author_id, f"author_{author_id}")
        sub = df[df["Author"] == author_id]

        if "Lat" in sub.columns:
            valid_lat = sub[["Elapsed_s", "Lat"]].dropna()
            ax_lat.plot(
                valid_lat["Elapsed_s"],
                valid_lat["Lat"],
                label=f"{tag} Lat",
                color=lat_colors[idx % len(lat_colors)],
                linewidth=1.6,
            )

        c1, c2 = temp_colors[idx % len(temp_colors)]
        if "BMP_temp_C" in sub.columns:
            valid_t1 = sub[["Elapsed_s", "BMP_temp_C"]].dropna()
            ax_temp.plot(
                valid_t1["Elapsed_s"],
                valid_t1["BMP_temp_C"],
                label=f"{tag} BMP_temp_C",
                color=c1,
                linestyle="-",
                linewidth=1.5,
            )
        if "Temperature_C" in sub.columns:
            valid_t2 = sub[["Elapsed_s", "Temperature_C"]].dropna()
            ax_temp.plot(
                valid_t2["Elapsed_s"],
                valid_t2["Temperature_C"],
                label=f"{tag} Temperature_C",
                color=c2,
                linestyle="--",
                linewidth=1.5,
            )

    ax_lat.set_title("Cross-Author Latitude & Temperature Comparison", fontsize=12, fontweight="bold")
    ax_lat.set_ylabel("Latitude (deg)", fontsize=10)
    ax_lat.grid(True, linestyle="--", alpha=0.5)
    ax_lat.legend(loc="best", fontsize=9)

    ax_temp.set_ylabel("Temperature (°C)", fontsize=10)
    ax_temp.set_xlabel("Elapsed Time (s)", fontsize=10)
    ax_temp.grid(True, linestyle="--", alpha=0.5)
    ax_temp.legend(loc="best", fontsize=9)

    fig.tight_layout()
    fig.savefig(out_dir / "cross_author_lat_temp_comparison.png")
    plt.close(fig)


def process_log(csv_path: Path) -> None:
    if not csv_path.is_file():
        raise FileNotFoundError(f"Log file not found: {csv_path}")

    # Tolerate truncated final lines caused by sudden power loss during logging
    df = pd.read_csv(csv_path, on_bad_lines="skip")

    if "Elapsed_s" not in df.columns or "Author" not in df.columns:
        raise ValueError("CSV must contain 'Elapsed_s' and 'Author' columns.")

    # Convert all non-timestamp columns to numeric, coercing partial/corrupt cells to NaN
    for col in df.columns:
        if col != "PC_Time":
            df[col] = pd.to_numeric(df[col], errors="coerce")

    df = df.dropna(subset=["Elapsed_s", "Author"]).sort_values("Elapsed_s")
    df["Author"] = df["Author"].astype(int)

    # Create base output directory named after the CSV file (without extension)
    base_out_dir = csv_path.parent / csv_path.stem
    base_out_dir.mkdir(parents=True, exist_ok=True)

    grouped_cols = {
        col for spec in MULTI_AXIS_GROUPS.values() for col in spec["cols"]
    }

    for author_id, author_df in df.groupby("Author"):
        author_folder = AUTHOR_LABELS.get(author_id, f"author_{author_id}")
        author_out_dir = base_out_dir / author_folder
        author_out_dir.mkdir(parents=True, exist_ok=True)

        # 1. Write stats.log (skip-based packet loss, gyro/accel + |acc| min & max, GPS sats min & max)
        write_stats_log(author_df, author_folder, author_out_dir)

        # 2. Plot 3-subplot figures for accelerometer and gyroscope
        for group_name, spec in MULTI_AXIS_GROUPS.items():
            plot_three_axis_group(author_df, group_name, spec, author_folder, author_out_dir)

        # 3. Plot comparison graph (Rel_alt_m vs GPS_rel_alt_m and BMP_temp_C vs Temperature_C)
        plot_altitude_and_temp_comparison(author_df, author_folder, author_out_dir)

        # 4. Plot individual figures for all other changing numeric readings with distinct colors
        single_cols = [
            c for c in author_df.columns
            if c not in EXCLUDE_COLS and c not in grouped_cols
        ]
        for idx, col in enumerate(single_cols):
            color = get_color_for_col(col, idx)
            plot_single_reading(author_df, col, color, author_folder, author_out_dir)

        generated = sorted(p.name for p in author_out_dir.glob("*.png"))
        print(f"[{author_folder}] Saved stats.log and {len(generated)} plots -> {author_out_dir}")

    # Also generate cross-author comparison if both PocketQube and CanSat are present
    plot_cross_author_lat_temp(df, base_out_dir)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Generate per-author time-series plots and stats.log for CanSat telemetry."
    )
    parser.add_argument("csv_file", type=Path, help="Path to the telemetry CSV log file")
    args = parser.parse_args()
    process_log(args.csv_file)


if __name__ == "__main__":
    main()
