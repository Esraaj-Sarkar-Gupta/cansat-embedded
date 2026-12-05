#!/usr/bin/env python3
"""
CanSat / PocketQube Telemetry Log Plotter & Stats Generator
Usage: python3 run_logs-v4.py <file_name.csv>
"""

import argparse
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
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

# ooo pretty!
CURVE_COLORS = [
    "#e6194b",  # Crimson Red
    "#3cb44b",  # Emerald Green
    "#4363d8",  # Royal Blue
    "#f58231",  # Bright Orange
    "#911eb4",  # Vivid Purple
    "#42d4f4",  # Cyan
    "#f032e6",  # Magenta
    "#808000",  # Olive
    "#469990",  # Teal
    "#9a6324",  # Sienna Brown
    "#800000",  # Maroon
    "#000075",  # Navy
    "#ff6f61",  # Coral
    "#2a9d8f",  # Persian Green
    "#e9c46a",  # Saffron
    "#6a4c93",  # Indigo
    "#d62828",  # Firebrick
    "#1d3557",  # Steel Navy
    "#b5179e",  # Berry
    "#3a86ff",  # Azure
]

# Columns used as axes, identifiers, or non-plotted metadata
EXCLUDE_COLS = {"PC_Time", "Elapsed_s", "Author"}


def get_color_for_col(col_index: int) -> str:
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


def get_valid_gps_df(df: pd.DataFrame) -> pd.DataFrame:
    """Filter rows with a valid GPS coordinate fix (excluding 0,0 no-fix placeholders)."""
    if "Lat" not in df.columns or "Lon" not in df.columns:
        return df.iloc[0:0].copy()

    mask = (
        df["Lat"].notna()
        & df["Lon"].notna()
        & ~((df["Lat"].abs() < 1e-6) & (df["Lon"].abs() < 1e-6))
    )
    if "Sats" in df.columns and (df["Sats"].fillna(0) > 0).any():
        mask = mask & (df["Sats"].fillna(0) > 0)

    return df.loc[mask].copy()


def haversine_m(lat1: np.ndarray, lon1: np.ndarray, lat2: np.ndarray, lon2: np.ndarray) -> np.ndarray:
    """Compute great-circle distance in meters between arrays/scalars of (lat, lon) in degrees."""
    r_earth = 6371000.0
    phi1 = np.radians(lat1)
    phi2 = np.radians(lat2)
    dphi = np.radians(lat2 - lat1)
    dlambda = np.radians(lon2 - lon1)

    a = np.sin(dphi / 2.0) ** 2 + np.cos(phi1) * np.cos(phi2) * (np.sin(dlambda / 2.0) ** 2)
    c = 2.0 * np.arctan2(np.sqrt(a), np.sqrt(1.0 - a))
    return r_earth * c


def compute_gps_motion(df: pd.DataFrame) -> dict:
    """
    Compute total distance moved (cumulative path length) and net displacement
    (start-to-end straight-line distance) in both 2D horizontal and 3D (including altitude).
    """
    gps_df = get_valid_gps_df(df)
    if len(gps_df) < 2:
        return {"available": False, "valid_fixes": len(gps_df)}

    lats = gps_df["Lat"].to_numpy(dtype=float)
    lons = gps_df["Lon"].to_numpy(dtype=float)

    step_horiz = haversine_m(lats[:-1], lons[:-1], lats[1:], lons[1:])
    total_horiz_m = float(np.sum(step_horiz))
    net_horiz_m = float(haversine_m(lats[0], lons[0], lats[-1], lons[-1]))

    # Choose best available altitude column for 3D distance/displacement
    alt_col = None
    for candidate in ("Rel_alt_m", "GPS_rel_alt_m", "GPS_alt_m"):
        if candidate in gps_df.columns and gps_df[candidate].notna().sum() >= 2:
            alt_col = candidate
            break

    if alt_col is not None:
        alts = gps_df[alt_col].ffill().bfill().to_numpy(dtype=float)
        step_vert = np.diff(alts)
        step_3d = np.sqrt(step_horiz ** 2 + step_vert ** 2)
        total_3d_m = float(np.sum(step_3d))
        net_vert_m = float(alts[-1] - alts[0])
        net_3d_m = float(np.sqrt(net_horiz_m ** 2 + net_vert_m ** 2))
    else:
        total_3d_m = None
        net_3d_m = None

    return {
        "available": True,
        "valid_fixes": len(gps_df),
        "total_horiz_m": total_horiz_m,
        "net_horiz_m": net_horiz_m,
        "total_3d_m": total_3d_m,
        "net_3d_m": net_3d_m,
        "alt_col": alt_col,
    }


def detect_drop_event(df: pd.DataFrame) -> dict:
    """
    Determine drop time as the Elapsed_s timestamp when maximum height is achieved.
    Prefers Rel_alt_m, falling back to GPS_rel_alt_m or GPS_alt_m.
    """
    alt_col = None
    for candidate in ("Rel_alt_m", "GPS_rel_alt_m", "GPS_alt_m"):
        if candidate in df.columns and df[candidate].notna().any():
            alt_col = candidate
            break

    if alt_col is None:
        return {"available": False}

    idx_max = df[alt_col].idxmax()
    max_alt = float(df.loc[idx_max, alt_col])
    drop_time = float(df.loc[idx_max, "Elapsed_s"])
    pc_time = str(df.loc[idx_max, "PC_Time"]) if "PC_Time" in df.columns else None

    return {
        "available": True,
        "alt_col": alt_col,
        "max_alt_m": max_alt,
        "drop_time_s": drop_time,
        "pc_time": pc_time,
    }


DROP_WINDOW_T0_S = 5.0


def detect_drop_window(df: pd.DataFrame, drop_info: dict, t0_s: float = DROP_WINDOW_T0_S) -> dict:
    if not drop_info.get("available"):
        return {"available": False}
    after = df[(df.Elapsed_s > drop_info["drop_time_s"]) & df["Atotal_g"].notna()] if "Atotal_g" in df else df.iloc[0:0]
    if after.empty:
        return {"available": False}
    deployment = after.loc[after["Atotal_g"].idxmax(), "Elapsed_s"]
    return {"available": True, "t0_s": t0_s, "drop_time_s": drop_info["drop_time_s"],
            "deployment_time_s": float(deployment), "start_s": float(drop_info["drop_time_s"] - t0_s),
            "end_s": float(deployment + 2 * t0_s)}


def compute_downward_velocity(df: pd.DataFrame, drop_info: dict) -> dict:
    """
    Compute max and average downward velocity after drop time.
    In telemetry, VSpeed_mps > 0 is upward and VSpeed_mps < 0 is downward,
    so downward velocity = -VSpeed_mps.
    """
    if not drop_info.get("available") or "VSpeed_mps" not in df.columns:
        return {"available": False}

    t_drop = drop_info["drop_time_s"]
    # Strictly post-drop samples (or >= t_drop if peak is the final sample)
    post = df[df["Elapsed_s"] > t_drop].copy()
    if len(post) == 0:
        post = df[df["Elapsed_s"] >= t_drop].copy()

    vspeed = post["VSpeed_mps"].dropna()
    if len(vspeed) == 0:
        return {"available": False}

    downward = -vspeed  # Positive values indicate downward speed (m/s)
    max_downward_mps = float(downward.max())
    avg_downward_mps = float(downward.mean())

    # Also compute average over strictly descending samples (VSpeed_mps < 0)
    descending_only = downward[downward > 0]
    avg_descending_only_mps = float(descending_only.mean()) if len(descending_only) > 0 else 0.0

    # Bulk kinematic descent rate: (h_max - h_end) / (t_end - t_drop)
    alt_col = drop_info["alt_col"]
    valid_post_alt = post[["Elapsed_s", alt_col]].dropna()
    if len(valid_post_alt) > 0 and valid_post_alt["Elapsed_s"].iloc[-1] > t_drop:
        dt = float(valid_post_alt["Elapsed_s"].iloc[-1] - t_drop)
        dh = float(drop_info["max_alt_m"] - valid_post_alt[alt_col].iloc[-1])
        bulk_descent_mps = dh / dt
    else:
        bulk_descent_mps = None

    return {
        "available": True,
        "post_drop_samples": len(vspeed),
        "max_downward_mps": max_downward_mps,
        "avg_downward_mps": avg_downward_mps,
        "avg_descending_only_mps": avg_descending_only_mps,
        "bulk_descent_mps": bulk_descent_mps,
    }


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


def estimate_missing_packets(df: pd.DataFrame) -> pd.DataFrame:
    """Estimate each missing packet's time and linearly interpolate telemetry values."""
    rows = df.dropna(subset=["Packet", "Elapsed_s"]).sort_values("Elapsed_s")
    estimates = []
    for (_, left), (_, right) in zip(rows.iloc[:-1].iterrows(), rows.iloc[1:].iterrows()):
        p0, p1 = int(left["Packet"]), int(right["Packet"])
        gap = p1 - p0 - 1
        if gap <= 0 and p0 > 60000 and p1 < 5000:
            gap = (65536 - p0) + p1 - 1
        if gap <= 0:
            continue
        span = float(right["Elapsed_s"] - left["Elapsed_s"])
        for n in range(1, gap + 1):
            fraction = n / (gap + 1)
            point = {"Packet": (p0 + n) % 65536, "Elapsed_s": left["Elapsed_s"] + fraction * span}
            for col in ("Rel_alt_m", "GPS_rel_alt_m", "Lat", "Lon"):
                if col in rows and pd.notna(left.get(col)) and pd.notna(right.get(col)):
                    point[col] = left[col] + fraction * (right[col] - left[col])
            estimates.append(point)
    return pd.DataFrame(estimates)


def plot_packet_loss(df: pd.DataFrame, missing: pd.DataFrame, author_tag: str, out_dir: Path,
                    drop_time_s: float | None = None, deployment_time_s: float | None = None) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    fig, (ax_alt, ax_loc) = plt.subplots(2, 1, figsize=(10, 8), dpi=150)
    for col, label, color in (("Rel_alt_m", "Barometric relative altitude", "#4363d8"),
                               ("GPS_rel_alt_m", "GPS relative altitude", "#f58231")):
        if col in df:
            s = df[["Elapsed_s", col]].dropna()
            ax_alt.plot(s.Elapsed_s, s[col], label=label, color=color)
            if col in missing and missing[col].notna().any():
                ax_alt.scatter(missing.Elapsed_s, missing[col], color="red", s=25, label=f"Estimated lost packets: {label}", zorder=5)
            if drop_time_s is not None:
                marker_y = np.interp(drop_time_s, s.Elapsed_s, s[col])
                ax_alt.scatter(drop_time_s, marker_y, marker="*", color="cyan", edgecolors="black", s=150, label="Max height (drop)", zorder=8)
            if deployment_time_s is not None:
                marker_y = np.interp(deployment_time_s, s.Elapsed_s, s[col])
                ax_alt.scatter(deployment_time_s, marker_y, marker="D", color="magenta", edgecolors="black", s=70, label="Estimated parachute release", zorder=8)
    ax_alt.set(title=f"Packet loss altitude ({author_tag})", ylabel="Altitude (m)")
    ax_alt.grid(True, linestyle="--", alpha=.5)
    if ax_alt.lines or len(ax_alt.collections): ax_alt.legend()
    gps = get_valid_gps_df(df)
    if len(gps): ax_loc.plot(gps.Lon, gps.Lat, color="#555555", alpha=.6, label="Received GNSS trajectory")
    if {"Lat", "Lon"}.issubset(missing.columns):
        m = missing.dropna(subset=["Lat", "Lon"])
        if len(m): ax_loc.scatter(m.Lon, m.Lat, color="red", s=30, label="Estimated lost packet locations", zorder=5)
    if len(gps) and drop_time_s is not None:
        ax_loc.scatter(np.interp(drop_time_s, gps.Elapsed_s, gps.Lon), np.interp(drop_time_s, gps.Elapsed_s, gps.Lat), marker="*", color="cyan", edgecolors="black", s=150, label="Max height (drop)", zorder=8)
    if len(gps) and deployment_time_s is not None:
        ax_loc.scatter(np.interp(deployment_time_s, gps.Elapsed_s, gps.Lon), np.interp(deployment_time_s, gps.Elapsed_s, gps.Lat), marker="D", color="magenta", edgecolors="black", s=70, label="Estimated parachute release", zorder=8)
    ax_loc.set(title="Packet loss location", xlabel="Longitude (deg)", ylabel="Latitude (deg)")
    ax_loc.grid(True, linestyle="--", alpha=.5)
    if ax_loc.lines or len(ax_loc.collections): ax_loc.legend()
    fig.tight_layout()
    fig.savefig(out_dir / "packet_loss_altitude_and_location.png")
    plt.close(fig)


def plot_drop_window(df: pd.DataFrame, missing: pd.DataFrame, author_tag: str, window: dict, out_dir: Path) -> None:
    if not window.get("available"):
        return
    out_dir.mkdir(parents=True, exist_ok=True)
    losses = missing[missing.Elapsed_s.between(window["start_s"], window["end_s"])] if not missing.empty else missing
    (out_dir / "interval.log").write_text(
        f"start_s={window['start_s']:.3f}\ndrop_s={window['drop_time_s']:.3f}\n"
        f"deployment_s={window['deployment_time_s']:.3f}\nend_s={window['end_s']:.3f}\n"
        f"parachute_deployment_delay_s={window['deployment_time_s'] - window['drop_time_s']:.3f}\n"
        f"packets_lost={len(losses)}\n")
    part = df[df.Elapsed_s.between(window["start_s"], window["end_s"])]
    specs = [("IMU", [c for c in ("Ax_g", "Ay_g", "Az_g", "Atotal_g", "Gx_dps", "Gy_dps", "Gz_dps", "Mx_uT", "My_uT", "Mz_uT") if c in df]),
             ("orientation", [c for c in ("Pitch_deg", "Roll_deg", "Heading_deg") if c in df]),
             ("GNSS", [c for c in ("Sats", "GPS_alt_m", "GPS_rel_alt_m", "Rel_alt_m") if c in df]),
             ("vertical_speed", [c for c in ("VSpeed_mps", "Vertical_velocity_mps") if c in df])]
    for folder_name, cols in specs:
        if not cols: continue
        folder = out_dir / folder_name
        folder.mkdir(exist_ok=True)
        grouped = {
            "accelerometer": [c for c in ("Ax_g", "Ay_g", "Az_g") if c in cols],
            "gyroscope": [c for c in ("Gx_dps", "Gy_dps", "Gz_dps") if c in cols],
            "magnetometer": [c for c in ("Mx_uT", "My_uT", "Mz_uT") if c in cols],
        } if folder_name == "IMU" else {}
        grouped_cols = set()
        for group_name, group_cols in grouped.items():
            if not group_cols: continue
            grouped_cols.update(group_cols)
            fig, axes = plt.subplots(len(group_cols), 1, figsize=(10, 3 * len(group_cols)), dpi=150, sharex=True)
            if len(group_cols) == 1: axes = [axes]
            for ax, col in zip(axes, group_cols):
                s = part[["Elapsed_s", col]].dropna()
                ax.plot(s.Elapsed_s, s[col], label=col)
                if not s.empty:
                    maximum, minimum = s[col].max(), s[col].min()
                    ax.axhline(maximum, color="red", linestyle="--", label=f"Max: {maximum:.4g}")
                    ax.axhline(minimum, color="blue", linestyle=":", label=f"Min: {minimum:.4g}")
                ax.axvline(window["drop_time_s"], color="black", linestyle="--", label="Drop")
                ax.axvline(window["deployment_time_s"], color="purple", linestyle=":", label="Parachute deployment")
                ax.set_ylabel(col); ax.grid(True, linestyle="--", alpha=.5); ax.legend()
            axes[0].set_title(f"{group_name.title()} drop window ({author_tag})")
            axes[-1].set_xlabel("Elapsed Time (s)")
            fig.tight_layout(); fig.savefig(folder / f"{group_name}.png"); plt.close(fig)
        for col in cols:
            if col in grouped_cols: continue
            fig, ax = plt.subplots(figsize=(10, 4.5), dpi=150)
            s = part[["Elapsed_s", col]].dropna()
            ax.plot(s.Elapsed_s, s[col], label=col)
            if col == "Atotal_g" and not s.empty:
                maximum, minimum = s[col].max(), s[col].min()
                ax.axhline(maximum, color="red", linestyle="--", label=f"Max: {maximum:.4g} g")
                ax.axhline(minimum, color="blue", linestyle=":", label=f"Min: {minimum:.4g} g")
            if folder_name == "vertical_speed": ax.axhline(0, color="black", linestyle="--", label="0 m/s")
            ax.axvline(window["drop_time_s"], color="black", linestyle="--", label="Drop")
            ax.axvline(window["deployment_time_s"], color="purple", linestyle=":", label="Parachute deployment")
            ax.set(title=f"{col} drop window ({author_tag})", xlabel="Elapsed Time (s)", ylabel=col)
            ax.grid(True, linestyle="--", alpha=.5); ax.legend(); fig.tight_layout()
            fig.savefig(folder / f"{sanitize_filename(col)}.png"); plt.close(fig)
    plot_packet_loss(part, losses, author_tag, out_dir / "packet_loss", window["drop_time_s"], window["deployment_time_s"])


def compute_descent_packet_gap(df: pd.DataFrame, drop_info: dict) -> dict:
    """
    Compute the longest inter-packet time interval (Elapsed_s delta) during descent
    (from drop_time_s onward).
    """
    if not drop_info.get("available") or "Elapsed_s" not in df.columns:
        return {"available": False}

    t_drop = drop_info["drop_time_s"]
    descent = df[df["Elapsed_s"] >= t_drop].dropna(subset=["Elapsed_s"]).copy()
    if len(descent) < 2:
        return {"available": False}

    times = descent["Elapsed_s"].to_numpy(dtype=float)
    deltas = np.diff(times)
    max_idx = int(np.argmax(deltas))

    max_gap_s = float(deltas[max_idx])
    mean_gap_s = float(np.mean(deltas))
    t_start = float(times[max_idx])
    t_end = float(times[max_idx + 1])

    pkt_start = None
    pkt_end = None
    if "Packet" in descent.columns:
        p1 = descent["Packet"].iloc[max_idx]
        p2 = descent["Packet"].iloc[max_idx + 1]
        if pd.notna(p1) and pd.notna(p2):
            pkt_start = int(p1)
            pkt_end = int(p2)

    return {
        "available": True,
        "descent_packets": len(descent),
        "max_gap_s": max_gap_s,
        "mean_gap_s": mean_gap_s,
        "t_start_s": t_start,
        "t_end_s": t_end,
        "pkt_start": pkt_start,
        "pkt_end": pkt_end,
    }

def write_stats_log(df: pd.DataFrame, author_tag: str, drop_info: dict, out_dir: Path) -> None:
    """
    Generate stats.log summarizing:
      - Drop time & max altitude
      - Skip-based packet loss
      - Post-drop max and average downward velocity
      - Total distance moved and net displacement (GPS)
      - IMU extrema (Gx, Gy, Gz, Ax, Ay, Az, |Acc|)
      - GPS satellite count min/max
    """
    lines = [
        f"Telemetry Summary Statistics — {author_tag}",
        "=" * 64,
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

    # 1. Drop Event (Max Height Detection)
    lines.extend(["", "--- Drop Event (Max Height Detection) ---"])
    if drop_info.get("available"):
        lines.append(f"Drop time           : {drop_info['drop_time_s']:.3f} s (Elapsed_s)")
        if drop_info.get("pc_time"):
            lines.append(f"Drop PC timestamp   : {drop_info['pc_time']}")
        lines.append(
            f"Max height achieved : {drop_info['max_alt_m']:.3f} m ({drop_info['alt_col']})"
        )
    else:
        lines.append("Drop time           : N/A (altitude column unavailable)")

    # 2. Downward Velocity (Post-Drop)
    lines.extend(["", "--- Downward Velocity (Post-Drop, t > Drop Time) ---"])
    vel_stats = compute_downward_velocity(df, drop_info)
    if vel_stats.get("available"):
        lines.extend([
            f"Post-drop samples        : {vel_stats['post_drop_samples']}",
            f"Max downward velocity    : {vel_stats['max_downward_mps']:.4f} m/s (min VSpeed_mps = {-vel_stats['max_downward_mps']:.4f} m/s)",
            f"Avg downward velocity    : {vel_stats['avg_downward_mps']:.4f} m/s (mean of -VSpeed_mps after drop)",
            f"Avg descending-only vel  : {vel_stats['avg_descending_only_mps']:.4f} m/s (samples where VSpeed_mps < 0)",
        ])
        if vel_stats["bulk_descent_mps"] is not None:
            lines.append(
                f"Bulk descent rate (dh/dt): {vel_stats['bulk_descent_mps']:.4f} m/s"
            )
    else:
        lines.append("Downward velocity        : N/A (insufficient post-drop VSpeed_mps data)")

    # 3. GPS Distance Moved & Net Displacement
    lines.extend(["", "--- GPS Distance & Displacement ---"])
    gps_motion = compute_gps_motion(df)
    if gps_motion.get("available"):
        lines.extend([
            f"Valid GPS fixes          : {gps_motion['valid_fixes']}",
            f"Total distance moved (2D): {gps_motion['total_horiz_m']:.2f} m (cumulative path length)",
            f"Net displacement (2D)    : {gps_motion['net_horiz_m']:.2f} m (start-to-end straight line)",
        ])
        if gps_motion["total_3d_m"] is not None:
            lines.extend([
                f"Total distance moved (3D): {gps_motion['total_3d_m']:.2f} m (including {gps_motion['alt_col']})",
                f"Net displacement (3D)    : {gps_motion['net_3d_m']:.2f} m (including {gps_motion['alt_col']})",
            ])
    else:
        lines.append(
            f"GPS distance/displacement: N/A (valid GPS fixes: {gps_motion.get('valid_fixes', 0)})"
        )

    # 4. Packet Loss (skip-based)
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

    # 4b. Longest Time Between Packets During Descent
    lines.extend(["", "--- Descent Inter-Packet Gap (t >= Drop Time) ---"])
    gap_stats = compute_descent_packet_gap(df, drop_info)
    if gap_stats.get("available"):
        pkt_span = ""
        if gap_stats["pkt_start"] is not None and gap_stats["pkt_end"] is not None:
            pkt_span = f", Packet #{gap_stats['pkt_start']} -> #{gap_stats['pkt_end']}"
        lines.extend([
            f"Descent packets analyzed : {gap_stats['descent_packets']}",
            f"Longest gap b/w packets  : {gap_stats['max_gap_s']:.3f} s ({gap_stats['t_start_s']:.3f} s -> {gap_stats['t_end_s']:.3f} s{pkt_span})",
            f"Mean gap b/w packets     : {gap_stats['mean_gap_s']:.3f} s",
        ])
    else:
        lines.append("Descent inter-packet gap : N/A (insufficient post-drop packets)")

    # 5. IMU Extrema (Gyroscope, Accelerometer Axes & Acceleration Magnitude)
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

    # 6. GPS Satellites
    lines.extend(["", "--- GPS Satellites ---"])
    if "Sats" in df.columns and df["Sats"].notna().any():
        s_min = int(df["Sats"].min())
        s_max = int(df["Sats"].max())
        lines.append(f"{'Sats':<14}: min = {s_min} | max = {s_max}")
    else:
        lines.append(f"{'Sats':<14}: N/A")

    stats_path = out_dir / "stats.log"
    stats_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def add_drop_marker(ax: plt.Axes, drop_info: dict, add_label: bool = True) -> None:
    """Draw a vertical dashed marker at drop time on any time-series axes."""
    if not drop_info.get("available"):
        return
    t_drop = drop_info["drop_time_s"]
    label = f"Drop ({t_drop:.2f} s)" if add_label else None
    ax.axvline(
        t_drop,
        color="#111111",
        linestyle="--",
        linewidth=1.4,
        alpha=0.85,
        zorder=5,
        label=label,
    )


def plot_single_reading(
    df: pd.DataFrame,
    col: str,
    color: str,
    author_tag: str,
    drop_info: dict,
    out_dir: Path,
) -> None:
    sub = df[["Elapsed_s", col]].dropna()
    if not is_changing(sub[col]):
        return

    fig, ax = plt.subplots(figsize=(10, 4.5), dpi=150)
    ax.plot(sub["Elapsed_s"], sub[col], linewidth=1.6, color=color, label=col)
    if col in {"VSpeed_mps", "Vertical_velocity_mps"}:
        ax.axhline(0, color="black", linestyle="--", linewidth=1, label="0 m/s")
    add_drop_marker(ax, drop_info, add_label=True)

    ax.set_title(f"{col} vs Time ({author_tag})", fontsize=12, fontweight="bold")
    ax.set_xlabel("Elapsed Time (s)", fontsize=10)
    ax.set_ylabel(col, fontsize=10)
    ax.grid(True, linestyle="--", alpha=0.5)
    ax.legend(loc="best", fontsize=9)
    fig.tight_layout()

    fig.savefig(out_dir / f"{sanitize_filename(col)}.png")
    plt.close(fig)


def plot_three_axis_group(
    df: pd.DataFrame,
    group_name: str,
    spec: dict,
    author_tag: str,
    drop_info: dict,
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
    for idx, (ax, col, label, color) in enumerate(zip(axes, cols, spec["labels"], colors)):
        sub = df[["Elapsed_s", col]].dropna()
        ax.plot(sub["Elapsed_s"], sub[col], linewidth=1.5, color=color, label=label)
        add_drop_marker(ax, drop_info, add_label=(idx == 0))
        ax.set_ylabel(label, fontsize=10)
        ax.grid(True, linestyle="--", alpha=0.5)

    axes[0].set_title(f"{spec['title']} vs Time ({author_tag})", fontsize=12, fontweight="bold")
    axes[0].legend(loc="best", fontsize=9)
    axes[-1].set_xlabel("Elapsed Time (s)", fontsize=10)
    fig.tight_layout()

    fig.savefig(out_dir / f"{sanitize_filename(group_name)}.png")
    plt.close(fig)


def plot_altitude_and_temp_comparison(
    df: pd.DataFrame, author_tag: str, drop_info: dict, out_dir: Path
) -> None:
    """
    Compare the two relative altitudes (Rel_alt_m vs GPS_rel_alt_m)
    and the two temperatures (BMP_temp_C vs Temperature_C) in one figure,
    with drop time marked on both panels.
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
    add_drop_marker(ax_alt, drop_info, add_label=True)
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
    add_drop_marker(ax_temp, drop_info, add_label=True)
    ax_temp.set_ylabel("Temperature (°C)", fontsize=10)
    ax_temp.set_xlabel("Elapsed Time (s)", fontsize=10)
    ax_temp.grid(True, linestyle="--", alpha=0.5)
    ax_temp.legend(loc="best", fontsize=9)

    fig.tight_layout()
    fig.savefig(out_dir / "altitude_and_temp_comparison.png")
    plt.close(fig)


def plot_consistency_pair(df: pd.DataFrame, cols: tuple, labels: tuple, title: str, filename: str,
                         author_tag: str, drop_info: dict, out_dir: Path) -> None:
    present = [c for c in cols if c in df]
    if len(present) < 2:
        return
    fig, ax = plt.subplots(figsize=(10, 4.5), dpi=150)
    for col, label in zip(cols, labels):
        s = df[["Elapsed_s", col]].dropna()
        ax.plot(s.Elapsed_s, s[col], label=label)
    add_drop_marker(ax, drop_info)
    ax.set(title=f"{title} consistency ({author_tag})", xlabel="Elapsed Time (s)", ylabel=title)
    ax.grid(True, linestyle="--", alpha=.5)
    ax.legend()
    fig.tight_layout()
    fig.savefig(out_dir / filename)
    plt.close(fig)


def plot_gps_lat_vs_lon(
    df: pd.DataFrame, author_tag: str, drop_info: dict, out_dir: Path
) -> None:
    """
    Plot GPS Latitude vs Longitude colored by Elapsed_s using a colormap
    to show time progression, with Start, End, and Drop Time annotated.
    """
    gps_df = get_valid_gps_df(df)
    if len(gps_df) < 1:
        return

    fig, ax = plt.subplots(figsize=(8.5, 7.0), dpi=150)

    # Faint path line connecting consecutive fixes
    if len(gps_df) >= 2:
        ax.plot(
            gps_df["Lon"],
            gps_df["Lat"],
            color="#555555",
            linewidth=1.0,
            alpha=0.4,
            zorder=2,
        )

    # Scatter colored by Elapsed_s
    sc = ax.scatter(
        gps_df["Lon"],
        gps_df["Lat"],
        c=gps_df["Elapsed_s"],
        cmap="plasma",
        s=42,
        edgecolors="none",
        zorder=3,
    )
    cbar = fig.colorbar(sc, ax=ax, pad=0.02)
    cbar.set_label("Elapsed Time (s)", fontsize=10)

    # Start & End markers
    ax.scatter(
        gps_df["Lon"].iloc[0],
        gps_df["Lat"].iloc[0],
        marker="o",
        s=95,
        facecolors="none",
        edgecolors="#2ca02c",
        linewidths=2.0,
        zorder=5,
        label=f"Start ({gps_df['Elapsed_s'].iloc[0]:.2f} s)",
    )
    ax.scatter(
        gps_df["Lon"].iloc[-1],
        gps_df["Lat"].iloc[-1],
        marker="s",
        s=85,
        facecolors="none",
        edgecolors="#d62728",
        linewidths=2.0,
        zorder=5,
        label=f"End ({gps_df['Elapsed_s'].iloc[-1]:.2f} s)",
    )

    # Drop time marker on the GPS trajectory
    if drop_info.get("available"):
        t_drop = drop_info["drop_time_s"]
        nearest_idx = (gps_df["Elapsed_s"] - t_drop).abs().idxmin()
        drop_lon = gps_df.loc[nearest_idx, "Lon"]
        drop_lat = gps_df.loc[nearest_idx, "Lat"]
        ax.scatter(
            drop_lon,
            drop_lat,
            marker="*",
            s=220,
            color="#00d4ff",
            edgecolors="#111111",
            linewidths=1.2,
            zorder=6,
            label=f"Drop ({t_drop:.2f} s)",
        )

    ax.set_title(f"GPS Trajectory: Latitude vs Longitude ({author_tag})", fontsize=12, fontweight="bold")
    ax.set_xlabel("Longitude (deg)", fontsize=10)
    ax.set_ylabel("Latitude (deg)", fontsize=10)
    ax.ticklabel_format(useOffset=False, style="plain")
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, linestyle="--", alpha=0.5)
    ax.legend(loc="best", fontsize=9)

    fig.tight_layout()
    fig.savefig(out_dir / "gps_lat_vs_lon.png")
    plt.close(fig)


def plot_cross_author_lat_temp(
    df: pd.DataFrame, author_drops: dict, out_dir: Path
) -> None:
    """
    If multiple authors exist in the log, generate a top-level comparison
    of Latitude (Lat) and Temperatures across authors with drop times marked.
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
        color = lat_colors[idx % len(lat_colors)]

        if "Lat" in sub.columns:
            valid_lat = sub[["Elapsed_s", "Lat"]].dropna()
            ax_lat.plot(
                valid_lat["Elapsed_s"],
                valid_lat["Lat"],
                label=f"{tag} Lat",
                color=color,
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

        d_info = author_drops.get(author_id, {})
        if d_info.get("available"):
            t_d = d_info["drop_time_s"]
            ax_lat.axvline(t_d, color=color, linestyle=":", linewidth=1.5, label=f"{tag} Drop ({t_d:.2f} s)")
            ax_temp.axvline(t_d, color=c1, linestyle=":", linewidth=1.5, label=f"{tag} Drop ({t_d:.2f} s)")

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

    author_drops = {}

    for author_id, author_df in df.groupby("Author"):
        author_folder = AUTHOR_LABELS.get(author_id, f"author_{author_id}")
        author_out_dir = base_out_dir / author_folder
        author_out_dir.mkdir(parents=True, exist_ok=True)
        imu_dir = author_out_dir / "IMU"
        localization_dir = author_out_dir / "localization"
        battery_dir = author_out_dir / "battery"
        magnetometer_dir = author_out_dir / "magnetometer"
        orientation_dir = author_out_dir / "orientation"
        temp_dir = author_out_dir / "temp"
        metadata_dir = author_out_dir / "metadata"
        consistency_dir = author_out_dir / "consistency"
        packet_loss_dir = author_out_dir / "packet_loss"
        for folder in (imu_dir, localization_dir, battery_dir, metadata_dir, consistency_dir, packet_loss_dir, magnetometer_dir, orientation_dir, temp_dir):
            folder.mkdir(parents=True, exist_ok=True)

        # Detect drop event (max height timestamp)
        drop_info = detect_drop_event(author_df)
        drop_window = detect_drop_window(author_df, drop_info)
        author_drops[author_id] = drop_info

        # 1. Write stats.log
        write_stats_log(author_df, author_folder, drop_info, author_out_dir)

        # 2. Plot 3-subplot figures for accelerometer and gyroscope
        for group_name, spec in MULTI_AXIS_GROUPS.items():
            plot_three_axis_group(author_df, group_name, spec, author_folder, drop_info, imu_dir)

        # 3. Plot altitude & temperature comparison graph
        plot_consistency_pair(author_df, ("Rel_alt_m", "GPS_rel_alt_m"), ("Barometric", "GNSS"), "Altitude (m)", "altitude_consistency.png", author_folder, drop_info, consistency_dir)
        plot_consistency_pair(author_df, ("BMP_temp_C", "Temperature_C"), ("BMP", "System"), "Temperature (°C)", "temperature_consistency.png", author_folder, drop_info, consistency_dir)

        # 4. Plot GPS Latitude vs Longitude colored by time progression
        plot_gps_lat_vs_lon(author_df, author_folder, drop_info, localization_dir)
        missing_packets = estimate_missing_packets(author_df)
        plot_packet_loss(author_df, missing_packets, author_folder, packet_loss_dir,
                         drop_info.get("drop_time_s") if drop_info.get("available") else None)
        plot_drop_window(author_df, missing_packets, author_folder, drop_window, author_out_dir / "drop_window")

        # 5. Plot individual figures for all other changing numeric readings with distinct colors
        single_cols = [
            c for c in author_df.columns
            if c not in EXCLUDE_COLS and c not in grouped_cols
        ]
        for idx, col in enumerate(single_cols):
            color = get_color_for_col(idx)
            if col in {"Packet", "Cmd_count"}:
                target_dir = metadata_dir
            elif col in {"Battery_V", "Current_mA"}:
                target_dir = battery_dir
            elif col in {"Mx_uT", "My_uT", "Mz_uT"}:
                target_dir = magnetometer_dir
            elif col in {"Pitch_deg", "Roll_deg", "Heading_deg"}:
                target_dir = orientation_dir
            elif col in {"BMP_temp_C", "Temperature_C"}:
                target_dir = temp_dir
            elif col in {"Atotal_g"}:
                target_dir = imu_dir
            elif col in {"Rel_alt_m", "GPS_rel_alt_m", "VSpeed_mps", "Pressure_hPa", "Lat", "Lon", "GPS_alt_m", "HDOP", "Sats"}:
                target_dir = localization_dir
            else:
                target_dir = author_out_dir
            plot_single_reading(author_df, col, color, author_folder, drop_info, target_dir)

        generated = list(author_out_dir.rglob("*.png"))
        print(f"[{author_folder}] Saved stats.log and {len(generated)} plots -> {author_out_dir}")

    # Also generate cross-author comparison if both PocketQube and CanSat are present
    plot_cross_author_lat_temp(df, author_drops, base_out_dir)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Generate per-author time-series plots, GPS track, and stats.log for CanSat telemetry."
    )
    parser.add_argument("csv_file", type=Path, help="Path to the telemetry CSV log file")
    args = parser.parse_args()
    process_log(args.csv_file)


if __name__ == "__main__":
    main()
