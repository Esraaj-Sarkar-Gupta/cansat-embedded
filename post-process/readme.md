# Telemetry Post-Processing (`post_process.py`)

[`post_process.py`](post_process.py) is an offline analysis and plotting script for CSV telemetry logs recorded by the Ground Control Station ([`web/gcs_ui.py`](../web/gcs_ui.py)). For a given telemetry CSV, it cleans and splits the data by vehicle (`Author`), detects key flight events (drop and parachute deployment), computes flight and link-quality statistics, interpolates lost packets, and exports structured PNG plots and log files.

---

## 1. Usage & Input Handling

```bash
python3 post_process.py <path/to/telemetry_YYYYMMDD_HHMMSS.csv>
```

**Dependencies:** `numpy`, `pandas`, `matplotlib` (uses the headless `Agg` backend).

### Ingestion & Cleaning (`process_log`)
1. Reads the CSV with `pd.read_csv(..., on_bad_lines="skip")` so truncated final lines caused by sudden power loss or mid-write disconnects are safely ignored.
2. Requires `Elapsed_s` and `Author` columns.
3. Coerces all columns except `PC_Time` to numeric (`errors="coerce"`), drops rows missing `Elapsed_s` or `Author`, casts `Author` to `int`, and sorts chronologically by `Elapsed_s`.
4. Groups rows by `Author` (`1` → `author_1_PocketQube`, `2` → `author_2_CanSat`, or `author_<id>`).

---

## 2. Generated Outputs

For an input file `<dir>/<stem>.csv`, all outputs are written under `<dir>/<stem>/`:

```text
<stem>/
├── cross_author_lat_temp_comparison.png        # Only if >= 2 authors exist in the CSV
└── author_1_PocketQube/                        # (and/or author_2_CanSat/)
    ├── stats.log                               # Full flight, velocity, GPS, packet-loss, and IMU summary
    ├── IMU/
    │   ├── accelerometer.png                   # 3-panel stacked plot: Ax_g, Ay_g, Az_g
    │   ├── gyroscope.png                       # 3-panel stacked plot: Gx_dps, Gy_dps, Gz_dps
    │   └── Atotal_g.png                        # Total acceleration magnitude
    ├── localization/
    │   ├── gps_lat_vs_lon.png                  # 2D ground track colored by Elapsed_s (Start, End, Drop)
    │   ├── Rel_alt_m.png                       # Barometric relative altitude
    │   ├── GPS_rel_alt_m.png                   # GNSS relative altitude
    │   ├── GPS_alt_m.png                       # GNSS MSL altitude
    │   ├── VSpeed_mps.png                      # Vertical speed (with 0 m/s reference line)
    │   ├── Pressure_hPa.png                    # Barometric pressure
    │   ├── Lat.png, Lon.png, Sats.png, HDOP.png
    ├── orientation/
    │   ├── Roll_deg.png, Pitch_deg.png, Heading_deg.png
    ├── magnetometer/
    │   ├── Mx_uT.png, My_uT.png, Mz_uT.png
    ├── temp/
    │   ├── BMP_temp_C.png, Temperature_C.png
    ├── battery/
    │   ├── Battery_V.png, Current_mA.png       # Generated only if values change across the log
    ├── metadata/
    │   ├── Packet.png, Cmd_count.png
    ├── consistency/
    │   ├── altitude_consistency.png            # Rel_alt_m vs GPS_rel_alt_m
    │   └── temperature_consistency.png         # BMP_temp_C vs Temperature_C
    ├── packet_loss/
    │   └── packet_loss_altitude_and_location.png
    └── drop_window/
        ├── interval.log                        # Window bounds, deployment time, delay, lost packets
        ├── IMU/                                # accelerometer.png, gyroscope.png, magnetometer.png, Atotal_g.png
        ├── orientation/                        # Pitch_deg.png, Roll_deg.png, Heading_deg.png
        ├── GNSS/                               # Sats.png, GPS_alt_m.png, GPS_rel_alt_m.png, Rel_alt_m.png
        ├── vertical_speed/                     # VSpeed_mps.png
        └── packet_loss/
            └── packet_loss_altitude_and_location.png
```

> **Static-channel filtering (`is_changing`):** Individual time-series plots (and 3-axis groups) are only generated if the column has at least 2 non-NaN samples and `max - min > 1e-9`. Unwired/constant channels (e.g., `Battery_V` or `HDOP` when fixed at `0`) are automatically skipped.

### `stats.log` Contents
`write_stats_log()` writes a plain-text summary containing:
1. **Log Span & Rate:** Total rows, `Elapsed_s` start/end, total duration, and average sample rate (Hz).
2. **Drop Event:** `drop_time_s`, `PC_Time` at drop, and `max_alt_m` (with source column).
3. **Post-Drop Downward Velocity:** Sample count, max downward speed, mean downward speed, mean descending-only speed, and bulk `dh/dt` descent rate.
4. **GPS Distance & Displacement:** Valid fix count, 2D cumulative path length, 2D net displacement, 3D cumulative path length, and 3D net displacement.
5. **Packet Loss:** First/last sequence numbers, unique packets, duplicates, counter resets, skipped packets, expected total transmitted, packet loss percentage, skip event count, largest single skip, and the first 10 skip intervals (`p1->p2 (missed g)`).
6. **Descent Inter-Packet Gap:** Number of descent packets, longest time gap (`s`) between consecutive packets during descent (with timestamps and packet numbers), and mean inter-packet gap.
7. **IMU Extrema:** Min and max for `Gx_dps`, `Gy_dps`, `Gz_dps`, `Ax_g`, `Ay_g`, `Az_g`, `Atotal_g`, and calculated `|Acc|_calc = sqrt(Ax^2 + Ay^2 + Az^2)`.
8. **GPS Satellites:** Min and max `Sats`.

---

## 3. Core Algorithms & Logic

### Fall / Drop Detection (`detect_drop_event`)
- **Altitude source priority:** Selects the first available column with non-NaN data in the order `Rel_alt_m` → `GPS_rel_alt_m` → `GPS_alt_m`.
- **Logic:** Finds the row index `idx_max = df[alt_col].idxmax()` where maximum altitude is reached.
- **Output:** Records `max_alt_m`, `drop_time_s` (`Elapsed_s` at `idx_max`), and `pc_time`. Every full-flight time-series plot marks this timestamp with a vertical black dashed line (`Drop`).

### Parachute Deployment & Drop Window (`detect_drop_window`, `plot_drop_window`)
- **Parachute deployment detection:** Filters the log strictly after drop (`Elapsed_s > drop_time_s`) where `Atotal_g` is non-NaN, and identifies the deployment shock as the timestamp of peak total acceleration:
  $$\text{deployment\_time\_s} = \text{Elapsed\_s}\big[\arg\max_{t > t_{\text{drop}}} \text{Atotal\_g}(t)\big]$$
- **Window bounds:** Extracts a focused window around the release event using `DROP_WINDOW_T0_S = 5.0` s:
  - `start_s = drop_time_s - 5.0`
  - `end_s = deployment_time_s + 10.0` (`2 * t0_s`)
- **Outputs:**
  - Writes `drop_window/interval.log` with `start_s`, `drop_s`, `deployment_s`, `end_s`, `parachute_deployment_delay_s = deployment_s - drop_s`, and `packets_lost` within that window.
  - Generates zoomed plots in `drop_window/` (`IMU`, `orientation`, `GNSS`, `vertical_speed`, `packet_loss`) with vertical markers for both **Drop** (black dashed) and **Parachute deployment** (purple dotted), plus horizontal min/max lines on IMU and `Atotal_g` plots.

### Velocity Averaging (`compute_downward_velocity`)
In telemetry, `VSpeed_mps > 0` indicates ascent and `VSpeed_mps < 0` indicates descent, so downward speed is defined as `downward = -VSpeed_mps`. Using samples strictly after `drop_time_s` (`Elapsed_s > t_drop`, falling back to `>= t_drop` if the peak is the final row), it computes four metrics:
1. **`max_downward_mps`:** `max(-VSpeed_mps)` across all post-drop samples.
2. **`avg_downward_mps`:** Arithmetic mean of `-VSpeed_mps` across all post-drop samples (including any brief upward gusts or bounce).
3. **`avg_descending_only_mps`:** Arithmetic mean of `-VSpeed_mps` restricted to strictly descending samples (`VSpeed_mps < 0`), or `0.0` if none exist.
4. **`bulk_descent_mps`:** Overall kinematic descent rate from peak altitude to the final valid altitude sample:
   $$\text{bulk\_descent\_mps} = \frac{h_{\max} - h_{\text{end}}}{t_{\text{end}} - t_{\text{drop}}}$$

### Packet Loss & Missing-Packet Interpolation (`compute_packet_loss`, `estimate_missing_packets`)
- **Sequence skip counting (`compute_packet_loss`):** Iterates through consecutive `Packet` integers (`diff = curr_p - prev_p`):
  - `diff == 1`: Normal sequential packet.
  - `diff > 1`: Adds `diff - 1` to `skipped_packets`, increments `skip_events`, and records `(prev_p, curr_p, gap)`.
  - `diff == 0`: Increments `duplicates`.
  - `diff < 0`: If `prev_p > 60000` and `curr_p < 5000`, treats it as a 16-bit counter wraparound (`gap = (65536 - prev_p) + curr_p - 1`); otherwise increments `resets`.
  - Computes `unique_received = received_rows - duplicates`, `total_transmitted = unique_received + skipped_packets`, and `loss_pct = (skipped_packets / total_transmitted) * 100`.
- **Missing-packet interpolation (`estimate_missing_packets`):** For every detected gap of `gap` packets between adjacent received rows `(left, right)`, synthesizes `n = 1..gap` points using linear fraction `n / (gap + 1)` to estimate `Elapsed_s`, `Rel_alt_m`, `GPS_rel_alt_m`, `Lat`, and `Lon`. These estimated points are plotted as red scatter markers in `packet_loss_altitude_and_location.png` (and in `drop_window/packet_loss/`).
- **Descent inter-packet gap (`compute_descent_packet_gap`):** Analyzes `np.diff(Elapsed_s)` for all packets with `Elapsed_s >= drop_time_s` to report the longest blackout duration (`max_gap_s`), its start/end times and packet IDs, and the mean inter-packet interval (`mean_gap_s`).

### GPS Filtering & Motion (`get_valid_gps_df`, `haversine_m`, `compute_gps_motion`)
- **Valid fix filter (`get_valid_gps_df`):** Excludes rows with `NaN` coordinates or `(0, 0)` no-fix placeholders (`|Lat| < 1e-6` and `|Lon| < 1e-6`). If any rows report `Sats > 0`, also requires `Sats > 0`.
- **Distance & displacement (`compute_gps_motion`):** Uses the spherical Haversine formula ($R_{\text{earth}} = 6{,}371{,}000\text{ m}$) on consecutive valid fixes:
  - **2D Total Distance:** Sum of step-by-step Haversine distances.
  - **2D Net Displacement:** Straight-line Haversine distance from the first valid fix to the last valid fix.
  - **3D Total Distance & Net Displacement:** Combines horizontal Haversine distances with vertical steps $\Delta h$ from the first available altitude column (`Rel_alt_m` → `GPS_rel_alt_m` → `GPS_alt_m`, forward/back-filled over valid GPS rows) via $\sqrt{d_{\text{horiz}}^2 + \Delta h^2}$.
