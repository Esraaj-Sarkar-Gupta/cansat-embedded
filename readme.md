# Plaksha CanSat & PocketQube Embedded Codebase

Primary documentation for the Plaksha CanSat / PocketQube flight software, ESP-NOW radio link, and Ground Control Station (GCS).

> **Note:** Post-flight data processing (`post-process/`) will be documented separately.

---

## 1. Repository Structure

| Directory / File | Status | Description |
| :--- | :--- | :--- |
| [`pocketQube/`](pocketQube/) | **Implemented** | PocketQube flight computer firmware (`author = 1`, ESP-IDF, ESP32-S3). Handles 20 Hz sensor polling, EMA filtering, 4 Hz ESP-NOW telemetry, command parsing, and servo actuation. |
| [`ground-station/`](ground-station/) | **Implemented** | Ground Station ESP32-S3 firmware (ESP-IDF). Bridges ESP-NOW wireless packets to USB-UART (`115200` baud) and computes derived attitude/vertical-speed metrics. |
| [`web/gcs_ui.py`](web/gcs_ui.py) | **Implemented** | Primary Ground Control Station desktop UI (Python, PySide6, QtCharts, pyserial). Displays live KPIs, 12 real-time plots, command uplink, console logs, and CSV logging. |
| [`espnow_base/`](espnow_base/) | **Reference / Demo** | Symmetric two-board ESP-NOW template/demo used as the communication baseline. |
| [`frontend/`](frontend/) | **Legacy Prototype** | Earlier `pywebview` host (`app.py`) targeting `UI/index.html` (`UI/` is empty). Superseded by `web/gcs_ui.py`. |
| `post-process/` | **Out of Scope** | Post-flight telemetry analysis and reporting scripts (to be documented separately). |
| CanSat (`author = 2`) & Camera ESP32-S3 | **Planned** | Protocol and GCS routing support `author = 2` (CanSat) and camera commands, but dedicated firmware projects are not yet in this repository. |

All implemented microcontroller targets use **ESP32-S3** dev boards running **ESP-IDF**.

---

## 2. ESP-NOW Radio Protocol

All wireless communication between vehicles and the ground station uses **ESP-NOW** over Wi-Fi Station (`WIFI_MODE_STA`, `WIFI_STORAGE_RAM`) on **Channel 6** (`ESPNOW_CHANNEL = 6`).

### Wire Envelope & Message Types

Every ESP-NOW frame begins with a common header:
- `magic` (`uint32_t`): `0x45534E57` (`"ESNW"`)
- `version` (`uint8_t`): `1`
- `type` (`uint8_t`, `espnow_message_type_t`):
  - `1` (`ESPNOW_MESSAGE_DISCOVERY`): Peer discovery handshake
  - `2` (`ESPNOW_MESSAGE_COMMAND`): Ground Station → Vehicle command
  - `3` (`ESPNOW_MESSAGE_RESPONSE`): Vehicle → Ground Station command reply / error
  - `4` (`ESPNOW_MESSAGE_TELEMETRY`): Vehicle → Ground Station binary telemetry packet
- `sequence` (`uint32_t`): Monotonic per-stream sequence counter
- `sender_mac` (`uint8_t[6]`): Transmitter STA MAC address (verified against link-layer `src_addr`)

### Peer Discovery & Unicast Routing

1. **PocketQube Broadcasts Discovery:** Every `5000 ms` (`DISCOVERY_PERIOD_MS`), the PocketQube broadcasts an `ESPNOW_MESSAGE_DISCOVERY` frame (`"HELLO"`) to `FF:FF:FF:FF:FF:FF` and pulses its onboard WS2812 RGB LED (GPIO 48).
2. **Ground Station Replies:** On receiving a valid `DISCOVERY` frame, the Ground Station ESP32 registers the sender as an ESP-NOW peer and replies with a unicast `HELLO`.
3. **Unicast Link Established:** Once the PocketQube receives any valid frame, it locks onto that MAC (`espnow_peer_available() == true`) and begins **4 Hz** (`250 ms`) unicast telemetry.
4. **Multi-Vehicle Peer Table on Ground Station:** The Ground Station ESP32 inspects `telemetry.author` (`1` = PocketQube, `2` = CanSat) on incoming telemetry packets and stores `peer_mac[1]` and `peer_mac[2]` so commands addressed to `1,<cmd>` or `2,<cmd>` are unicast to the correct vehicle.

---

## 3. PocketQube Flight Computer (`pocketQube/`)

### Hardware Interfaces

| Peripheral / Bus | Interface | Pins / Address | Configuration |
| :--- | :--- | :--- | :--- |
| **I2C Master Bus** | `I2C_NUM_0` | SDA: `GPIO 8`, SCL: `GPIO 9` | `400 kHz` fast mode (`i2c_bus.c`) |
| **MPU-6500 (IMU)** | I2C | `0x68` (`MPU6500_ADDR_LOW`) | ±16 g accel (`2048 LSB/g`), ±2000 °/s gyro (`16.4 LSB/(°/s)`), 100-sample stationary calibration |
| **BMP280 (Baro/Temp)** | I2C | `0x76` (fallback `0x77`) | Zeroed to ground reference pressure at boot and on `calibrate` |
| **QMC5883L (Magnetometer)** | I2C | `0x0D` | ±2 G range (`12.0 LSB/mG`), outputs milligauss |
| **Foxeer M10Q (GNSS)** | `UART_NUM_1` | TX: `GPIO 17`, RX: `GPIO 18` | `115200` baud background NMEA parser (`gnss_nmea.c`) |
| **Boom Release Servo** | LEDC PWM | `GPIO 5` | `1000–2000 µs` (`0–180°`), cuts PWM idle current after travel (`servo_release()`) |
| **Status LED** | RMT / WS2812 | `GPIO 48` | Pulses blue (`80 ms`) on discovery broadcast |

### Sensor Polling & Filtering (`sensors.c`)

A dedicated FreeRTOS task (`sensors_poll`, priority 5) polls all sensors at **20 Hz** (`SENSORS_SAMPLE_PERIOD_MS = 50 ms`)—5× faster than the 4 Hz telemetry rate:
1. Acquires `s_i2c_lock` and reads MPU-6500, BMP280, and QMC5883L in one synchronized pass.
2. Fetches the latest parsed GNSS fix from `gnss_nmea_get()`.
3. Applies **Exponential Moving Average (EMA)** low-pass filtering:
   - IMU (accel, gyro, temp): `alpha = 0.25` (~1.0 Hz cutoff)
   - Barometer (altitude, temp, pressure): `alpha = 0.15` (~0.55 Hz cutoff)
   - Magnetometer (X, Y, Z): `alpha = 0.25` (~1.0 Hz cutoff)
4. Commits the snapshot atomically under `s_data_mutex`.

When `sensors_populate_telemetry()` builds a packet:
- In **Flight Mode (`OP_MODE_FLIGHT = 0`)**, `pressure_pa` and `altitude_m` come from the BMP280.
- In **Simulation Mode (`OP_MODE_SIM = 1`)**, once a `simp` value has been received (`sim_pressure_valid`), `pressure_pa` is overridden with `cmd->sim_pressure_pa` and `altitude_m` is computed via `bmp280_pressure_to_altitude()`.

### Telemetry Packet Format (`telemetry_data_t`)

Instead of comma-separated ASCII over radio, telemetry is transmitted as a packed binary struct (`espnow_telemetry_packet_t`, compile-time checked via `_Static_assert` to fit within the 250-byte `ESP_NOW_MAX_DATA_LEN` limit).

Shared identically between `pocketQube/main/espnow.h` and `ground-station/main/espnow.h`:

| Group | Fields & Types | Notes |
| :--- | :--- | :--- |
| **Metadata** | `team_id` (`uint16_t`), `author` (`uint8_t`), `op_mode` (`uint8_t`), `type` (`uint8_t`), `packet_token` (`uint32_t`), `timestamp_ms` (`uint32_t`), `cmd_count` (`uint16_t`), `cmd_echo` (`char[32]`) | Radio layer sets `team_id = 123` (placeholder), `author = 1`, `type = 0`, `packet_token = sequence`. `timestamp_ms` uses `esp_timer_get_time() / 1000`. `cmd_echo` initializes to `"None"` and replaces commas with spaces. |
| **Environment / Power** | `altitude_m` (`float`), `temperature_c` (`float`), `pressure_pa` (`uint32_t`), `battery_voltage` (`float`), `battery_current_ma` (`float`) | `battery_voltage` / `battery_current_ma` are reserved in the packet (ADC sampling not yet wired in `sensors.c`). |
| **GNSS** | `gnss_hour`, `gnss_min`, `gnss_sec` (`uint8_t`), `gnss_alt_m` (`float`), `gps_lat`, `gps_long` (`double`), `gnss_sats` (`uint8_t`) | Uses `double` for lat/lon to preserve precision. |
| **IMU** | `imu_gx`, `imu_gy`, `imu_gz` (`float`, °/s), `imu_ax`, `imu_ay`, `imu_az` (`float`, m/s²) | Bias-calibrated and EMA-filtered. |
| **Magnetometer** | `mag_x`, `mag_y`, `mag_z` (`float`, mG) | Converted to µT (`* 0.1`) on the Ground Station. |
| **Solar / Mechanisms** | `solar_1_v`, `solar_2_v` (`float`), `mech_state` (`uint8_t`) | `mech_state` bits: `0` = SP1, `1` = SP2, `2` = boom deployed, `3` = camera recording. |
| **Stabilization** | `stab_enabled` (`uint8_t`), `stab_angle_deg` (`float`), `stab_error_deg` (`float`) | `stab_enabled` defaults to `1` (on). |
| **Science** | `science[4]` (`float[4]`) | Placeholder for science payload fields. |

---

## 4. Command Architecture

### Uplink Framing

1. **PC → Ground Station ESP32 (USB-UART, `115200` baud):**
   `<recipient>,<command>\n`
   where `<recipient>` is `1` (PocketQube) or `2` (CanSat), e.g. `1,ping` or `1,simp 101325`.
2. **Ground Station ESP32 → Vehicle (ESP-NOW):**
   Strips `<recipient>,` and sends `<command>` in an `espnow_message_t` with `type = ESPNOW_MESSAGE_COMMAND`.
3. **Vehicle Processing (`pocketQube/main/command_parser.c`):**
   - Increments `cmd_count` and updates `cmd_echo` on every received command (even rejected ones).
   - Validates command syntax, simulation mode prerequisites, and run-once constraints (`once_mask`).
   - Sends an immediate `ESPNOW_MESSAGE_RESPONSE` reply.
   - Slow operations (calibration, boom deployment) set a bit in `pending_actions`, which `app_main()` executes after sending the initial `ACK` and then follows up with a completion response.

### Implemented Commands (`COMMANDS[]`)

| Command | Mode / Constraint | Immediate Reply | Follow-up / Action |
| :--- | :--- | :--- | :--- |
| `ping` | Any | `Pong` | Connectivity check |
| `sim enable` | Any | `ACK` | Arms simulation mode (`sim_enabled = true`) |
| `sim activate` | Requires `sim enable` | `Simulation Activated` (or `Simulation not enabled!`) | Sets `op_mode = OP_MODE_SIM`, clears `sim_pressure_valid` |
| `sim disable` | Any | `ACK: Simulation Deactivated.` | Returns to `OP_MODE_FLIGHT` |
| `simp <pa>` | `OP_MODE_SIM` only (`1..120000` Pa) | `ACK: <pa>` (or `ERR: ...`) | Overrides barometric pressure & altitude in telemetry |
| `calibrate <all\|pocketcube>` | Any | `ACK` (or `ERR: unknown calibrate target`) | Re-calibrates MPU-6500 & zeroes BMP280, then sends `CAL DONE` |
| `mec deploy solar_panel_1` | Run-once | `ACK: Deploying solar panel one...` | Sets `ACTION_DEPLOY_SOLAR_1` |
| `mec deploy solar_panel_2` | Run-once | `ACK: Deploying solar panel two...` | Sets `ACTION_DEPLOY_SOLAR_2` |
| `mec deploy boom` | Run-once | `ACK: Deploying magnetometer boom...` | Drives servo on GPIO 5 to `90°` for `600 ms`, releases PWM, sets `mech_state` bit 2, sends `BOOM DEPLOYED` |
| `cam start` | Run-once | `ACK: Starting camera recording...` | Sets `ACTION_CAM_START` |
| `cam rotate <deg>` | `-360..360` | `ACK: Rotating camera angle by <+deg>` | Sets `ACTION_CAM_ROTATE` |
| `cam record start` | Any | `ACK: Starting video recording...` | Sets `ACTION_CAM_RECORD_START` |
| `cam record stop` | Any | `ACK: Stopping video recording...` | Sets `ACTION_CAM_RECORD_STOP` |
| `cam stabilization <on\|off>` | Any | `ACK: Camera stabilization <on\|off>` | Updates `cam_stabilization` (on by default) |

Re-issuing a run-once command returns `"This command can only be run once!"` (`CMD_ERR_RAN_ONCE`).

---

## 5. Ground Station (`ground-station/` & `web/gcs_ui.py`)

The Ground Station is split into two cooperating layers: an **ESP32-S3 USB radio bridge** and a **Python desktop dashboard**.

### How It Works

1. **Ground Station ESP32-S3 (`ground-station/main/main.c`):**
   - Listens on ESP-NOW for telemetry, responses, and discovery frames, and on `UART_NUM_0` (`115200` baud) for `<recipient>,<command>\n` lines from the PC.
   - **On-board derived calculations (`emit_telemetry`):** For each incoming `telemetry_data_t`, the Ground Station ESP32 computes:
     - **Vertical speed (`VSpeed_mps`)**: Altitude delta over `dt` (`0.05 s < dt < 2.0 s`), smoothed with an EMA filter (`alpha = 0.15`).
     - **Normalized acceleration (`Ax_g`, `Ay_g`, `Az_g`, `Atotal_g`)**: Converts `m/s²` to `g` (`÷ 9.80665`) and computes total magnitude.
     - **Attitude (`Roll_deg`, `Pitch_deg`)**: Derived from accelerometer gravity vector (`atan2f`).
     - **Heading (`Heading_deg`)**: Tilt-uncompensated azimuth from magnetometer (`atan2f(-mag_y, mag_x)`, wrapped `0–360°`).
     - **Unit conversions**: Pressure `Pa → hPa` (`÷ 100`), Magnetometer `mG → µT` (`× 0.1`).
   - **ESP32 → PC Serial Protocol:**
     - **Telemetry lines** (single-line `Key:Value` CSV starting with `Rel_alt_m:`):
       `Rel_alt_m`, `GPS_rel_alt_m`, `VSpeed_mps`, `Pressure_hPa`, `BMP_temp_C`, `Battery_V`, `Current_mA`, `Ax_g`, `Ay_g`, `Az_g`, `Atotal_g`, `Gx_dps`, `Gy_dps`, `Gz_dps`, `Roll_deg`, `Pitch_deg`, `Heading_deg`, `Mx_uT`, `My_uT`, `Mz_uT`, `Sats`, `Lat`, `Lon`, `GPS_alt_m`, `HDOP`, `Temperature_C`, `Packet`, `Mode`, `Cmd_count`, `Author`.
     - **Status / Command lines:** Prefixed with `INFO:`, `TX:`, `REPLY:`, or `ERROR:` (responses starting with `ERR:` or `This command can only` are promoted to `ERROR:`).

2. **Python Ground Control Station (`web/gcs_ui.py`):**
   - Runs a background `QThread` (`SerialWorker`) that reads lines from `pyserial` (or generates synthetic 4 Hz descent data in **Sim 4Hz** mode for offline UI testing) and emits Qt signals to the main window.
   - Writes every valid telemetry packet to a timestamped CSV file (`telemetry_YYYYMMDD_HHMMSS.csv`) regardless of the active visual plot filter.

### What the Ground Station UI Presents

`web/gcs_ui.py` renders a single-page dark-theme dashboard (`PocketQube & CanSat Ground Control Station`) organized into four bands:

1. **Top Toolbar:**
   - Serial `Port` selector, `Baud` selector (`115200`, `921600`, `57600`), `Refresh`, `Connect` / `Disconnect`, and `Sim 4Hz` (synthetic telemetry test mode).
   - `Filter` dropdown (`All Vehicles`, `PocketQube (1)`, `CanSat (2)`) — filters the live KPIs and plots (clears plots on switch).
   - `Start CSV Log` / `Stop CSV Log` (auto-starts when connecting to live serial), `Logs Folder` button, `Reset Session` (clears plots, KPIs, console, resets elapsed clock, and rotates CSV log if active), plus live log row count and connection status.

2. **KPI Summary Strip (8 Live Cards):**
   - `VEHICLE / MODE` (`PocketQube` / `CanSat` | `FLIGHT` / `SIM`)
   - `PKT / CMDS` (packet number and `Cmd_count`)
   - `ALT / VSPEED` (`m` and `m/s`)
   - `PRESS / TEMP` (`hPa` and `°C`)
   - `BATT (V / mA)` (`V` and `mA`)
   - `ROLL / PITCH / HDG` (degrees)
   - `GNSS (SATS / ALT)` (satellite count and GPS altitude)
   - `LAT / LON` (5-decimal-place coordinates)

3. **3×4 Real-Time Plot Matrix (12 Scrolling Charts, 120-Point Window):**
   - **Row 1 (Environment):** `Altitude (Baro vs GPS)`, `Vertical Speed`, `Pressure`, `Temperature`
   - **Row 2 (Inertial / Magnetic):** `Attitude (R / P / H)`, `Gyroscope`, `Acceleration`, `Magnetometer`
   - **Row 3 (Power & Position):** `Battery Voltage`, `Battery Current`, `GNSS Latitude`, `GNSS Longitude`

4. **Bottom Dock (Command Uplink & Console):**
   - **Command Uplink:** Recipient selector (`1 (PocketQube)` / `2 (CanSat)`), quick-action buttons (`Ping`, `Sim Enable`, `Sim Activate`, `Sim Disable`, `Calibrate`, `Deploy SP1`, `Deploy SP2`, `Deploy Boom`, `Cam Start`), and a custom command input box (`Send` or Enter, e.g., `simp 101325`, `cam rotate +90`).
   - **Ground Station Console:** Color-coded scrolling log (`ERROR:` in red, `REPLY:` in green, `TX:` in blue, `INFO:` / system messages in slate/amber).

### Running the Ground Station UI

```bash
pip install PySide6 pyserial
python web/gcs_ui.py
```

Connect the Ground Station ESP32-S3 over USB, select its serial port, and click **Connect** (at `115200` baud).

---

## 6. Remaining Requirements & Planned Work

- **NVS Persistence:** Persist `packet_token`, mission elapsed time (`timestamp_ms`), and `once_mask` across processor resets.
- **Power & Solar Telemetry:** Wire ADC channels in `pocketQube/main/sensors.c` for `battery_voltage`, `battery_current_ma`, `solar_1_v`, and `solar_2_v`.
- **Additional Actuators:** Implement servo/burn-wire handlers in `pocketQube/main/main.c` for `ACTION_DEPLOY_SOLAR_1` and `ACTION_DEPLOY_SOLAR_2` (currently only `ACTION_DEPLOY_BOOM` is wired to hardware).
- **CanSat (`author = 2`) & Camera ESP32-S3:** Implement CanSat firmware (4 Hz telemetry dropping to 1 Hz after PocketQube deployment, `mec deploy qube`) and Camera ESP32-S3 video/stabilization link.
- **CSV Log Path Alignment:** Note that `web/gcs_ui.py` currently creates logs under `post_process/data/` (underscore), while the repository's post-processing folder is `post-process/data/` (hyphen).
