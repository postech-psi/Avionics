# POSTECH PSI Avionics

**Flight software and ground systems for the POSTECH PSI rocket program**

The avionics system estimates vehicle motion, controls the tail fins, commands
parachute deployment, and records the flight. A dual-core Arduino Portenta H7
performs these functions onboard. The ground station displays live telemetry
and replays the onboard records after recovery.

[System architecture](#system-architecture) · [Flight archive](#flight-archive) · [Replay a flight](#replay-a-flight) · [Build the firmware](#build-the-firmware) · [Software reference](#software-reference)

## Start on a new computer

On Windows with 64-bit Python 3.13 installed, double-click **start.cmd**.
On other desktops with Python, venv and OpenGL support, run **python3 start.py**
from the repository root. The launcher installs the ground station packages in
`ground-station/.venv` on the first run. Keep the internet connection available
during setup. Later runs reuse the environment and can start offline.

| From the repository root | Result |
|---|---|
| `python start.py` | Open the ground station. No board or radio is needed for replay. |
| `python start.py --check` | Load the UI offscreen, verify the archived files and read the replay frames. |
| `python start.py --build` | Set up PlatformIO in `flight-computer/.venv` and compile both cores without uploading. The first build needs internet access. |

For a short replay, choose **OPEN LOG** and select
[`qspi_001.bin`](ground-station/logs/20261126_qspi_bench/qspi_001.bin)
from the [November 26 bench test](ground-station/logs/20261126_qspi_bench/README.md).
For the November 27 flight use [Flight 006](#replay-a-flight). The grid works
offline immediately. Optional [satellite imagery](ground-station/README.md#prepare-offline-maps)
is stored locally on each computer.

## System architecture

```mermaid
flowchart LR
    S["IMU · Barometer · GNSS"] --> M7
    subgraph H7["Portenta H7"]
        M7["M7<br/>Estimation and control"] -->|RPC| M4["M4<br/>Recording and telemetry"]
    end
    M7 --> A["Fin and parachute servos"]
    M4 --> SD["SD card<br/>PSILOG v1"]
    M4 --> Q["QSPI flash<br/>PSILOG v2"]
    M4 -->|XBee| GS["Ground station"]
    SD -.->|Replay| GS
    Q -.->|Replay| GS
```

### Flight computer

The **M7** runs the flight loop at 100 Hz. An unscented Kalman filter (UKF)
combines vertical acceleration from the inertial measurement unit (IMU) with
barometric altitude to estimate height above the launch reference and vertical
velocity. The GNSS receiver supplies position data for ground tracking and
recovery.

The **M4** receives sensor frames and event messages from the M7 over the
inter-core RPC interface. It writes the full sensor stream to the SD card
and transmits one of every four sensor frames over XBee. Onboard QSPI flash
uses a separate recording queue and can start and stop independently of the
SD session.

### Ground station

The ground station displays attitude, trajectory, altitude, vertical velocity,
and sensor health. It saves received telemetry and event messages in separate
files. After recovery, the team can use the onboard records to examine intervals
when radio reception was intermittent.

| Data source | Nominal sample rate | Primary use |
|---|---:|---|
| SD card | 100 Hz | Reconstruct the sequence of sensor measurements and flight events |
| QSPI flash | 100 Hz while recording | Cross-check the SD record over the common time interval |
| XBee downlink | 25 Hz | Review the telemetry available to the ground crew |

## Flight archive

| Flight | Software snapshot | Flight records |
|---|---|---|
| 27 Nov 2026 · Year-end launch | [2026-year-end-launch](https://github.com/postech-psi/Avionics/tree/2026-year-end-launch) | [SD, QSPI, ground telemetry, and checksums](ground-station/logs/2026%20연말발사/README.md) |
| 09 Aug 2026 · NURA | [2026-nura](https://github.com/postech-psi/Avionics/tree/2026-nura) | [Ground telemetry and test logs](ground-station/logs/2026%20NURA/) |

**Configuration history.** The November snapshot reconstructs the flight
configuration from the 26 November Team5 source package. The only functional
change was the tail-fin mode default from `BENCH` to `FLIGHT`. Both onboard
records identify `FLIGHT`. The August entry points to the NURA source snapshot
committed in September. Neither tag establishes a byte-for-byte match with
the firmware flown.

## Replay a flight

Open the ground station with the [launcher](#start-on-a-new-computer).
To use an existing Python environment instead, run these commands from the repository root.

```bash
python -m pip install -r ground-station/requirements.txt
python ground-station/Groundstation.py
```

1. Leave the serial port disconnected and select **OPEN LOG**.
2. Open [`flight_006.bin`](ground-station/logs/2026%20연말발사/sd/flight_006.bin) in `ground-station/logs/2026 연말발사/sd/`.
3. In **PLOT CONTROL**, select altitude and vertical velocity. Use the playback slider to examine the interval between `LAUNCH` and `DEPLOY`.

### Flight 006 · Event chronology

The [SD event log](ground-station/logs/2026%20연말발사/sd/flight_006.txt) records
the following state transitions on the M7 mission clock. The second time
column uses the onboard launch declaration as its reference.

| Flight state | Mission time (s) | Time from launch declaration (s) |
|---|---:|---:|
| `PRELAUNCH` | 0.000 | −162.955 |
| `LAUNCH` | 162.955 | 0.000 |
| `DEPLOY` | 170.256 | +7.301 |
| `LANDED` | 224.135 | +61.180 |

The M7 entered `DEPLOY` **7.301 s** after it declared launch. Establishing
when the canopy opened requires an independent observation. To compare
recordings, align common events on the mission clock. The three data sources
have different start times and sample counts.

## Build the firmware

Run PlatformIO from the repository root. This command builds both cores
without uploading firmware to the board.

```bash
python -m pip install platformio
pio run -d flight-computer
```

| Default build environment | Function |
|---|---|
| `portenta_h7_m7_estimates` | Flight software with additional estimator outputs for postflight analysis |
| `portenta_h7_m4_qspi` | SD and QSPI recording, inter-core communication, and XBee telemetry |

The [PlatformIO configuration](flight-computer/platformio.ini) specifies the
platform, framework, and library versions. Build products appear under
`flight-computer/.pio/build/<environment>/`. The [single-core firmware](flight-computer/legacy/README.md)
has a separate build configuration.

## Software reference

| Subsystem | Source and documentation |
|---|---|
| Flight computer | [Firmware guide](flight-computer/README.md) · [M7 flight loop](flight-computer/src/m7/main_m7.cpp) · [Estimator comparisons](flight-computer/src/m7/estimates/) |
| Data handling | [M4 recorder](flight-computer/src/m4/main_m4.cpp) · [Packet definitions](flight-computer/src/shared/) |
| Ground station | [Operator guide](ground-station/README.md) · [Application](ground-station/Groundstation.py) · [Offline maps](ground-station/README.md#prepare-offline-maps) |
| Data recovery | [Binary log decoder](ground-station/binlog_20261122.py) · [USB client](ground-station/qspi_service.py) · [Onboard export service](flight-computer/src/qspi_service/) |

Start new work from `main`. Submit changes through a pull request and include
the verification results. Use the [flight tags](https://github.com/postech-psi/Avionics/tags)
to retrieve a mission snapshot.
