# PSI Avionics

The POSTECH PSI rocket uses a dual-core Arduino Portenta H7. The M7 handles
sensors, state estimation, tail fins and parachute deployment. The M4 records
telemetry to SD and onboard QSPI flash and transmits it to the ground station
over XBee.

## 2026 year-end launch · November 27

[Flight recordings and checksums](ground-station/logs/2026%20연말발사/README.md)
· [Firmware](flight-computer/README.md) · [Ground station](ground-station/README.md)
· [August NURA recordings](ground-station/logs/2026%20NURA/)

This is a reconstruction from the November 26 Team5 package. The sole
functional change is the tail-fin mode default from **BENCH** to **FLIGHT**.
The SD and QSPI recordings identify FLIGHT. They contain no build hash that
would establish an exact match to the firmware flown. The repository keeps
the original recordings separately from this reconstruction.

For a first look, open **OPEN LOG** in the ground station and select
`ground-station/logs/2026 연말발사/sd/flight_006.bin`. It contains 40,661
sensor frames and 4,791 events. Playback works without a board or radio.

## Repository layout

```text
flight-computer/
  src/m7/       Flight control and state estimation
  src/m4/       SD logging and XBee telemetry
  src/shared/   Telemetry and inter-core packet definitions
  lib/          Firmware libraries, including the UKF and modified BMP3XX driver
  src/qspi_service/  Standalone QSPI export service
  docs/         IMU configuration
  legacy/       Original single-core firmware
ground-station/
  Groundstation.py         Ground station with map and log replay
  README.md               Ground station setup and operating guide
  binlog_20261122.py       SD and QSPI decoder
  qspi_service.py          USB export client
  fetch_basemap.py         Offline basemap downloader
  logs/                   Recorded flight data
```

## Build the firmware

Install PlatformIO through VS Code or Python, then build both cores from the
repository root:

```bash
python -m pip install platformio
pio run -d flight-computer
```

The default targets are `portenta_h7_m4_qspi` and `portenta_h7_m7_estimates`.
PlatformIO pins ST STM32 19.5.0, Arduino Mbed 4.5.0 and SdFat 2.3.1. Keep the
bundled BMP3XX driver for its nonblocking reads. See the
[firmware guide](flight-computer/README.md) for the build layout and recording
formats. A successful build does not verify hardware behavior.

## Run the ground station

From the repository root:

```bash
cd ground-station
python -m pip install -r requirements.txt
python Groundstation.py
```

Select the XBee serial port and click **CONNECT**. The app uses **115200 baud**
and starts recording automatically. Check the **REC** indicator; recordings
are saved as a telemetry CSV and an event TXT file under `ground-station/logs/`.
**STOP LOG** ends recording, and **START LOG** opens another session.

Use **PLOT CONTROL** to select graphs and **FOLLOW** to keep the flight path
in view. **OPEN LOG** replays SD or QSPI BIN files and telemetry CSV files
after disconnecting the serial port. Replay supports pause, speed selection,
and seeking through the flight.

The [ground station guide](ground-station/README.md) explains the displays,
sensor status, recording formats, and replay controls.

The map opens as a grid when no basemap is installed. Download imagery before
going to the launch site:

```bash
python fetch_basemap.py site1  # 고흥만 항공센터
python fetch_basemap.py site2  # POSTECH 풍동동
```

For another location:

```bash
python fetch_basemap.py mysite --lat 34.61 --lon 127.21 --label "예비 발사장"
```

Maps are saved in `basemaps/` and work offline after download. Restart the app
after downloading and select the site from **MAP**. Downloaded maps and the
tile cache are excluded from Git.

## Legacy firmware

The original single-core project is kept in
[`flight-computer/legacy/`](flight-computer/legacy/README.md), with its original
source, libraries, and build configuration. It builds separately from the
current firmware and uses an older telemetry format.
