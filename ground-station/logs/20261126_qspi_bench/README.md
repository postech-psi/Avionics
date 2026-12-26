# Portenta H7 QSPI bench test, 2026-11-26 KST

The mounted avionics recorded real sensor data to onboard QSPI. Ground Station on COM8 sent start and stop commands over XBee. The aircraft reported a clean stop for each session. The actuator outputs were disabled in the temporary M7 sensor-test build.

The generic M4 target leaves its default QSPI pins unassigned. The [Portenta H7 volume driver](../../../flight-computer/src/shared/qspi_volume.h) now supplies the board's six onboard NOR pins explicitly. The test used an earlier M4 build with this pin fix. This was a bench session, separate from the November 27 flight. After a full power cycle, Ground Station received QSPI IDLE.

## Files read back from flash

| Local BIN | Bytes | Sensor samples | Events | Sensor time span | Close |
|---|---:|---:|---:|---:|---|
| [qspi_000.bin](qspi_000.bin) | 12,375 | 0 | 202 | — | Manual |
| [qspi_001.bin](qspi_001.bin) | 151,045 | 1,442 | 178 | 14.41 s | Manual |
| [qspi_002.bin](qspi_002.bin) | 48,350 | 460 | 56 | 4.59 s | Manual |

Two USB exports of each file matched byte for byte. The PSILOG v2 decoder skipped zero bytes. Every file had a manual-stop footer with zero reported drops. Session 0 began while the sensors were initializing. It saved events while QSPI showed ARMED. In sessions 1 and 2, timestamps increase monotonically at about 100 Hz, and every sample reports fresh IMU and barometer data. Recorded barometer values range from 1016.817 to 1016.870 hPa. The largest gap between sensor timestamps within either session was 11 ms. Acceleration changed between 1,888 of 1,900 consecutive sample pairs. Pressure values changed 964 times and held the same value for at most four consecutive samples. The XBee link sends one frame in four, so the Ground Station display sees about 25 Hz while the BIN captures about 100 Hz. During session 1 the aircraft reported SD ERROR while QSPI continued to sync samples.

Both sessions have zero GNSS coordinates and no finite apogee estimate or reserved fit-quality value. Session 1 also contains 38 samples without a finite UKF vertical velocity. The CRC check confirms that those field values match the bytes recorded onboard.

The three original BINs and the [ground recording](log_20261126_035148.csv)
with its [event log](log_20261126_035148.txt) are included in this checkout.
Use **OPEN LOG** to replay sessions 1 and 2 or the 4,243-frame ground recording.
Session 0 has only events. Run `python start.py --check` from the repository
root to check all five files against [SHA256SUMS](SHA256SUMS).

The following optional command exports a BIN alongside its source file.

```powershell
python ground-station/binlog_20261122.py ground-station/logs/20261126_qspi_bench/qspi_001.bin
```

## Flash cleanup and recovery scope

After export and verification, the three session files were deleted from the claimed LittleFS volume. The volume mounted after a reset and listed zero sessions. The temporary USB archive service was replaced with the M7 sensor-test image.

An earlier synthetic bench session recovered 125 CRC-valid samples after a forced MCU reset. This live sensor recording test used clean stops. Recovery from an abrupt loss of board power during live recording remains unverified. See the [current flight computer documentation](../../../flight-computer/README.md).
