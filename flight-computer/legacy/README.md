# Legacy firmware

This is the original single-core Portenta H7 firmware from
[commit 6df6d0e](https://github.com/postech-psi/Avionics/tree/6df6d0e4ed5a65a6c21af55266a050eb3e845649).
The source, libraries, and PlatformIO configuration are kept as they were.

Build it from the repository root:

```bash
pio run -d flight-computer/legacy -e portenta_h7_m7
```

This is a separate PlatformIO project. Building `flight-computer/` does not
include the legacy sources or libraries. Its platform dependency remains
unpinned, as in the original configuration.

The current ground station expects a newer telemetry packet. The
[original receiver](https://github.com/postech-psi/Avionics/tree/6df6d0e4ed5a65a6c21af55266a050eb3e845649/ground-station)
uses the same packet format as the single-core firmware.

The [pre-migration snapshot](https://github.com/postech-psi/Avionics/tree/bf886d3fdf9ce5f6c942f77473f1054d3aca02a5)
preserves newer ground-station files and flight logs. The firmware and receiver
in that snapshot use different packet formats.
