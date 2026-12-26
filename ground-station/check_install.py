"""Exercise a new install without a display, serial connection or basemap."""
import hashlib
import os
from pathlib import Path

os.environ["QT_QPA_PLATFORM"] = "offscreen"

import Groundstation as gs
from binlog_20261122 import DecodeStats, records

BASE = Path(__file__).resolve().parent
LOGS = BASE / "logs"
FLIGHT = LOGS / "2026 연말발사"
BENCH = LOGS / "20261126_qspi_bench"


def check_files(folder):
    for line in (folder / "SHA256SUMS").read_text(encoding="utf-8").splitlines():
        expected, name = line.split(maxsplit=1)
        if hashlib.sha256((folder / name).read_bytes()).hexdigest() != expected:
            raise ValueError(f"Checksum mismatch: {name}")


def main():
    for folder in (FLIGHT, BENCH):
        check_files(folder)

    app = gs.QtWidgets.QApplication([])
    gs.MAPS_ENABLED = False
    window = gs.GroundStationWindow()
    try:
        if gs.QtGui.QImage(str(BASE / "PSI Logo.png")).isNull():
            raise ValueError("Missing or unreadable PSI Logo.png")
        print("Ground station, models, logo and recording checksums OK")
        for path, expected in [
            (BENCH / "qspi_001.bin", 1442),
            (BENCH / "qspi_002.bin", 460),
            (BENCH / "log_20261126_035148.csv", 4243),
            (FLIGHT / "sd/flight_006.bin", 40661),
            (FLIGHT / "qspi/qspi_002_readback_20261127.bin", 15991),
            (LOGS / "2026 NURA/log_20260809_112737.csv", 7226),
        ]:
            count = len(gs.read_log_frames(path))
            if count != expected:
                raise ValueError(f"{path.name}: expected {expected} frames, got {count}")
            print(f"{path.name}: {count} frames")
        # Session zero has only events, so it cannot be replayed in the GUI.
        stats = DecodeStats()
        for _ in records((BENCH / "qspi_000.bin").read_bytes(), stats):
            pass
        if stats.events != 202 or stats.samples or stats.skipped_bytes:
            raise ValueError(f"Unexpected event-only recording: {stats}")
        print("qspi_000.bin: 202 events")
    finally:
        window.close()
        app.quit()


if __name__ == "__main__":
    main()
