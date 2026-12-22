#pragma once
#include <FsLib/FsLib.h>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>

// These must be build flags for SdFat's .cpp files as well as this header.
static_assert(USE_BLOCK_DEVICE_INTERFACE == 1, "SdFat needs the SDMMC block interface");
static_assert(SDFAT_FILE_TYPE == 3, "Enable both FAT32 and exFAT");

namespace sdstorage {

// Keep Portenta's existing synchronous SDMMCBlockDevice and PCB pins. SdFat
// addresses 512-byte sectors; Mbed addresses bytes. No SPI or format operation.
// Only setup and then the single SD writer thread may access this adapter.
template<class Device>
class SdmmcAdapter final : public FsBlockDeviceInterface {
public:
    explicit SdmmcAdapter(Device& device) : device_(device) {}

    bool begin() {
        if (ready_) return true;
        error_ = device_.init();
        if (error_) return false;
        const uint64_t bytes = device_.size();
        if (device_.get_read_size() != sectorBytes ||
            device_.get_program_size() != sectorBytes || !bytes ||
            bytes % sectorBytes || bytes / sectorBytes > std::numeric_limits<Sector_t>::max()) {
            error_ = -5100; // Unsupported block geometry, not a format request.
            device_.deinit();
            return false;
        }
        sectors_ = static_cast<Sector_t>(bytes / sectorBytes);
        ready_ = true;
        return true;
    }

    void end() override {
        if (ready_) device_.deinit();
        ready_ = false;
    }
    bool isBusy() override { return false; } // Calls below complete synchronously.
    Sector_t sectorCount() override { return sectors_; }
    int lastError() const { return error_; } // Sticky first I/O failure.
    uint64_t capacityBytes() const { return uint64_t(sectors_) * sectorBytes; }

    bool syncDevice() override {
        return ready_ ? result(device_.sync()) : result(-5101);
    }
    bool readSector(Sector_t sector, uint8_t* dst) override {
        return readSectors(sector, dst, 1);
    }
    bool writeSector(Sector_t sector, const uint8_t* src) override {
        return writeSectors(sector, src, 1);
    }
    bool readSectors(Sector_t sector, uint8_t* dst, size_t count) override {
        if (!dst || !validRange(sector, count)) return result(-5101);
        if ((reinterpret_cast<uintptr_t>(dst) & 3u) == 0)
            return result(device_.read(dst, uint64_t(sector) * sectorBytes, count * sectorBytes));
        // SDMMCBlockDevice casts buffers to uint32_t*. Stage unaligned caller
        // buffers rather than imposing undocumented alignment on BIN records.
        for (size_t i = 0; i < count; ++i) {
            if (!result(device_.read(scratch_, (uint64_t(sector) + i) * sectorBytes, sectorBytes)))
                return false;
            std::memcpy(dst + i * sectorBytes, scratch_, sectorBytes);
        }
        return true;
    }
    bool writeSectors(Sector_t sector, const uint8_t* src, size_t count) override {
        if (!src || !validRange(sector, count)) return result(-5101);
        if ((reinterpret_cast<uintptr_t>(src) & 3u) == 0)
            return result(device_.program(src, uint64_t(sector) * sectorBytes, count * sectorBytes));
        for (size_t i = 0; i < count; ++i) {
            std::memcpy(scratch_, src + i * sectorBytes, sectorBytes);
            if (!result(device_.program(scratch_, (uint64_t(sector) + i) * sectorBytes, sectorBytes)))
                return false;
        }
        return true;
    }

private:
    static constexpr size_t sectorBytes = 512;
    bool validRange(Sector_t sector, size_t count) const {
        return ready_ && count && sector < sectors_ &&
               count <= uint64_t(sectors_) - sector &&
               count <= std::numeric_limits<size_t>::max() / sectorBytes;
    }
    bool result(int error) {
        if (error && !error_) error_ = error;
        return error == 0;
    }
    Device& device_;
    Sector_t sectors_ = 0;
    int error_ = 0;
    bool ready_ = false;
    alignas(32) uint8_t scratch_[sectorBytes];
};

// Accept an MBR partition or a directly formatted volume (superfloppy).
// Filesystem detection reads existing sectors; it never formats the card.
inline bool mountVolume(FsVolume& volume, FsBlockDevice* device) {
    for (uint8_t partition = 1; partition <= 4; ++partition)
        if (volume.begin(device, true, partition)) return true;
    return volume.begin(device, true, 0, 0);
}

// Preserve session numbering across old CSV/TXT and BIN recordings. O_EXCL
// protects every existing file, including an empty file from a failed boot.
template<class Adapter>
int openNextSession(FsVolume& volume, FsFile& file, Adapter& device, const char*& phase) {
    constexpr const char* extensions[] = {"csv", "txt", "bin"};
    char path[24];
    for (int i = 0; i < 1000; ++i) {
        bool used = false;
        phase = "session_scan";
        for (const char* extension : extensions) {
            snprintf(path, sizeof(path), "flight_%03d.%s", i, extension);
            const bool exists = volume.exists(path);
            if (device.lastError()) return -1;
            if (exists) { used = true; break; }
        }
        if (used) continue;
        snprintf(path, sizeof(path), "flight_%03d.bin", i);
        phase = "open";
        if (!file.open(&volume, path, O_RDWR | O_CREAT | O_EXCL)) return -1;
        if (device.lastError() || file.fileSize() != 0) { file.close(); return -1; }
        return i;
    }
    phase = "session_full";
    return -1;
}

} // namespace sdstorage
