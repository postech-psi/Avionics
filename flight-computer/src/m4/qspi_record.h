#pragma once

#include "ipc_receiver.h"
#include "sd_log_format_20261122.h"

namespace qspi {
constexpr uint8_t fileHeader[] = {'P', 'S', 'I', 'L', 'O', 'G', 2, 0};
constexpr uint8_t ipcRawRecord = 3;
constexpr size_t rawHeader = 9;
constexpr size_t maxPayload = rawHeader + ipc::maxFrameBytes;

struct Record {
    uint8_t kind;
    uint16_t len;
    uint8_t payload[maxPayload];
};

inline void putLe32(uint8_t* dest, uint32_t value) {
    for (unsigned i = 0; i < 4; ++i) dest[i] = uint8_t(value >> (8 * i));
}
} // namespace qspi
