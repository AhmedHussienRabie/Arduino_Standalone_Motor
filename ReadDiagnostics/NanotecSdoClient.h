#pragma once

#include "NanotecTransport.h"

namespace nanotec {

// One outstanding expedited SDO request. Call from one execution context.
class SdoClient {
public:
    explicit SdoClient(Transport& transport) : transport_(transport) {}
    bool busy() const;
    bool recoveryRequired() const;
    // Only call after resetting/re-establishing the SDO channel and clearing stale RX.
    void resetAfterRecovery();
    bool read(uint8_t node, uint16_t index, uint8_t sub,
              uint8_t expectedSize, uint32_t now, uint32_t timeoutMs = 250);
    // Write the low 'size' bytes of value (1..4), least-significant byte first.
    // For signed objects, cast the signed value to uint32_t before calling.
    // true means accepted; takeResult() reports acknowledgement or failure.
    // An acknowledgement confirms the download, not completion of motor motion.
    // A timeout does not prove that the server rejected the write. Writes are
    // never retried automatically; recover the channel before sending more SDOs.
    bool write(uint8_t node, uint16_t index, uint8_t sub,
               uint32_t value, uint8_t size, uint32_t now, uint32_t timeoutMs = 250);

    // Returns true only for the response consumed by the outstanding request.
    bool onFrame(const Frame& f);
    void tick(uint32_t now);
    bool takeResult(Result& out);
private:
    static uint32_t littleEndian(const uint8_t* p, uint8_t n);
    void finish(ResultCode c, bool block = false);
    Transport& transport_;
    Result result_{};
    uint32_t started_ = 0;
    uint32_t timeout_ = 0;
    uint32_t writtenValue_ = 0;
    uint8_t expected_ = 0;
    bool pending_ = false;
    bool ready_ = false;
    bool blocked_ = false;
};

} // namespace nanotec
