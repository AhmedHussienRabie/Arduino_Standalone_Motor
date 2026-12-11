#include "NanotecSdoClient.h"

namespace nanotec {

bool SdoClient::busy() const { return pending_ || ready_; }

bool SdoClient::recoveryRequired() const { return blocked_; }

void SdoClient::resetAfterRecovery() { if (!pending_ && !ready_) blocked_ = false; }

bool SdoClient::read(uint8_t node, uint16_t index, uint8_t sub,
              uint8_t expectedSize, uint32_t now, uint32_t timeoutMs) {
    if (busy() || blocked_ || node == 0 || node > 127 ||
        expectedSize == 0 || expectedSize > 4 || timeoutMs == 0) return false;
    result_ = Result{ResultCode::Ok, node, index, sub, 0, 0, 0, SdoOperation::Read};
    expected_ = expectedSize;
    started_ = now;
    timeout_ = timeoutMs;
    Frame f{};
    f.id = static_cast<uint16_t>(0x600 + node);
    f.dlc = 8;
    f.data[0] = 0x40;
    f.data[1] = static_cast<uint8_t>(index);
    f.data[2] = static_cast<uint8_t>(index >> 8);
    f.data[3] = sub;
    pending_ = true;
    if (!transport_.send(f)) finish(ResultCode::TxError, true);
    return true; // accepted; takeResult() reports outcome, including TX failure
}

bool SdoClient::write(uint8_t node, uint16_t index, uint8_t sub,
               uint32_t value, uint8_t size, uint32_t now, uint32_t timeoutMs) {
    if (busy() || blocked_ || node == 0 || node > 127 ||
        size == 0 || size > 4 || timeoutMs == 0) return false;

    result_ = Result{ResultCode::Ok, node, index, sub, 0, 0, 0, SdoOperation::Write};
    expected_ = size;
    started_ = now;
    timeout_ = timeoutMs;

    Frame f{};
    f.id = static_cast<uint16_t>(0x600 + node);
    f.dlc = 8;
    // Manual pp. 98-99: 2Fh, 2Bh, 27h, 23h for 1, 2, 3, 4 bytes.
    f.data[0] = static_cast<uint8_t>(0x23 | ((4 - size) << 2));
    f.data[1] = static_cast<uint8_t>(index);
    f.data[2] = static_cast<uint8_t>(index >> 8);
    f.data[3] = sub;
    for (uint8_t i = 0; i < size; ++i)
        f.data[4 + i] = static_cast<uint8_t>(value >> (8 * i));
    writtenValue_ = littleEndian(f.data + 4, size);

    pending_ = true;
    if (!transport_.send(f)) finish(ResultCode::TxError, true);
    return true;
}

bool SdoClient::onFrame(const Frame& f) {
    if (!pending_ || f.id != 0x580 + result_.node || f.dlc < 4) return false;
    const uint16_t index = uint16_t(f.data[1]) | (uint16_t(f.data[2]) << 8);
    if (index != result_.index || f.data[3] != result_.sub) return false;
    if (f.dlc != 8) { finish(ResultCode::BadReply, true); return true; }
    const uint8_t cmd = f.data[0];
    if (cmd == 0x80) {
        result_.abortCode = littleEndian(f.data + 4, 4);
        finish(ResultCode::Abort); return true;
    }
    if (result_.operation == SdoOperation::Write) {
        if (cmd != 0x60) {
            finish(ResultCode::BadReply, true);
            return true;
        }
        result_.size = expected_;
        result_.value = writtenValue_;
        finish(ResultCode::Ok);
        return true;
    }
    // 0x4F, 0x4B, 0x47, 0x43: expedited upload with indicated size.
    if ((cmd & 0xF3) != 0x43) {
        // Segmented uploads and size-unspecified responses are deliberately unsupported.
        finish(ResultCode::Unsupported, true); return true;
    }
    const uint8_t size = 4 - ((cmd >> 2) & 3);
    if (size != expected_) { finish(ResultCode::BadReply, true); return true; }
    result_.size = size;
    result_.value = littleEndian(f.data + 4, size);
    finish(ResultCode::Ok); return true;
}

void SdoClient::tick(uint32_t now) {
    if (pending_ && uint32_t(now - started_) >= timeout_) finish(ResultCode::Timeout, true);
}

bool SdoClient::takeResult(Result& out) {
    if (!ready_) return false;
    out = result_;
    ready_ = false;
    return true;
}

uint32_t SdoClient::littleEndian(const uint8_t* p, uint8_t n) {
    uint32_t v = 0;
    for (uint8_t i = 0; i < n; ++i) v |= uint32_t(p[i]) << (8 * i);
    return v;
}

void SdoClient::finish(ResultCode c, bool block) {
    result_.code = c;
    pending_ = false;
    ready_ = true;
    blocked_ |= block;
}

} // namespace nanotec
