#pragma once
#include <stdint.h>

#define GET_BIT(REG, BIT)     (((REG) >> (BIT)) & 1U)
#define SET_BIT(REG, BIT)     ((REG) |= (1UL << (BIT)))
#define RESET_BIT(REG, BIT)   ((REG) &= ~(1UL << (BIT)))
#define TOGGLE_BIT(REG, BIT)  ((REG) ^= (1UL << (BIT)))

namespace nanotec {

// CAN frames and transport
// --------------------------------------------------
struct Frame {
    uint16_t id;
    uint8_t dlc;
    uint8_t data[8];
};

inline bool isEmcy(const Frame& f) { return f.id >= 0x81 && f.id <= 0xFF && f.dlc == 8; }
inline bool isHeartbeat(const Frame& f) { return f.id >= 0x701 && f.id <= 0x77F && f.dlc == 1; }

// SDO results
// --------------------------------------------------
enum class ResultCode : uint8_t { Ok, Timeout, Abort, Unsupported, BadReply, TxError };
enum class SdoOperation : uint8_t { Read, Write };
struct Result {
    ResultCode code;
    uint8_t node;
    uint16_t index;
    uint8_t sub;
    uint8_t size;
    uint32_t value;
    uint32_t abortCode;
    // On a successful write, size/value describe the transmitted payload,
    // not a readback. On failure they remain zero. Read is zero for compatibility
    // with existing seven-field aggregate initialization.
    SdoOperation operation;
    int32_t signedValue() const {
        if (size == 0 || size > 4) return 0;
        const uint64_t modulus = uint64_t(1) << (8 * size);
        const uint64_t raw = value & (modulus - 1);
        return static_cast<int32_t>(raw >= modulus / 2 ?
            static_cast<int64_t>(raw) - static_cast<int64_t>(modulus) :
            static_cast<int64_t>(raw));
    }
};
// ==================================================
// Diagnostic data structures
// ==================================================

struct ErrorInfo
{
    uint8_t ErrorNumber;
    uint8_t ErrorClass;
    uint16_t ErrorCode;

    const char* NumberDescription;
    const char* CodeDescription;
};
struct EmergencyInfo
{
    uint8_t NodeID;
    uint16_t ErrorCode;
    uint8_t ErrorRegister;
    uint8_t ErrorNumber;

    uint8_t AdditionalData[4];

    const char* CodeDescription;
    const char* NumberDescription;
};
// Heartbeat/boot-up diagnostics describe NMT communication states,
// not the CiA 402 motor states reported by the statusword.
struct HeartbeatInfo {
    uint8_t NodeID;
    uint8_t NmtState;
    const char* StateDescription;
};
// CiA 402 drive modes
enum class Mode : int8_t
{
        Auto_setup                  = -2,
        Clock_direction             = -1,
        No_mode                     = 0,
        Profile_position            = 1,
        Velocity                    = 2,
        Profile_velocity            = 3,
        Profile_torque              = 4,
        Homing                      = 6,
        Interpolated_position       = 7,
        Cyclic_synchronous_position = 8,
        Cyclic_synchronous_velocity = 9,
        Cyclic_synchronous_torque   = 10
};
} // namespace nanotec
