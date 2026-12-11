#include "NanotecMotor.h"

namespace nanotec {

bool Motor::IsModeSupported(uint32_t SupportedModes,Mode mode) {
    int8_t value = static_cast<int8_t>(mode);

    if (value < 1 || value > 10 || value == 5)
        return false;

    return GET_BIT(SupportedModes, value - 1);
}

const char* Motor::decodeMode(int32_t mode) {
    switch (mode) {
        case -2: return "Auto Setup";
        case -1: return "Clock-direction";
        case 0: return "No mode assigned";
        case 1: return "Profile Position";
        case 2: return "Velocity";
        case 3: return "Profile Velocity";
        case 4: return "Profile Torque";
        case 5: return "Reserved";
        case 6: return "Homing";
        case 7: return "Interpolated Position";
        case 8: return "Cyclic Synchronous Position";
        case 9: return "Cyclic Synchronous Velocity";
        case 10: return "Cyclic Synchronous Torque";
        default: return "Unknown mode";
    }
}

Motor::State Motor::decodeStatusword(uint16_t statusword) {
    if ((statusword & 0x004F) == 0x0000)
        return State::Not_ready_to_switch_on;

    else if ((statusword & 0x004F) == 0x0040)
        return State::Switch_on_disabled;

    else if ((statusword & 0x006F) == 0x0021)
        return State::Ready_to_switch_on;

    else if ((statusword & 0x006F) == 0x0023)
        return State::Switched_on;

    else if ((statusword & 0x006F) == 0x0027)
        return State::Operation_enabled;

    else if ((statusword & 0x006F) == 0x0007)
        return State::Quick_stop_active;

    else if ((statusword & 0x004F) == 0x000F)
        return State::Fault_reaction_active;

    else if ((statusword & 0x004F) == 0x0008)
        return State::Fault;

    else
        return State::unknown_state;
}

const char* Motor::GetStateName(State state) {
    switch (state)
    {
        case State::Not_ready_to_switch_on:
            return "Not ready to switch on";

        case State::Switch_on_disabled:
            return "Switch on disabled";

        case State::Ready_to_switch_on:
            return "Ready to switch on";

        case State::Switched_on:
            return "Switched on";

        case State::Operation_enabled:
            return "Operation enabled";

        case State::Quick_stop_active:
            return "Quick stop active";

        case State::Fault_reaction_active:
            return "Fault reaction active";

        case State::Fault:
            return "Fault";

        default:
            return "Unknown state";
    }
}

bool Motor::IsGeneralError(uint8_t ErrorRegister) { return GET_BIT(ErrorRegister, 0); }

bool Motor::IsCurrentError(uint8_t ErrorRegister) { return GET_BIT(ErrorRegister, 1); }

bool Motor::IsVoltageError(uint8_t ErrorRegister) { return GET_BIT(ErrorRegister, 2); }

bool Motor::IsTemperatureError(uint8_t ErrorRegister) { return GET_BIT(ErrorRegister, 3); }

bool Motor::IsCommunicationError(uint8_t ErrorRegister) { return GET_BIT(ErrorRegister, 4); }

bool Motor::IsProfileError(uint8_t ErrorRegister) { return GET_BIT(ErrorRegister, 5); }

bool Motor::IsManfactureError(uint8_t ErrorRegister) { return GET_BIT(ErrorRegister, 7); }

const char* Motor::DecodeErrorNumber(uint8_t ErrorNumber) {
    switch (ErrorNumber)
    {
        case 0:
            return "Watchdog reset";

        case 1:
            return "Input voltage too high";

        case 2:
            return "Output current too high";

        case 3:
            return "Input voltage too low";

        case 4:
            return "Fieldbus error";

        case 6:
            return "NMT node guarding timeout";

        case 7:
            return "Sensor 1 error";

        case 8:
            return "Sensor 2 error";

        case 9:
            return "Sensor 3 error";

        case 10:
            return "Warning: Positive limit switch exceeded";

        case 11:
            return "Warning: Negative limit switch exceeded";

        case 12:
            return "Overtemperature error";

        case 13:
            return "Following error";

        case 14:
            return "Warning: Nonvolatile memory full";

        case 15:
            return "Motor blocked";

        case 16:
            return "Warning: Nonvolatile memory damaged";

        case 17:
            return "PDO timeout";

        case 18:
            return "Sensor n error (n > 3)";

        case 19:
            return "PDO not processed due to length error";

        case 20:
            return "PDO length exceeded";

        case 21:
            return "Warning: Restart required due to memory issue";

        case 22:
            return "Rated current must be set";

        case 23:
            return "Incorrect motor or encoder parameters";

        case 24:
            return "Motor current too high, adjust PI parameters";

        case 25:
            return "Internal software error";

        case 26:
            return "Current too high at digital output";

        case 27:
            return "Unexpected SYNC length";

        case 30:
            return "Speed monitoring: Slippage error too large";

        case 32:
            return "Internal error: Voltage correction factor missing";

        case 40:
            return "Warning: Ballast resistor thermally overloaded";

        case 41:
            return "EtherCAT Sync Manager Watchdog";

        case 46:
            return "Interlock error";

        case 48:
            return "NMT status set to stopped";

        default:
            return "Unknown error number";
    }
}

const char* Motor::DecodeErrorCode(uint16_t ErrorCode) {
    switch (ErrorCode)
    {
        case 0x0000:
            return "No error code";

        case 0x1000:
            return "General error";

        case 0x2300:
            return "Output current too high";

        case 0x3100:
            return "Overvoltage or undervoltage";

        case 0x4200:
            return "Controller temperature error";

        case 0x5440:
            return "Interlock error";

        case 0x6010:
            return "Watchdog reset";

        case 0x6100:
            return "Internal software error";

        case 0x6320:
            return "Rated current must be set";

        case 0x7113:
            return "Warning: Ballast resistor overloaded";

        case 0x7121:
            return "Motor blocked";

        case 0x7200:
            return "Voltage correction factor missing";

        case 0x7305:
            return "Sensor 1 faulty";

        case 0x7306:
            return "Sensor 2 faulty";

        case 0x7307:
            return "Sensor n faulty (n > 2)";

        case 0x7600:
            return "Warning: Nonvolatile memory full or corrupt";

        case 0x8100:
            return "Fieldbus monitoring error";

        case 0x8130:
            return "Life Guard or Heartbeat error";

        case 0x8200:
            return "PDO timeout";

        case 0x8210:
            return "PDO length error";

        case 0x8220:
            return "PDO length exceeded";

        case 0x8240:
            return "Unexpected SYNC length";

        case 0x8400:
            return "Slippage error too large";

        case 0x8611:
            return "Following error too large";

        case 0x8612:
            return "Limit switch exceeded";

        default:
            return "Unknown error code";
    }
}

ErrorInfo Motor::DecodeErrorField(uint32_t ErrorField) {
    ErrorInfo info{};

    info.ErrorNumber =
        static_cast<uint8_t>((ErrorField >> 24) & 0xFF);

    info.ErrorClass =
        static_cast<uint8_t>((ErrorField >> 16) & 0xFF);

    info.ErrorCode =
        static_cast<uint16_t>(ErrorField & 0xFFFF);

    info.NumberDescription =
        DecodeErrorNumber(info.ErrorNumber);

    info.CodeDescription =
        DecodeErrorCode(info.ErrorCode);

    return info;
}

bool Motor::DecodeHeartbeatMessage(const Frame& f, HeartbeatInfo& info) {
    if (!isHeartbeat(f)) return false;

    info.NodeID = static_cast<uint8_t>(f.id - 0x700);
    info.NmtState = f.data[0];
    switch (info.NmtState) {
        case 0x00: info.StateDescription = "Boot-up"; break;
        case 0x04: info.StateDescription = "Stopped"; break;
        case 0x05: info.StateDescription = "Operational"; break;
        case 0x7F: info.StateDescription = "Pre-operational"; break;
        default: info.StateDescription = "Unknown NMT state"; break;
    }
    return true;
}

bool Motor::DecodeEmergencyMessage(const Frame& f, EmergencyInfo& info) {
    // Check whether the frame is an EMCY message.
    if (!isEmcy(f))
        return false;

    // Extract the motor Node ID.
    info.NodeID = static_cast<uint8_t>(f.id - 0x080);

    // Extract the 16-bit Error Code.
    info.ErrorCode = uint16_t(f.data[0]) |
                    (uint16_t(f.data[1]) << 8);

    // Extract the Error Register.
    info.ErrorRegister = f.data[2];

    // Extract the Nanotec Error Number.
    info.ErrorNumber = f.data[3];

    // Preserve remaining bytes.
    for (uint8_t i = 0; i < 4; i++)
    {
        info.AdditionalData[i] = f.data[i + 4];
    }

    // Decode the error descriptions.
    info.CodeDescription =
        DecodeErrorCode(info.ErrorCode);

    if (info.ErrorCode == 0x0000)
    {
        info.NumberDescription = "Error reset notification";
    }
    else
    {
        info.NumberDescription =
            DecodeErrorNumber(info.ErrorNumber);
    }

    return true;
}

} // namespace nanotec
