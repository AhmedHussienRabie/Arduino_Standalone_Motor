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

class Transport {
public:
    virtual bool send(const Frame& frame) = 0;
    virtual ~Transport() = default;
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
// Asynchronous SDO client
// --------------------------------------------------
// One outstanding expedited SDO upload or download on the entire bus.
// Call from one execution context only. No allocation, no delays.
class SdoClient {
public:
    explicit SdoClient(Transport& transport) : transport_(transport) {}
    bool busy() const { return pending_ || ready_; }
    bool recoveryRequired() const { return blocked_; }
    // Only call after resetting/re-establishing the SDO channel and clearing stale RX.
    void resetAfterRecovery() { if (!pending_ && !ready_) blocked_ = false; }
    bool read(uint8_t node, uint16_t index, uint8_t sub,
              uint8_t expectedSize, uint32_t now, uint32_t timeoutMs = 250) {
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
    // Write the low 'size' bytes of value (1..4), least-significant byte first.
    // For signed objects, cast the signed value to uint32_t before calling.
    // true means accepted; takeResult() reports acknowledgement or failure.
    // An acknowledgement confirms the download, not completion of motor motion.
    // A timeout does not prove that the server rejected the write. Writes are
    // never retried automatically; recover the channel before sending more SDOs.
    bool write(uint8_t node, uint16_t index, uint8_t sub,
               uint32_t value, uint8_t size, uint32_t now, uint32_t timeoutMs = 250) {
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

    // Returns true only for the response consumed by the outstanding request.
    bool onFrame(const Frame& f) {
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
    void tick(uint32_t now) {
        if (pending_ && uint32_t(now - started_) >= timeout_) finish(ResultCode::Timeout, true);
    }
    bool takeResult(Result& out) {
        if (!ready_) return false;
        out = result_;
        ready_ = false;
        return true;
    }
private:
    static uint32_t littleEndian(const uint8_t* p, uint8_t n) {
        uint32_t v = 0;
        for (uint8_t i = 0; i < n; ++i) v |= uint32_t(p[i]) << (8 * i);
        return v;
    }
    void finish(ResultCode c, bool block = false) {
        result_.code = c;
        pending_ = false;
        ready_ = true;
        blocked_ |= block;
    }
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

// Motor object dictionary access and diagnostic decoding
// --------------------------------------------------
class Motor {
public:
    Motor(SdoClient& client, uint8_t node) : client_(client), node_(node) {}
    bool readObject(uint16_t index, uint8_t sub, uint8_t bytes, uint32_t now,
                    uint32_t timeoutMs = 250) {
        return client_.read(node_, index, sub, bytes, now, timeoutMs);
    }
    // Generic expedited write; bytes must match the object's dictionary type.
    bool writeObject(uint16_t index, uint8_t sub, uint32_t value, uint8_t bytes,
                     uint32_t now, uint32_t timeoutMs = 250) {
        return client_.write(node_, index, sub, value, bytes, now, timeoutMs);
    }

    // Controlword commands (manual pp. 40-41 and 323-324).
    // Each call submits ONE SDO write to 6040h:00h (UNSIGNED16).
    // true means accepted locally; consume takeResult() before another request.
    // An Ok result confirms the write, not the requested state transition.
    // Read 6041h to confirm the state. These helpers do not sequence transitions.
    bool writeControlword(uint16_t value, uint32_t now, uint32_t timeoutMs = 250) {
        return writeObject(0x6040, 0, value, 2, now, timeoutMs);
    }

    // Named commands write the complete word, clearing HALT and mode-specific
    // bits. Use writeControlword() when those bits need explicit composition.
    bool shutdown(uint32_t now, uint32_t timeoutMs = 250) {
        return writeControlword(0x0006, now, timeoutMs);
    }
    bool switchOn(uint32_t now, uint32_t timeoutMs = 250) {
        return writeControlword(0x0007, now, timeoutMs);
    }
    bool disableVoltage(uint32_t now, uint32_t timeoutMs = 250) {
        return writeControlword(0x0000, now, timeoutMs);
    }
    bool quickStop(uint32_t now, uint32_t timeoutMs = 250) {
        return writeControlword(0x0002, now, timeoutMs);
    }
    // Same bit pattern as switchOn; interpretation depends on the drive state.
    bool disableOperation(uint32_t now, uint32_t timeoutMs = 250) {
        return writeControlword(0x0007, now, timeoutMs);
    }
    // From Quick stop active, transition 16 needs a rising edge on bit 2.
    // This write supplies that edge only if bit 2 was previously cleared.
    bool enableOperation(uint32_t now, uint32_t timeoutMs = 250) {
        return writeControlword(0x000F, now, timeoutMs);
    }
    // Fault/warning reset needs a rising edge on bit 7, not a held-high level.
    // For a fresh edge: disableVoltage(), faultReset(), disableVoltage(),
    // awaiting and consuming each successful SDO result before the next call.
    // Then check the statusword. This helper only submits the high-bit write;
    // repeated calls alone cannot guarantee another reset edge.
    bool faultReset(uint32_t now, uint32_t timeoutMs = 250) {
        return writeControlword(0x0080, now, timeoutMs);
    }
    //To set the mode of the CiA 402 controller
    bool setMode(Mode mode, uint32_t now, uint32_t timeoutMs = 250)
    {
        return writeObject(
            0x6060,
            0x00,
            static_cast<uint8_t>(mode),
            1,
            now, timeoutMs
        );
    }

    // Object dictionary convenience reads.
    bool readControlword(uint32_t now) { return readObject(0x6040, 0, 2, now); }
    bool readStatusword(uint32_t now, uint32_t timeoutMs = 250) { return readObject(0x6041, 0, 2, now, timeoutMs); }
    bool readErrorRegister(uint32_t now) { return readObject(0x1001, 0, 1, now); }
    bool readErrorCode(uint32_t now) { return readObject(0x603F, 0, 2, now); }
    bool readNumberOfErrors(uint32_t now) { return readObject(0x1003, 0x00, 1, now); }
    bool readErrorHistory(uint8_t entry, uint32_t now)
    {
        if (entry == 0 || entry > 8)
            return false;

        return readObject(0x1003, entry, 4, now);
    }
    bool readActualPosition(uint32_t now) { return readObject(0x6064, 0, 4, now); }
    bool readActualVelocity(uint32_t now) { return readObject(0x606C, 0, 4, now); }
    bool readMode(uint32_t now, uint32_t timeoutMs = 250) { return readObject(0x6061, 0, 1, now, timeoutMs); }
    bool readNanoJControl(uint32_t now, uint32_t timeoutMs = 250) {
        return readObject(0x2300, 0, 4, now, timeoutMs);
    }
    // Auto Setup mode must already be confirmed and enabled with bit 4 clear.
    bool triggerAutoSetup(uint32_t now, uint32_t timeoutMs = 250) {
        return writeControlword(0x001F, now, timeoutMs);
    }
    bool readSupplyVoltage(uint32_t now) { return readObject(0x4014, 1, 4, now); }
    bool readSupportedDriveModes(uint32_t now)
    {
        return readObject(0x6502, 0x00, 4, now);
    }
    static bool IsModeSupported(uint32_t SupportedModes,Mode mode)
    {
        int8_t value = static_cast<int8_t>(mode);

        if (value < 1 || value > 10 || value == 5)
            return false;

        return GET_BIT(SupportedModes, value - 1);
    }
    // 6061h Modes Of Operation Display is INTEGER8 (manual pp. 336-337).
    // Pass Result::signedValue() from a successful readMode() result so that
    // FEh/FFh become -2/-1. Additional modes are defined in chapter 6.
    // A name describes the reported value, not support on every product variant.
    static const char* decodeMode(int32_t mode) {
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

    // CiA 402 drive states and statusword decoding.
    enum class State : uint8_t
    {
        Not_ready_to_switch_on,
        Switch_on_disabled,
        Ready_to_switch_on,
        Switched_on,
        Operation_enabled,
        Quick_stop_active,
        Fault_reaction_active,
        Fault,
        unknown_state
    };

    // Software activity, distinct from the drive's reported CiA 402 state.
    enum class MotorActivity : uint8_t {
        Idle, PowerUp, AutoSetup, NormalOperation, RestartRequired, Failed
    };
    MotorActivity activity() const { return activity_; }
    // Includes draining an in-flight SDO after entering Failed.
    bool sequenceBusy() const {
        return activity_ == MotorActivity::PowerUp || activity_ == MotorActivity::AutoSetup ||
               powerUpWaiting_ || autoWaiting_;
    }
    static const char* activityName(MotorActivity activity) {
        switch (activity) {
            case MotorActivity::Idle: return "Idle";
            case MotorActivity::PowerUp: return "PowerUp";
            case MotorActivity::AutoSetup: return "AutoSetup";
            case MotorActivity::NormalOperation: return "NormalOperation";
            case MotorActivity::RestartRequired: return "RestartRequired";
            case MotorActivity::Failed: return "Failed";
        }
        return "Unknown";
    }

    enum class PowerUpStage : uint8_t {
        Idle, ReadInitialState, SetMode, VerifyMode, SendTransition,
        VerifyTransition, Complete, Failed
    };
    enum class PowerUpError : uint8_t {
        None, StageTimeout, SdoFailure, RequestRejected,
        InitialStateNotAllowed, UnexpectedDriveState, AlreadyEnabledInDifferentMode, DriveRestarted
    };

    // Profile Position only. No fault reset, quick-stop recovery, or motion trigger.
    // No requests are sent until tick(). Run sdo.tick(), route takeResult() via
    // onSdoResult(), then call motor.tick() from the same execution context.
    bool startPowerUp(Mode mode, uint32_t now, uint32_t stageTimeoutMs = 2000,
                      uint32_t pollIntervalMs = 20) {
        if (sequenceBusy() || autoRestartRequired_ ||
            mode != Mode::Profile_position || node_ == 0 || node_ > 127 ||
            stageTimeoutMs == 0 || stageTimeoutMs > 0x7FFFFFFFu ||
            pollIntervalMs == 0 || pollIntervalMs >= stageTimeoutMs ||
            client_.busy() || client_.recoveryRequired()) return false;
        powerUpMode_ = mode;
        powerUpError_ = PowerUpError::None;
        powerUpLastState_ = State::unknown_state;
        powerUpLastResult_ = Result{};
        powerUpHasResult_ = false;
        powerUpWaiting_ = false;
        powerUpTimeout_ = stageTimeoutMs;
        powerUpPollInterval_ = pollIntervalMs;
        activity_ = MotorActivity::PowerUp;
        enterPowerUpStage(PowerUpStage::ReadInitialState, now);
        return true;
    }

    // Busy includes draining a result after failure. Complete means the sequence
    // succeeded at that time; it is not continuous monitoring of the drive.
    bool powerUpBusy() const { return powerUpActive() || powerUpWaiting_; }
    bool powerUpComplete() const { return powerUpStage_ == PowerUpStage::Complete; }
    PowerUpStage powerUpStage() const { return powerUpStage_; }
    PowerUpError powerUpError() const { return powerUpError_; }
    State powerUpLastState() const { return powerUpLastState_; }
    bool powerUpLastResult(Result& out) const {
        if (!powerUpHasResult_) return false;
        out = powerUpLastResult_;
        return true;
    }
    static const char* powerUpErrorDescription(PowerUpError error) {
        switch (error) {
            case PowerUpError::None: return "None";
            case PowerUpError::StageTimeout: return "Power-up stage timed out";
            case PowerUpError::SdoFailure: return "SDO request failed";
            case PowerUpError::RequestRejected: return "SDO request rejected";
            case PowerUpError::InitialStateNotAllowed: return "Initial drive state not allowed";
            case PowerUpError::UnexpectedDriveState: return "Unexpected drive state";
            case PowerUpError::AlreadyEnabledInDifferentMode: return "Already enabled in another mode";
            case PowerUpError::DriveRestarted: return "Drive restarted during power-up";
        }
        return "Unknown power-up error";
    }

    enum class AutoSetupStage : uint8_t {
        Idle, CheckDisabled, CheckNanoJ, SetMode, VerifyMode,
        Shutdown, VerifyReady, SwitchOn, VerifySwitchedOn, Enable, VerifyEnabled,
        Trigger, Measure, Disable, VerifyDisabled, RestartRequired, Failed
    };
    enum class AutoSetupError : uint8_t {
        None, DriveNotDisabled, NanoJRunning, UnexpectedDriveState,
        StageTimeout, MeasurementTimeout, SdoFailure, RequestRejected, DriveRestarted
    };
    // Caller must ensure the motor is unloaded and free to rotate (manual pp. 26-28).
    // Defaults are application time budgets, not durations guaranteed by the manual.
    bool startAutoSetup(uint32_t now, uint32_t measurementTimeoutMs = 120000,
                        uint32_t stageTimeoutMs = 5000, uint32_t sdoTimeoutMs = 1000,
                        uint32_t pollIntervalMs = 100) {
        if (sequenceBusy() || autoRestartRequired_ ||
            client_.busy() || client_.recoveryRequired() || node_ == 0 || node_ > 127 ||
            measurementTimeoutMs == 0 || measurementTimeoutMs > 0x7FFFFFFFu ||
            stageTimeoutMs == 0 || stageTimeoutMs > 0x7FFFFFFFu ||
            sdoTimeoutMs == 0 || sdoTimeoutMs >= stageTimeoutMs ||
            sdoTimeoutMs >= measurementTimeoutMs || pollIntervalMs == 0 ||
            pollIntervalMs >= stageTimeoutMs || pollIntervalMs >= measurementTimeoutMs)
            return false;
        autoMeasurementTimeout_ = measurementTimeoutMs;
        autoStageTimeout_ = stageTimeoutMs;
        autoSdoTimeout_ = sdoTimeoutMs;
        autoPollInterval_ = pollIntervalMs;
        autoError_ = AutoSetupError::None;
        autoLastState_ = State::unknown_state;
        autoHasResult_ = false;
        autoWaiting_ = false;
        autoMeasurementComplete_ = false;
        autoIndexFound_ = false;
        autoDisabledConfirmed_ = false;
        powerUpStage_ = PowerUpStage::Idle;
        activity_ = MotorActivity::AutoSetup;
        enterAutoStage(AutoSetupStage::CheckDisabled, now);
        return true;
    }
    bool autoSetupBusy() const { return autoActive() || autoWaiting_; }
    bool autoSetupComplete() const { return autoStage_ == AutoSetupStage::RestartRequired; }
    bool autoSetupRestartRequired() const { return autoRestartRequired_; }
    bool autoSetupMeasurementComplete() const { return autoMeasurementComplete_; }
    bool autoSetupIndexFound() const { return autoIndexFound_; }
    bool autoSetupDisabledConfirmed() const { return autoDisabledConfirmed_; }
    AutoSetupStage autoSetupStage() const { return autoStage_; }
    AutoSetupError autoSetupError() const { return autoError_; }
    State autoSetupLastState() const { return autoLastState_; }
    bool autoSetupLastResult(Result& out) const {
        if (!autoHasResult_) return false;
        out = autoLastResult_;
        return true;
    }
    static const char* autoSetupErrorDescription(AutoSetupError error) {
        switch (error) {
            case AutoSetupError::None: return "None";
            case AutoSetupError::DriveNotDisabled: return "Drive must be Switch on disabled";
            case AutoSetupError::NanoJRunning: return "Stop NanoJ before Auto Setup";
            case AutoSetupError::UnexpectedDriveState: return "Unexpected drive state";
            case AutoSetupError::StageTimeout: return "Auto Setup stage timed out";
            case AutoSetupError::MeasurementTimeout: return "Auto Setup measurement timed out";
            case AutoSetupError::SdoFailure: return "Auto Setup SDO failed";
            case AutoSetupError::RequestRejected: return "Auto Setup SDO rejected";
            case AutoSetupError::DriveRestarted: return "Drive restarted during Auto Setup";
        }
        return "Unknown Auto Setup error";
    }
    // Route a freshly received boot-up frame here after physically restarting
    // the drive. This never sends a reset or clears SDO recovery requirements.
    bool onBootUp(const Frame& frame) {
        if (!isHeartbeat(frame) || frame.id != 0x700 + node_ || frame.data[0] != 0)
            return false;
        if (autoSetupBusy()) {
            failAutoSetup(AutoSetupError::DriveRestarted);
            // A frame during a sequence is not accepted as its final restart.
        } else if (powerUpBusy()) {
            failPowerUp(PowerUpError::DriveRestarted);
        } else {
            autoRestartRequired_ = false;
            activity_ = MotorActivity::Idle;
            powerUpStage_ = PowerUpStage::Idle;
        }
        return true;
    }

    void tick(uint32_t now) {
        switch (activity_) {
            case MotorActivity::PowerUp: tickPowerUp(now); break;
            case MotorActivity::AutoSetup: tickAutoSetup(now); break;
            default: break;
        }
    }

private:
    void tickPowerUp(uint32_t now) {
        if (!powerUpActive()) return;
        if (powerUpExpired(now)) { failPowerUp(PowerUpError::StageTimeout); return; }
        if (powerUpWaiting_ || client_.busy()) return;
        if (powerUpPollDelayed_ && uint32_t(now - powerUpPollStarted_) < powerUpPollInterval_)
            return;
        powerUpPollDelayed_ = false;
        bool accepted = false;
        powerUpRequestStage_ = powerUpStage_;
        switch (powerUpStage_) {
            case PowerUpStage::ReadInitialState:
            case PowerUpStage::VerifyTransition:
                accepted = readStatusword(now);
                break;
            case PowerUpStage::SetMode:
                accepted = setMode(powerUpMode_, now);
                break;
            case PowerUpStage::VerifyMode:
                accepted = readMode(now);
                break;
            case PowerUpStage::SendTransition:
                accepted = requestDriveState(powerUpExpectedState_, now);
                break;
            default: return;
        }
        powerUpWaiting_ = accepted;
        if (!accepted) {
            failPowerUp(PowerUpError::RequestRejected);
        }
    }

public:
    // Call only with results obtained from client_.takeResult(). An unrelated
    // result returns false and may be printed by the sketch as diagnostics.
    bool onSdoResult(const Result& result, uint32_t now) {
        // Route by the outstanding request, even after activity becomes Failed.
        if (autoWaiting_) return onAutoSetupResult(result, now);
        if (powerUpWaiting_) return onPowerUpResult(result, now);
        return false;
    }

private:
    bool onPowerUpResult(const Result& result, uint32_t now) {
        if (!powerUpWaiting_ || !matchesPowerUpResult(result)) return false;
        powerUpWaiting_ = false;
        powerUpLastResult_ = result;
        powerUpHasResult_ = true;
        if (powerUpStage_ == PowerUpStage::Failed) {
            return true;
        }
        if (result.code != ResultCode::Ok) {
            failPowerUp(PowerUpError::SdoFailure);
            return true;
        }
        if (powerUpExpired(now)) {
            failPowerUp(PowerUpError::StageTimeout);
            return true;
        }
        switch (powerUpStage_) {
            case PowerUpStage::ReadInitialState:
                powerUpLastState_ = decodeStatusword(static_cast<uint16_t>(result.value));
                if (powerUpLastState_ == State::Not_ready_to_switch_on)
                    delayPowerUpPoll(now);
                else if (powerUpBadState())
                    failPowerUp(PowerUpError::InitialStateNotAllowed);
                else
                    enterPowerUpStage(powerUpLastState_ == State::Operation_enabled
                        ? PowerUpStage::VerifyMode : PowerUpStage::SetMode, now);
                break;
            case PowerUpStage::SetMode:
                enterPowerUpStage(PowerUpStage::VerifyMode, now);
                break;
            case PowerUpStage::VerifyMode:
                if (result.signedValue() == static_cast<int8_t>(powerUpMode_))
                    choosePowerUpTransition(now);
                else if (powerUpLastState_ == State::Operation_enabled)
                    failPowerUp(PowerUpError::AlreadyEnabledInDifferentMode);
                else
                    delayPowerUpPoll(now);
                break;
            case PowerUpStage::SendTransition:
                enterPowerUpStage(PowerUpStage::VerifyTransition, now);
                break;
            case PowerUpStage::VerifyTransition:
                powerUpLastState_ = decodeStatusword(static_cast<uint16_t>(result.value));
                if (powerUpBadState())
                    failPowerUp(PowerUpError::UnexpectedDriveState);
                else if (powerUpLastState_ == powerUpExpectedState_)
                    choosePowerUpTransition(now);
                else
                    delayPowerUpPoll(now);
                break;
            default: break;
        }
        return true;
    }

public:
    State decodeStatusword(uint16_t statusword)
    {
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
    static const char* GetStateName(State state)
    {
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
    // Error register flags (object 1001h).
    static bool IsGeneralError(uint8_t ErrorRegister) { return GET_BIT(ErrorRegister, 0); }
    static bool IsCurrentError(uint8_t ErrorRegister) { return GET_BIT(ErrorRegister, 1); }
    static bool IsVoltageError(uint8_t ErrorRegister) { return GET_BIT(ErrorRegister, 2); }
    static bool IsTemperatureError(uint8_t ErrorRegister) { return GET_BIT(ErrorRegister, 3); }
    static bool IsCommunicationError(uint8_t ErrorRegister) { return GET_BIT(ErrorRegister, 4); }
    static bool IsProfileError(uint8_t ErrorRegister) { return GET_BIT(ErrorRegister, 5); }
    static bool IsManfactureError(uint8_t ErrorRegister) { return GET_BIT(ErrorRegister, 7); }
    // ==================================================
    // Error Number decoder - 8 bits
    // Manual pages 141-142
    // ==================================================

    static const char* DecodeErrorNumber(uint8_t ErrorNumber)
    {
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


    // ==================================================
    // Error Code decoder - 16 bits
    // Object 603Fh
    // Manual pages 142-143
    // ==================================================

    static const char* DecodeErrorCode(uint16_t ErrorCode)
    {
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


    // ==================================================
    // Complete Error Field decoder - 32 bits
    // Object 1003h, subindices 01h to 08h
    // Call only for a valid error history entry.
    // ==================================================

    static ErrorInfo DecodeErrorField(uint32_t ErrorField)
    {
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
    // Heartbeat and boot-up decoding (manual pp. 110-112).
    // false: wrong CAN ID or length; info remains unchanged.
    // Unknown state bytes are preserved and labelled, not masked into a valid
    // state. Nodeguarding shares these IDs but has different toggle semantics;
    // this decoder is intended for buses configured to use heartbeat.
    static bool DecodeHeartbeatMessage(const Frame& f, HeartbeatInfo& info) {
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

    // Emergency (EMCY) message decoding.
    static bool DecodeEmergencyMessage(const Frame& f, EmergencyInfo& info)
    {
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
private:
    SdoClient& client_;
    uint8_t node_;
    MotorActivity activity_ = MotorActivity::Idle;
    AutoSetupStage autoStage_ = AutoSetupStage::Idle;
    AutoSetupStage autoRequestStage_ = AutoSetupStage::Idle;
    AutoSetupError autoError_ = AutoSetupError::None;
    State autoLastState_ = State::unknown_state;
    Result autoLastResult_{};
    uint32_t autoStarted_ = 0, autoPollStarted_ = 0;
    uint32_t autoMeasurementTimeout_ = 120000, autoStageTimeout_ = 5000;
    uint32_t autoSdoTimeout_ = 1000, autoPollInterval_ = 100;
    bool autoWaiting_ = false, autoPollDelayed_ = false, autoHasResult_ = false;
    bool autoRestartRequired_ = false, autoMeasurementComplete_ = false;
    bool autoIndexFound_ = false, autoDisabledConfirmed_ = false;

    bool requestDriveState(State target, uint32_t now, uint32_t timeoutMs = 250) {
        switch (target) {
            case State::Ready_to_switch_on: return shutdown(now, timeoutMs);
            case State::Switched_on: return switchOn(now, timeoutMs);
            case State::Operation_enabled: return enableOperation(now, timeoutMs);
            case State::Switch_on_disabled: return disableVoltage(now, timeoutMs);
            default: return false;
        }
    }
    bool autoActive() const {
        return activity_ == MotorActivity::AutoSetup;
    }
    void enterAutoStage(AutoSetupStage stage, uint32_t now) {
        autoStage_ = stage;
        if (stage == AutoSetupStage::RestartRequired) activity_ = MotorActivity::RestartRequired;
        autoStarted_ = now;
        autoPollDelayed_ = false;
    }
    void pollAutoLater(uint32_t now) { autoPollStarted_ = now; autoPollDelayed_ = true; }
    bool autoExpired(uint32_t now) const {
        return uint32_t(now - autoStarted_) >= (autoStage_ == AutoSetupStage::Measure
            ? autoMeasurementTimeout_ : autoStageTimeout_);
    }
    void failAutoSetup(AutoSetupError error) {
        autoError_ = error;
        autoStage_ = AutoSetupStage::Failed;
        activity_ = MotorActivity::Failed;
        // Failure is not proof of standstill. Drain a pending result; never retry
        // the measurement trigger or claim that the drive was disabled.
    }
    void autoTimeout() {
        failAutoSetup(autoStage_ == AutoSetupStage::Measure
            ? AutoSetupError::MeasurementTimeout : AutoSetupError::StageTimeout);
    }
    void tickAutoSetup(uint32_t now) {
        if (!autoActive()) return;
        if (autoExpired(now)) { autoTimeout(); return; }
        if (autoWaiting_ || client_.busy()) return;
        if (autoPollDelayed_ && uint32_t(now - autoPollStarted_) < autoPollInterval_) return;
        autoPollDelayed_ = false;
        autoRequestStage_ = autoStage_;
        bool accepted = false;
        switch (autoStage_) {
            case AutoSetupStage::CheckDisabled:
            case AutoSetupStage::VerifyReady:
            case AutoSetupStage::VerifySwitchedOn:
            case AutoSetupStage::VerifyEnabled:
            case AutoSetupStage::Measure:
            case AutoSetupStage::VerifyDisabled:
                accepted = readStatusword(now, autoSdoTimeout_); break;
            case AutoSetupStage::CheckNanoJ:
                accepted = readNanoJControl(now, autoSdoTimeout_); break;
            case AutoSetupStage::SetMode:
                accepted = setMode(Mode::Auto_setup, now, autoSdoTimeout_); break;
            case AutoSetupStage::VerifyMode:
                accepted = readMode(now, autoSdoTimeout_); break;
            case AutoSetupStage::Shutdown:
                accepted = requestDriveState(State::Ready_to_switch_on, now, autoSdoTimeout_); break;
            case AutoSetupStage::SwitchOn:
                accepted = requestDriveState(State::Switched_on, now, autoSdoTimeout_); break;
            case AutoSetupStage::Enable:
                accepted = requestDriveState(State::Operation_enabled, now, autoSdoTimeout_); break;
            case AutoSetupStage::Trigger:
                accepted = triggerAutoSetup(now, autoSdoTimeout_);
                // Even a lost ACK/TX error leaves execution uncertain. Require a
                // manual restart before another sequence once a trigger is attempted.
                if (accepted) autoRestartRequired_ = true;
                break;
            case AutoSetupStage::Disable:
                accepted = requestDriveState(State::Switch_on_disabled, now, autoSdoTimeout_); break;
            default: return;
        }
        autoWaiting_ = accepted;
        if (!accepted) failAutoSetup(AutoSetupError::RequestRejected);
    }
    bool matchesAutoResult(const Result& r) const {
        if (r.node != node_ || r.sub != 0) return false;
        switch (autoRequestStage_) {
            case AutoSetupStage::CheckNanoJ:
                return r.operation == SdoOperation::Read && r.index == 0x2300;
            case AutoSetupStage::SetMode:
                return r.operation == SdoOperation::Write && r.index == 0x6060;
            case AutoSetupStage::VerifyMode:
                return r.operation == SdoOperation::Read && r.index == 0x6061;
            case AutoSetupStage::Shutdown:
            case AutoSetupStage::SwitchOn:
            case AutoSetupStage::Enable:
            case AutoSetupStage::Trigger:
            case AutoSetupStage::Disable:
                return r.operation == SdoOperation::Write && r.index == 0x6040;
            default:
                return r.operation == SdoOperation::Read && r.index == 0x6041;
        }
    }
    bool onAutoSetupResult(const Result& r, uint32_t now) {
        if (!autoWaiting_ || !matchesAutoResult(r)) return false;
        autoWaiting_ = false;
        autoLastResult_ = r;
        autoHasResult_ = true;
        if (autoStage_ == AutoSetupStage::Failed) return true;
        if (r.code != ResultCode::Ok) { failAutoSetup(AutoSetupError::SdoFailure); return true; }
        if (autoExpired(now)) { autoTimeout(); return true; }
        if (r.operation == SdoOperation::Read && r.index == 0x6041) {
            autoLastState_ = decodeStatusword(static_cast<uint16_t>(r.value));
            if (autoStage_ != AutoSetupStage::CheckDisabled &&
                (autoLastState_ == State::Fault || autoLastState_ == State::Fault_reaction_active ||
                 autoLastState_ == State::Quick_stop_active || autoLastState_ == State::unknown_state)) {
                failAutoSetup(AutoSetupError::UnexpectedDriveState);
                return true;
            }
        }
        switch (autoStage_) {
            case AutoSetupStage::CheckDisabled:
                if (autoLastState_ != State::Switch_on_disabled)
                    failAutoSetup(AutoSetupError::DriveNotDisabled);
                else enterAutoStage(AutoSetupStage::CheckNanoJ, now);
                break;
            case AutoSetupStage::CheckNanoJ:
                if (r.value & 1u) failAutoSetup(AutoSetupError::NanoJRunning);
                else enterAutoStage(AutoSetupStage::SetMode, now);
                break;
            case AutoSetupStage::SetMode: enterAutoStage(AutoSetupStage::VerifyMode, now); break;
            case AutoSetupStage::VerifyMode:
                if (r.signedValue() == -2) enterAutoStage(AutoSetupStage::Shutdown, now);
                else pollAutoLater(now);
                break;
            case AutoSetupStage::Shutdown: enterAutoStage(AutoSetupStage::VerifyReady, now); break;
            case AutoSetupStage::VerifyReady:
                if (autoLastState_ == State::Ready_to_switch_on && (r.value & 0x0200u) != 0) 
                    {enterAutoStage(AutoSetupStage::SwitchOn, now);}
                else pollAutoLater(now);
                break;
            case AutoSetupStage::SwitchOn: enterAutoStage(AutoSetupStage::VerifySwitchedOn, now); break;
            case AutoSetupStage::VerifySwitchedOn:
                if (autoLastState_ == State::Switched_on && (r.value & 0x0210u) == 0x0210u) 
                    {enterAutoStage(AutoSetupStage::Enable, now);}
                else pollAutoLater(now);
                break;
            case AutoSetupStage::Enable: enterAutoStage(AutoSetupStage::VerifyEnabled, now); break;
            case AutoSetupStage::VerifyEnabled:
                // Require a cleared completion bit before triggering; an old
                // bit 12 must not be mistaken for completion of this measurement.
                if (autoLastState_ == State::Operation_enabled && (r.value & 0x0210u) == 0x0210u && (r.value & 0x1000u) == 0)
                    {enterAutoStage(AutoSetupStage::Trigger, now);}
                else pollAutoLater(now);
                break;
            case AutoSetupStage::Trigger: enterAutoStage(AutoSetupStage::Measure, now); break;
            case AutoSetupStage::Measure:
                if (autoLastState_ != State::Operation_enabled)
                    failAutoSetup(AutoSetupError::UnexpectedDriveState);
                else if ((r.value & 0x1210u) == 0x1210u) {
                    autoMeasurementComplete_ = true;
                    autoIndexFound_ = (r.value & 0x0400u) != 0;
                    enterAutoStage(AutoSetupStage::Disable, now);
                } else pollAutoLater(now);
                break;
            case AutoSetupStage::Disable: enterAutoStage(AutoSetupStage::VerifyDisabled, now); break;
            case AutoSetupStage::VerifyDisabled:
                if (autoLastState_ == State::Switch_on_disabled) {
                    autoDisabledConfirmed_ = true;
                    enterAutoStage(AutoSetupStage::RestartRequired, now);
                } else pollAutoLater(now);
                break;
            default: break;
        }
        return true;
    }
    PowerUpStage powerUpStage_ = PowerUpStage::Idle;
    PowerUpError powerUpError_ = PowerUpError::None;
    Mode powerUpMode_ = Mode::Profile_position;
    State powerUpLastState_ = State::unknown_state;
    State powerUpExpectedState_ = State::unknown_state;
    PowerUpStage powerUpRequestStage_ = PowerUpStage::Idle;
    uint32_t powerUpStageStarted_ = 0;
    uint32_t powerUpTimeout_ = 2000;
    uint32_t powerUpPollStarted_ = 0;
    uint32_t powerUpPollInterval_ = 20;
    bool powerUpWaiting_ = false;
    bool powerUpPollDelayed_ = false;
    bool powerUpHasResult_ = false;
    Result powerUpLastResult_{};

    // Object indices here validate replies only; requests use the Motor helpers.
    // Keep the submitted stage even after failure so a late result can be drained.
    bool matchesPowerUpResult(const Result& result) const {
        if (result.node != node_ || result.sub != 0) return false;
        switch (powerUpRequestStage_) {
            case PowerUpStage::ReadInitialState:
            case PowerUpStage::VerifyTransition:
                return result.operation == SdoOperation::Read && result.index == 0x6041;
            case PowerUpStage::SetMode:
                return result.operation == SdoOperation::Write && result.index == 0x6060;
            case PowerUpStage::VerifyMode:
                return result.operation == SdoOperation::Read && result.index == 0x6061;
            case PowerUpStage::SendTransition:
                return result.operation == SdoOperation::Write && result.index == 0x6040;
            default: return false;
        }
    }

    bool powerUpActive() const {
        return activity_ == MotorActivity::PowerUp;
    }
    bool powerUpExpired(uint32_t now) const {
        return uint32_t(now - powerUpStageStarted_) >= powerUpTimeout_;
    }
    void enterPowerUpStage(PowerUpStage stage, uint32_t now) {
        powerUpStage_ = stage;
        powerUpStageStarted_ = now;
        powerUpPollDelayed_ = false;
    }
    void delayPowerUpPoll(uint32_t now) {
        powerUpPollDelayed_ = true;
        powerUpPollStarted_ = now; // Never reset the stage deadline when polling.
    }
    bool powerUpBadState() const {
        return powerUpLastState_ == State::Fault || powerUpLastState_ == State::Fault_reaction_active ||
               powerUpLastState_ == State::Quick_stop_active || powerUpLastState_ == State::unknown_state;
    }
    void failPowerUp(PowerUpError error) {
        powerUpError_ = error;
        powerUpStage_ = PowerUpStage::Failed;
        activity_ = MotorActivity::Failed;
        // Do not cancel a pending SDO. Keep waiting until its result is drained.
    }
    void choosePowerUpTransition(uint32_t now) {
        switch (powerUpLastState_) {
            case State::Switch_on_disabled:
                powerUpExpectedState_ = State::Ready_to_switch_on;
                break;
            case State::Ready_to_switch_on:
                powerUpExpectedState_ = State::Switched_on;
                break;
            case State::Switched_on:
                powerUpExpectedState_ = State::Operation_enabled;
                break;
            case State::Operation_enabled:
                // Confirm the final state again, rather than relying on an old
                // initial statusword while waiting for a mode response.
                if (powerUpStage_ != PowerUpStage::VerifyTransition) {
                    powerUpExpectedState_ = State::Operation_enabled;
                    enterPowerUpStage(PowerUpStage::VerifyTransition, now);
                } else {
                    powerUpStage_ = PowerUpStage::Complete;
                    activity_ = MotorActivity::NormalOperation;
                }
                return;
            default:
                failPowerUp(PowerUpError::UnexpectedDriveState);
                return;
        }
        enterPowerUpStage(PowerUpStage::SendTransition, now);
    }
};
} // namespace nanotec
