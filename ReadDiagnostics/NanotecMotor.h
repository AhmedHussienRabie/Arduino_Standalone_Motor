#pragma once

#include "NanotecSdoClient.h"

namespace nanotec {

class Motor {
public:
    Motor(SdoClient& client, uint8_t node) : client_(client), node_(node) {}
    bool readObject(uint16_t index, uint8_t sub, uint8_t bytes, uint32_t now,
                    uint32_t timeoutMs = 250);
    // Generic expedited write; bytes must match the object's dictionary type.
    bool writeObject(uint16_t index, uint8_t sub, uint32_t value, uint8_t bytes,
                     uint32_t now, uint32_t timeoutMs = 250);

    // Controlword commands (manual pp. 40-41 and 323-324).
    // Each call submits ONE SDO write to 6040h:00h (UNSIGNED16).
    // true means accepted locally; consume takeResult() before another request.
    // An Ok result confirms the write, not the requested state transition.
    // Read 6041h to confirm the state. These helpers do not sequence transitions.
    bool writeControlword(uint16_t value, uint32_t now, uint32_t timeoutMs = 250);

    // Named commands write the complete word, clearing HALT and mode-specific
    // bits. Use writeControlword() when those bits need explicit composition.
    bool shutdown(uint32_t now, uint32_t timeoutMs = 250);
    bool switchOn(uint32_t now, uint32_t timeoutMs = 250);
    bool disableVoltage(uint32_t now, uint32_t timeoutMs = 250);
    bool quickStop(uint32_t now, uint32_t timeoutMs = 250);
    // Same bit pattern as switchOn; interpretation depends on the drive state.
    bool disableOperation(uint32_t now, uint32_t timeoutMs = 250);
    // From Quick stop active, transition 16 needs a rising edge on bit 2.
    // This write supplies that edge only if bit 2 was previously cleared.
    bool enableOperation(uint32_t now, uint32_t timeoutMs = 250);
    // Fault/warning reset needs a rising edge on bit 7, not a held-high level.
    // For a fresh edge: disableVoltage(), faultReset(), disableVoltage(),
    // awaiting and consuming each successful SDO result before the next call.
    // Then check the statusword. This helper only submits the high-bit write;
    // repeated calls alone cannot guarantee another reset edge.
    bool faultReset(uint32_t now, uint32_t timeoutMs = 250);
    //To set the mode of the CiA 402 controller
    bool setMode(Mode mode, uint32_t now, uint32_t timeoutMs = 250);

    // Object dictionary convenience reads.
    bool readControlword(uint32_t now);
    bool readStatusword(uint32_t now, uint32_t timeoutMs = 250);
    bool readErrorRegister(uint32_t now);
    bool readErrorCode(uint32_t now);
    bool readNumberOfErrors(uint32_t now);
    bool readErrorHistory(uint8_t entry, uint32_t now);
    bool readActualPosition(uint32_t now);
    bool readActualVelocity(uint32_t now);
    bool readMode(uint32_t now, uint32_t timeoutMs = 250);
    bool readNanoJControl(uint32_t now, uint32_t timeoutMs = 250);
    // Auto Setup mode must already be confirmed and enabled with bit 4 clear.
    bool triggerAutoSetup(uint32_t now, uint32_t timeoutMs = 250);
    bool readSupplyVoltage(uint32_t now);
    bool readSupportedDriveModes(uint32_t now);
    static bool IsModeSupported(uint32_t SupportedModes,Mode mode);
    // 6061h Modes Of Operation Display is INTEGER8 (manual pp. 336-337).
    // Pass Result::signedValue() from a successful readMode() result so that
    // FEh/FFh become -2/-1. Additional modes are defined in chapter 6.
    // A name describes the reported value, not support on every product variant.
    static const char* decodeMode(int32_t mode);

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
    MotorActivity activity() const;
    // Includes draining an in-flight SDO after entering Failed.
    bool sequenceBusy() const;
    static const char* activityName(MotorActivity activity);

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
                      uint32_t pollIntervalMs = 20);

    // Busy includes draining a result after failure. Complete means the sequence
    // succeeded at that time; it is not continuous monitoring of the drive.
    bool powerUpBusy() const;
    bool powerUpComplete() const;
    PowerUpStage powerUpStage() const;
    PowerUpError powerUpError() const;
    State powerUpLastState() const;
    bool powerUpLastResult(Result& out) const;
    static const char* powerUpErrorDescription(PowerUpError error);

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
                        uint32_t pollIntervalMs = 100);
    bool autoSetupBusy() const;
    bool autoSetupComplete() const;
    bool autoSetupRestartRequired() const;
    bool autoSetupMeasurementComplete() const;
    bool autoSetupIndexFound() const;
    bool autoSetupDisabledConfirmed() const;
    AutoSetupStage autoSetupStage() const;
    AutoSetupError autoSetupError() const;
    State autoSetupLastState() const;
    bool autoSetupLastResult(Result& out) const;
    static const char* autoSetupErrorDescription(AutoSetupError error);
    // Route a freshly received boot-up frame here after physically restarting
    // the drive. This never sends a reset or clears SDO recovery requirements.
    bool onBootUp(const Frame& frame);

    void tick(uint32_t now);

    // Call only with results obtained from client_.takeResult(). An unrelated
    // result returns false and may be printed by the sketch as diagnostics.
    bool onSdoResult(const Result& result, uint32_t now);

    State decodeStatusword(uint16_t statusword);
    static const char* GetStateName(State state);
    // Error register flags (object 1001h).
    static bool IsGeneralError(uint8_t ErrorRegister);
    static bool IsCurrentError(uint8_t ErrorRegister);
    static bool IsVoltageError(uint8_t ErrorRegister);
    static bool IsTemperatureError(uint8_t ErrorRegister);
    static bool IsCommunicationError(uint8_t ErrorRegister);
    static bool IsProfileError(uint8_t ErrorRegister);
    static bool IsManfactureError(uint8_t ErrorRegister);
    // ==================================================
    // Error Number decoder - 8 bits
    // Manual pages 141-142
    // ==================================================

    static const char* DecodeErrorNumber(uint8_t ErrorNumber);


    // ==================================================
    // Error Code decoder - 16 bits
    // Object 603Fh
    // Manual pages 142-143
    // ==================================================

    static const char* DecodeErrorCode(uint16_t ErrorCode);


    // ==================================================
    // Complete Error Field decoder - 32 bits
    // Object 1003h, subindices 01h to 08h
    // Call only for a valid error history entry.
    // ==================================================

    static ErrorInfo DecodeErrorField(uint32_t ErrorField);
    // Heartbeat and boot-up decoding (manual pp. 110-112).
    // false: wrong CAN ID or length; info remains unchanged.
    // Unknown state bytes are preserved and labelled, not masked into a valid
    // state. Nodeguarding shares these IDs but has different toggle semantics;
    // this decoder is intended for buses configured to use heartbeat.
    static bool DecodeHeartbeatMessage(const Frame& f, HeartbeatInfo& info);

    // Emergency (EMCY) message decoding.
    static bool DecodeEmergencyMessage(const Frame& f, EmergencyInfo& info);

private:
    void tickPowerUp(uint32_t now);

    bool onPowerUpResult(const Result& result, uint32_t now);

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

    bool requestDriveState(State target, uint32_t now, uint32_t timeoutMs = 250);
    bool autoActive() const;
    void enterAutoStage(AutoSetupStage stage, uint32_t now);
    void pollAutoLater(uint32_t now);
    bool autoExpired(uint32_t now) const;
    void failAutoSetup(AutoSetupError error);
    void autoTimeout();
    void tickAutoSetup(uint32_t now);
    bool matchesAutoResult(const Result& r) const;
    bool onAutoSetupResult(const Result& r, uint32_t now);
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
    bool matchesPowerUpResult(const Result& result) const;

    bool powerUpActive() const;
    bool powerUpExpired(uint32_t now) const;
    void enterPowerUpStage(PowerUpStage stage, uint32_t now);
    void delayPowerUpPoll(uint32_t now);
    bool powerUpBadState() const;
    void failPowerUp(PowerUpError error);
    void choosePowerUpTransition(uint32_t now);

};

} // namespace nanotec
