#include "NanotecMotor.h"

namespace nanotec {

bool Motor::startAutoSetup(uint32_t now, uint32_t measurementTimeoutMs,
                        uint32_t stageTimeoutMs, uint32_t sdoTimeoutMs,
                        uint32_t pollIntervalMs) {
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

bool Motor::autoSetupBusy() const { return autoActive() || autoWaiting_; }

bool Motor::autoSetupComplete() const { return autoStage_ == AutoSetupStage::RestartRequired; }

bool Motor::autoSetupRestartRequired() const { return autoRestartRequired_; }

bool Motor::autoSetupMeasurementComplete() const { return autoMeasurementComplete_; }

bool Motor::autoSetupIndexFound() const { return autoIndexFound_; }

bool Motor::autoSetupDisabledConfirmed() const { return autoDisabledConfirmed_; }

Motor::AutoSetupStage Motor::autoSetupStage() const { return autoStage_; }

Motor::AutoSetupError Motor::autoSetupError() const { return autoError_; }

Motor::State Motor::autoSetupLastState() const { return autoLastState_; }

bool Motor::autoSetupLastResult(Result& out) const {
    if (!autoHasResult_) return false;
    out = autoLastResult_;
    return true;
}

const char* Motor::autoSetupErrorDescription(AutoSetupError error) {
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

bool Motor::autoActive() const {
    return activity_ == MotorActivity::AutoSetup;
}

void Motor::enterAutoStage(AutoSetupStage stage, uint32_t now) {
    autoStage_ = stage;
    if (stage == AutoSetupStage::RestartRequired) activity_ = MotorActivity::RestartRequired;
    autoStarted_ = now;
    autoPollDelayed_ = false;
}

void Motor::pollAutoLater(uint32_t now) { autoPollStarted_ = now; autoPollDelayed_ = true; }

bool Motor::autoExpired(uint32_t now) const {
    return uint32_t(now - autoStarted_) >= (autoStage_ == AutoSetupStage::Measure
        ? autoMeasurementTimeout_ : autoStageTimeout_);
}

void Motor::failAutoSetup(AutoSetupError error) {
    autoError_ = error;
    autoStage_ = AutoSetupStage::Failed;
    activity_ = MotorActivity::Failed;
    // Failure is not proof of standstill. Drain a pending result; never retry
    // the measurement trigger or claim that the drive was disabled.
}

void Motor::autoTimeout() {
    failAutoSetup(autoStage_ == AutoSetupStage::Measure
        ? AutoSetupError::MeasurementTimeout : AutoSetupError::StageTimeout);
}

void Motor::tickAutoSetup(uint32_t now) {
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

bool Motor::matchesAutoResult(const Result& r) const {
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

bool Motor::onAutoSetupResult(const Result& r, uint32_t now) {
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
            if (r.value & 1u) failAutoSetup(AutoSetupError::NanoJRunning); // Bit 0 is set if NanoJ is running.
            // Page 28: Shutdown precedes mode selection; confirm mode after enabling.
            else enterAutoStage(AutoSetupStage::Shutdown, now);
            break;
        case AutoSetupStage::SetMode: enterAutoStage(AutoSetupStage::SwitchOn, now); break;
        case AutoSetupStage::VerifyMode:
            if (r.signedValue() == static_cast<int8_t>(Mode::Auto_setup))
                enterAutoStage(AutoSetupStage::Trigger, now);
            else pollAutoLater(now);
            break;
        case AutoSetupStage::Shutdown: enterAutoStage(AutoSetupStage::VerifyReady, now); break;
        case AutoSetupStage::VerifyReady:
            if (autoLastState_ == State::Ready_to_switch_on && (r.value & 0x0221u) == 0x0221u)
                {enterAutoStage(AutoSetupStage::SetMode, now);}
            else pollAutoLater(now);
            break;
        case AutoSetupStage::SwitchOn: enterAutoStage(AutoSetupStage::VerifySwitchedOn, now); break;
        case AutoSetupStage::VerifySwitchedOn:
            // Page 28: statusword bits 9, 5, 4, 1, 0 must all be set.
            if (autoLastState_ == State::Switched_on && (r.value & 0x0233u) == 0x0233u)
                {enterAutoStage(AutoSetupStage::Enable, now);}
            else pollAutoLater(now);
            break;
        case AutoSetupStage::Enable: enterAutoStage(AutoSetupStage::VerifyEnabled, now); break;
        case AutoSetupStage::VerifyEnabled:
            // Require a cleared completion bit before triggering; an old
            // bit 12 must not be mistaken for completion of this measurement.
            if (autoLastState_ == State::Operation_enabled && (r.value & 0x0237u) == 0x0237u && (r.value & 0x1000u) == 0)
                {enterAutoStage(AutoSetupStage::VerifyMode, now);}
            else pollAutoLater(now);
            break;
        case AutoSetupStage::Trigger: enterAutoStage(AutoSetupStage::Measure, now); break;
        case AutoSetupStage::Measure:
            if (autoLastState_ != State::Operation_enabled)
                failAutoSetup(AutoSetupError::UnexpectedDriveState);
            else if ((r.value & 0x1237u) == 0x1237u) {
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

} // namespace nanotec
