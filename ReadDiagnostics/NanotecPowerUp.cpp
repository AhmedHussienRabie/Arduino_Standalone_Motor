#include "NanotecMotor.h"

namespace nanotec {

bool Motor::startPowerUp(Mode mode, uint32_t now, uint32_t stageTimeoutMs,
                      uint32_t pollIntervalMs) {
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

bool Motor::powerUpBusy() const { return powerUpActive() || powerUpWaiting_; }

bool Motor::powerUpComplete() const { return powerUpStage_ == PowerUpStage::Complete; }

Motor::PowerUpStage Motor::powerUpStage() const { return powerUpStage_; }

Motor::PowerUpError Motor::powerUpError() const { return powerUpError_; }

Motor::State Motor::powerUpLastState() const { return powerUpLastState_; }

bool Motor::powerUpLastResult(Result& out) const {
    if (!powerUpHasResult_) return false;
    out = powerUpLastResult_;
    return true;
}

const char* Motor::powerUpErrorDescription(PowerUpError error) {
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

void Motor::tickPowerUp(uint32_t now) {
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

bool Motor::onPowerUpResult(const Result& result, uint32_t now) {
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

bool Motor::matchesPowerUpResult(const Result& result) const {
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

bool Motor::powerUpActive() const {
    return activity_ == MotorActivity::PowerUp;
}

bool Motor::powerUpExpired(uint32_t now) const {
    return uint32_t(now - powerUpStageStarted_) >= powerUpTimeout_;
}

void Motor::enterPowerUpStage(PowerUpStage stage, uint32_t now) {
    powerUpStage_ = stage;
    powerUpStageStarted_ = now;
    powerUpPollDelayed_ = false;
}

void Motor::delayPowerUpPoll(uint32_t now) {
    powerUpPollDelayed_ = true;
    powerUpPollStarted_ = now; // Never reset the stage deadline when polling.
}

bool Motor::powerUpBadState() const {
    return powerUpLastState_ == State::Fault || powerUpLastState_ == State::Fault_reaction_active ||
           powerUpLastState_ == State::Quick_stop_active || powerUpLastState_ == State::unknown_state;
}

void Motor::failPowerUp(PowerUpError error) {
    powerUpError_ = error;
    powerUpStage_ = PowerUpStage::Failed;
    activity_ = MotorActivity::Failed;
    // Do not cancel a pending SDO. Keep waiting until its result is drained.
}

void Motor::choosePowerUpTransition(uint32_t now) {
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

} // namespace nanotec
