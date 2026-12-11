#include "NanotecMotor.h"

namespace nanotec {

bool Motor::readObject(uint16_t index, uint8_t sub, uint8_t bytes, uint32_t now,
                    uint32_t timeoutMs) {
    return client_.read(node_, index, sub, bytes, now, timeoutMs);
}

bool Motor::writeObject(uint16_t index, uint8_t sub, uint32_t value, uint8_t bytes,
                     uint32_t now, uint32_t timeoutMs) {
    return client_.write(node_, index, sub, value, bytes, now, timeoutMs);
}

bool Motor::writeControlword(uint16_t value, uint32_t now, uint32_t timeoutMs) {
    return writeObject(0x6040, 0, value, 2, now, timeoutMs);
}

bool Motor::shutdown(uint32_t now, uint32_t timeoutMs) {
    return writeControlword(0x0006, now, timeoutMs);
}

bool Motor::switchOn(uint32_t now, uint32_t timeoutMs) {
    return writeControlword(0x0007, now, timeoutMs);
}

bool Motor::disableVoltage(uint32_t now, uint32_t timeoutMs) {
    return writeControlword(0x0000, now, timeoutMs);
}

bool Motor::quickStop(uint32_t now, uint32_t timeoutMs) {
    return writeControlword(0x0002, now, timeoutMs);
}

bool Motor::disableOperation(uint32_t now, uint32_t timeoutMs) {
    return writeControlword(0x0007, now, timeoutMs);
}

bool Motor::enableOperation(uint32_t now, uint32_t timeoutMs) {
    return writeControlword(0x000F, now, timeoutMs);
}

bool Motor::faultReset(uint32_t now, uint32_t timeoutMs) {
    return writeControlword(0x0080, now, timeoutMs);
}

bool Motor::setMode(Mode mode, uint32_t now, uint32_t timeoutMs) {
    return writeObject(
        0x6060,
        0x00,
        static_cast<uint8_t>(mode),
        1,
        now, timeoutMs
    );
}

bool Motor::readControlword(uint32_t now) { return readObject(0x6040, 0, 2, now); }

bool Motor::readStatusword(uint32_t now, uint32_t timeoutMs) { return readObject(0x6041, 0, 2, now, timeoutMs); }

bool Motor::readErrorRegister(uint32_t now) { return readObject(0x1001, 0, 1, now); }

bool Motor::readErrorCode(uint32_t now) { return readObject(0x603F, 0, 2, now); }

bool Motor::readNumberOfErrors(uint32_t now) { return readObject(0x1003, 0x00, 1, now); }

bool Motor::readErrorHistory(uint8_t entry, uint32_t now) {
    if (entry == 0 || entry > 8)
        return false;

    return readObject(0x1003, entry, 4, now);
}

bool Motor::readActualPosition(uint32_t now) { return readObject(0x6064, 0, 4, now); }

bool Motor::readActualVelocity(uint32_t now) { return readObject(0x606C, 0, 4, now); }

bool Motor::readMode(uint32_t now, uint32_t timeoutMs) { return readObject(0x6061, 0, 1, now, timeoutMs); }

bool Motor::readNanoJControl(uint32_t now, uint32_t timeoutMs) {
    return readObject(0x2300, 0, 4, now, timeoutMs);
}

bool Motor::triggerAutoSetup(uint32_t now, uint32_t timeoutMs) {
    return writeControlword(0x001F, now, timeoutMs);
}

bool Motor::readSupplyVoltage(uint32_t now) { return readObject(0x4014, 1, 4, now); }

bool Motor::readSupportedDriveModes(uint32_t now) {
    return readObject(0x6502, 0x00, 4, now);
}

Motor::MotorActivity Motor::activity() const { return activity_; }

bool Motor::sequenceBusy() const {
    return activity_ == MotorActivity::PowerUp || activity_ == MotorActivity::AutoSetup ||
           powerUpWaiting_ || autoWaiting_;
}

const char* Motor::activityName(MotorActivity activity) {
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

bool Motor::onBootUp(const Frame& frame) {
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

void Motor::tick(uint32_t now) {
    switch (activity_) {
        case MotorActivity::PowerUp: tickPowerUp(now); break;
        case MotorActivity::AutoSetup: tickAutoSetup(now); break;
        default: break;
    }
}

bool Motor::onSdoResult(const Result& result, uint32_t now) {
    // Route by the outstanding request, even after activity becomes Failed.
    if (autoWaiting_) return onAutoSetupResult(result, now);
    if (powerUpWaiting_) return onPowerUpResult(result, now);
    return false;
}

bool Motor::requestDriveState(State target, uint32_t now, uint32_t timeoutMs) {
    switch (target) {
        case State::Ready_to_switch_on: return shutdown(now, timeoutMs);
        case State::Switched_on: return switchOn(now, timeoutMs);
        case State::Operation_enabled: return enableOperation(now, timeoutMs);
        case State::Switch_on_disabled: return disableVoltage(now, timeoutMs);
        default: return false;
    }
}

} // namespace nanotec
