#include <Arduino_CAN.h>
#include "NanotecCANopen.h"
using namespace nanotec;

class ArduinoTransport : public Transport {
public:
    bool send(const Frame& f) override {
        CanMsg msg(f.id, f.dlc, f.data);
        Serial.print("TX: "); Serial.println(msg);
        return CAN.write(msg) > 0;
    }
};
ArduinoTransport bus;
SdoClient sdo(bus);
Motor motor(sdo, 127);
bool reportPowerUp = false;
bool reportAutoSetup = false;
Motor::MotorActivity lastActivity = Motor::MotorActivity::Idle;

void reportActivityChange() {
    const Motor::MotorActivity current = motor.activity();
    if (current == lastActivity) return;
    Serial.print("Motor activity: ");
    Serial.print(Motor::activityName(lastActivity));
    Serial.print(" -> ");
    Serial.println(Motor::activityName(current));
    lastActivity = current;
}

void setup() {
    Serial.begin(115200);
    if (!CAN.begin(CanBitRate::BR_1000k)) {
        Serial.println("CAN initialization failed");
        while (true) delay(100);
    }
    Serial.println("Nanotec diagnostics and control, node 127, 1 Mbps");
    Serial.println("r=status, u=voltage, p=position, v=velocity, m=mode, e=error code, g=error register, d=disable voltage");
    Serial.println("b=power up in Profile Position (energizes motor; no position move triggered)");
    Serial.println("a=Auto Setup: drive disabled, motor unloaded/free to rotate, NanoJ stopped");
    Serial.println("Auto Setup moves the motor; restart the drive manually after completion");
}
void printResult(const Result& r) {
    if (r.code != ResultCode::Ok) {
        Serial.print("SDO failure: "); Serial.println(static_cast<unsigned>(r.code));
        if (r.code == ResultCode::Abort) {
            Serial.print("Abort code: 0x"); Serial.println(r.abortCode, HEX);
        }
        if (sdo.recoveryRequired()) Serial.println("Stop requests; recover SDO channel before restarting.");
        return;
    }
    if (r.operation == SdoOperation::Write)
    {
        Serial.print("Write acknowledged: 0x");
        Serial.println(r.index, HEX);

        Serial.print("Written value: 0x");
        Serial.println(r.value, HEX);
        return;
    }
    switch (r.index) {
        case 0x6041:
        {
            Serial.print("Statusword: 0x");
            Serial.println(r.value, HEX);

            Motor::State status_number =
                motor.decodeStatusword(static_cast<uint16_t>(r.value));

            Serial.print("Motor State: ");
            Serial.println(motor.GetStateName(status_number));

            break;
        }
        case 0x4014: Serial.print("Supply voltage (V): "); Serial.println(r.signedValue() / 1000.0, 3); break;
        case 0x6064: Serial.print("Position (drive units): "); Serial.println(r.signedValue()); break;
        case 0x606C: Serial.print("Velocity (drive units): "); Serial.println(r.signedValue()); break;
        case 0x6061:
            Serial.print("Mode: ");
            Serial.print(r.signedValue());
            Serial.print(" (");
            Serial.print(Motor::decodeMode(r.signedValue()));
            Serial.println(")");
            break;
        case 0x603F:
            Serial.println(
            motor.DecodeErrorCode(static_cast<uint16_t>(r.value)));
            break;
        case 0x1001:
        {
            uint8_t ErrorRegister = static_cast<uint8_t>(r.value);

            Serial.print("Error Register: 0x");
            Serial.println(ErrorRegister, HEX);

            if (ErrorRegister == 0)
                Serial.println("No errors");

            if (motor.IsGeneralError(ErrorRegister))
                Serial.println("General error");

            if (motor.IsCurrentError(ErrorRegister))
                Serial.println("Current error");

            if (motor.IsVoltageError(ErrorRegister))
                Serial.println("Voltage error");

            if (motor.IsTemperatureError(ErrorRegister))
                Serial.println("Temperature error");

            if (motor.IsCommunicationError(ErrorRegister))
                Serial.println("Communication error");

            if (motor.IsProfileError(ErrorRegister))
                Serial.println("Device profile error");

            if (motor.IsManfactureError(ErrorRegister))
                Serial.println("Manufacturer-specific error");

            break;
        }
        default: Serial.print("Object 0x"); Serial.print(r.index, HEX);
            Serial.print(": 0x"); Serial.println(r.value, HEX); break;
    }
}
void loop() {
    // One receiver consumes CAN frames, then routes them to the SDO client or diagnostics.
    sdo.tick(millis());
    for (unsigned i = 0; i < 32 && CAN.available(); ++i) {
        CanMsg msg = CAN.read();
        if (!msg.isStandardId() || msg.data_length > 8) continue;
        Frame f{}; f.id = msg.getStandardId(); f.dlc = msg.data_length;
        for (uint8_t j = 0; j < f.dlc; ++j) f.data[j] = msg.data[j];
        const bool restartWasRequired = motor.autoSetupRestartRequired();
        if (motor.onBootUp(f) && restartWasRequired && !motor.autoSetupRestartRequired())
            Serial.println("Drive boot-up observed: Auto Setup restart requirement cleared");
        Serial.print("RX: "); Serial.println(msg);
        if (sdo.onFrame(f)) continue;
        if (isEmcy(f)) {
            EmergencyInfo info;
            if(motor.DecodeEmergencyMessage(f,  info))
            {
                Serial.print("EMCY node "); Serial.print(info.NodeID);
                Serial.print(", code "); Serial.println(info.CodeDescription);
                Serial.print(", number "); Serial.println(info.NumberDescription);
            }
            else
            {
                Serial.print("empty frame");
            }
        } else if (isHeartbeat(f)) {
            HeartbeatInfo info{};
            if (motor.DecodeHeartbeatMessage(f, info)) {
                Serial.print("Heartbeat/boot-up node "); Serial.print(info.NodeID);
                Serial.print(", state 0x"); Serial.print(info.NmtState, HEX);
                Serial.print(" ("); Serial.print(info.StateDescription);
                Serial.println(")");
            }
        }
    }
    Result result{};
    if (sdo.takeResult(result) && !motor.onSdoResult(result, millis()))
        printResult(result);
    motor.tick(millis());
    reportActivityChange();
    if (reportAutoSetup && !motor.autoSetupBusy()) {
        reportAutoSetup = false;
        if (motor.autoSetupComplete()) {
            Serial.println("Auto Setup complete; drive disabled. Restart the drive manually now.");
            Serial.print("Encoder index found: ");
            Serial.println(motor.autoSetupIndexFound() ? "yes" : "no");
        } else {
            Serial.print("Auto Setup failed: ");
            Serial.println(Motor::autoSetupErrorDescription(motor.autoSetupError()));
            Serial.println("Failure does not confirm motor stop or disabled voltage.");
            if (motor.autoSetupRestartRequired())
                Serial.println("Measurement may have run; manually restart before another sequence.");
            Result last{};
            if (motor.autoSetupLastResult(last) && last.code != ResultCode::Ok) printResult(last);
        }
    }
    if (reportPowerUp && !motor.powerUpBusy()) {
        reportPowerUp = false;
        if (motor.powerUpComplete()) {
            Serial.println("Power-up complete: Profile Position, Operation enabled");
        } else {
            Serial.print("Power-up failed: ");
            Serial.println(Motor::powerUpErrorDescription(motor.powerUpError()));
            Serial.print("Last drive state: ");
            Serial.println(motor.GetStateName(motor.powerUpLastState()));
            Result last{};
            if (motor.powerUpLastResult(last) && last.code != ResultCode::Ok)
                printResult(last);
        }
    }
    if (!Serial.available()) return;
    const char c = Serial.read();
    if (c == '\r' || c == '\n') return;
    // Sequence coordination belongs to this sketch, not the SDO client.
    if (motor.sequenceBusy()) {
        Serial.println("Motor sequence active; wait before issuing another command");
        return;
    }
    bool accepted = false;
    const uint32_t now = millis();
    switch (c) {
        case 'a':
            accepted = motor.startAutoSetup(now);
            if (accepted) reportAutoSetup = true;
            break;
        case 'b':
            accepted = motor.startPowerUp(Mode::Profile_position, now);
            if (accepted) reportPowerUp = true;
            break;
        case 'r': accepted = motor.readStatusword(now); break;
        case 'u': accepted = motor.readSupplyVoltage(now); break;
        case 'p': accepted = motor.readActualPosition(now); break;
        case 'v': accepted = motor.readActualVelocity(now); break;
        case 'm': accepted = motor.readMode(now); break;
        case 'e': accepted = motor.readErrorCode(now); break;
        case 'g': accepted = motor.readErrorRegister(now); break;
        case 'd': accepted = motor.disableVoltage(now); break;
        default: Serial.println("Unknown command"); return;
    }
    reportActivityChange();
    if (accepted)
        Serial.println("Request accepted");
    else
        Serial.println("Request rejected: sequence/SDO busy, recovery or Auto Setup restart required");
}
