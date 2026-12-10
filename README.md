# Arduino Standalone Motor

Nanotec CANopen diagnostics and Profile Position power-up using Arduino_CAN.
Open `ReadDiagnostics/ReadDiagnostics.ino` in Arduino IDE. The header beside that
sketch is the source used by both the sketch and the tests in this repository.

The sketch uses node 127, 1 Mbps CAN, and 115200 baud serial. Set these to match
your hardware before use. The complete sketch has been build-checked for
`arduino:renesas_uno:minima` (Arduino UNO R4 Minima); no upload was performed.

## Serial commands

| Key | Action |
| --- | --- |
| `r` | Read statusword and drive state |
| `u` | Read supply voltage |
| `p` | Read actual position |
| `v` | Read actual velocity |
| `m` | Read operating mode |
| `e` | Read error code |
| `g` | Read error register |
| `d` | Request disable voltage |
| `b` | Start Profile Position power-up |

Power-up is user-triggered, never automatic at boot. It enables the drive and
can energize the motor for position holding. It does not write a target position
or trigger a new position move; its controlwords keep bit 4 clear.

## Power-up API

```cpp
motor.startPowerUp(Mode::Profile_position, millis());
```

Call `sdo.onFrame(frame)` for received CAN frames. Maintain this flow in `loop()`:

```cpp
sdo.tick(millis());
Result result{};
if (sdo.takeResult(result) && !motor.onSdoResult(result, millis())) {
    printResult(result);
}
motor.tick(millis());
```

Only the sketch consumes `takeResult()`. Pass every result to `onSdoResult()`
before treating it as an ordinary diagnostic result. Keep the motor and SDO
client alive throughout the sequence. Use these APIs from one execution context.

The sequence reads the initial drive state, selects mode 1 through 6060h,
confirms it through 6061h, then sends the required controlwords: 0006h, 0007h,
000Fh. Each acknowledged controlword is followed by statusword polling. Already
satisfied transitions are skipped. An already-enabled drive is only accepted
if its mode matches, followed by another statusword confirmation; its mode is
not changed while enabled.

`powerUpBusy()` includes an outstanding result being drained after a failure.
`powerUpComplete()` records successful completion of the sequence; it is not
continuous monitoring of the motor's current state. `powerUpError()`,
`powerUpLastState()`, and `powerUpLastResult(result)` expose failure details.

The default deadline is 2000 ms per stage, with a 20 ms polling interval and the
SDO client's 250 ms request timeout. Optional `startPowerUp()` arguments override
the stage deadline and poll interval. Polling does not renew a stage deadline;
timing comparisons tolerate `millis()` rollover.

The SDO client has no request ownership or reservation. It only rejects requests
while a transaction/result is pending or recovery is required. Power-up uses the
normal `read()`/`write()` API and waits when the client is busy. The sketch defers
serial commands (including `d`) while power-up runs. Other callers must coordinate
their requests themselves; do not run concurrent power-up sequences on the same
client. This version has no cancellation/preemption command.

Fault, fault reaction, and Quick Stop states fail the sequence; it never resets
faults or exits Quick Stop automatically. Failure stops further sequence writes;
it does not automatically disable voltage. An outstanding SDO result is drained
before the sequence stops reporting busy. If `sdo.recoveryRequired()` is true, the existing
external SDO channel recovery procedure is required before starting again.

Behavior follows the local PD1C CANopen manual V1.1.0, pp. 40-41 (state machine),
98-99 (SDO), 323-324 (controlword/statusword), and 336-337 (operating mode).

## Tests and builds

From the repository root, with a native C++11 compiler and assertions enabled:

```sh
mkdir -p tmp
g++ -std=c++11 -Wall -Wextra -Werror -pedantic tests/power_up_test.cpp -o tmp/power_up_test
./tmp/power_up_test
g++ -std=c++11 -Wall -Wextra -Werror -pedantic tests/sdo_client_test.cpp -o tmp/sdo_client_test
./tmp/sdo_client_test
```

On Windows, create `tmp` with PowerShell `New-Item -ItemType Directory -Force tmp`,
use `.exe` output names, and run those executables. Tests use mock CAN transport
and do not access a motor. They cover transitions, starting states, exclusive
shared-client busy handling, mode verification, polling, timeouts, rollover, late replies, faults,
SDO aborts, TX failure, and the existing SDO/controlword behavior.

Both suites have been compile-checked with Arduino ARM GCC and strict warnings.
Runtime assertions and physical motor behavior have not been verified here.

To compile the sketch with the installed board core:

```sh
arduino-cli compile --fqbn arduino:renesas_uno:minima --build-path tmp/arduino-build ReadDiagnostics
```
