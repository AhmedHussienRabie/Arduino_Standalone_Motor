# Arduino Standalone Motor

Nanotec CANopen diagnostics and Profile Position power-up using Arduino_CAN.
Open `ReadDiagnostics/ReadDiagnostics.ino` in Arduino IDE. Keep all headers and
`.cpp` files beside the sketch; Arduino compiles them together. The same source
files are linked into the host tests.

## Source layout

| File | Responsibility |
| --- | --- |
| `ReadDiagnostics.ino` | Hardware transport adapter, CAN routing, serial commands and reports |
| `NanotecCANopen.h` | Public entry point; keep including this from sketches |
| `NanotecTypes.h` | Frames, results, modes, diagnostic structures and frame classification |
| `NanotecTransport.h` | Abstract CAN transport interface |
| `NanotecSdoClient.h` / `.cpp` | SDO declaration and request/reply/timeout implementation |
| `NanotecMotor.h` | Motor API, nested enums, private helpers and state members |
| `NanotecMotor.cpp` | Object access, commands, activity dispatch and shared transitions |
| `NanotecDiagnostics.cpp` | Mode, state, error, EMCY and heartbeat decoders |
| `NanotecPowerUp.cpp` | Power-up sequence and its status/error accessors |
| `NanotecAutoSetup.cpp` | Auto Setup sequence and its status/error accessors |

`Motor` remains one class with its implementations organized across files. The
public method names and default arguments are unchanged. This is no longer a
header-only implementation: copying only `NanotecCANopen.h` is insufficient.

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
| `a` | Start Auto Setup commissioning (motor moves) |

Power-up is user-triggered, never automatic at boot. It enables the drive and
can energize the motor for position holding. It does not write a target position
or trigger a new position move; its controlwords keep bit 4 clear.

## Motor activity

`motor.activity()` returns `Motor::MotorActivity`, the high-level software activity:

| Activity | Meaning |
| --- | --- |
| `Idle` | No sequence started, or drive boot-up observed while no sequence is pending |
| `PowerUp` | Power-up sequence running |
| `AutoSetup` | Auto Setup sequence running |
| `NormalOperation` | Power-up completed; available for ordinary commands |
| `RestartRequired` | Auto Setup completed; manual drive restart required |
| `Failed` | A sequence failed; inspect its error and last result |

`tick()` dispatches through this activity to `tickPowerUp()` or `tickAutoSetup()`.
The detailed `powerUpStage()` and `autoSetupStage()` still identify each step.
The sketch prints activity changes, for example `Idle -> AutoSetup`.
Use `Motor::activityName(motor.activity())` to print the current activity.

`sequenceBusy()` includes an outstanding result being drained after failure.
The result dispatcher remembers which sequence is waiting, so entering `Failed`
does not lose late responses or allow a new sequence to start prematurely.
An unexpected drive boot-up fails an active sequence. A boot-up with neither
sequence pending returns the activity to `Idle` without clearing SDO recovery.

Activity is software workflow, not live CiA 402 state monitoring. In particular,
`NormalOperation` does not prove that the drive remains enabled or is moving;
ordinary commands and later drive faults do not automatically change it. A failure
after triggering Auto Setup still requires restart even though the activity is
`Failed`; check `autoSetupRestartRequired()` as well. A permitted new sequence can
start after failure once results are drained and recovery requirements are met.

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
serial commands (including `d`) while power-up or Auto Setup runs. Other callers must coordinate
their requests themselves; do not run concurrent power-up sequences on the same
client. This version has no cancellation/preemption command.

Fault, fault reaction, and Quick Stop states fail the sequence; it never resets
faults or exits Quick Stop automatically. Failure stops further sequence writes;
it does not automatically disable voltage. An outstanding SDO result is drained
before the sequence stops reporting busy. If `sdo.recoveryRequired()` is true, the existing
external SDO channel recovery procedure is required before starting again.

Behavior follows the local PD1C CANopen manual V1.1.0, pp. 40-41 (state machine),
98-99 (SDO), 323-324 (controlword/statusword), and 336-337 (operating mode).

## Auto Setup commissioning

Run Auto Setup during initial commissioning or after changing the motor/feedback
sensors, not on every startup. Before entering `a`, the motor must be unloaded,
free to rotate in both directions, and not touched during the procedure. Stop
NanoJ first. Enter `d` if needed and wait for the drive to report **Switch on
disabled**. The sequence rejects any other starting state; it does not disable
an already-enabled drive as part of its precondition check.

```cpp
motor.startAutoSetup(millis());
```

The existing `tick()` and `onSdoResult()` integration handles both sequences.
Only one sequence may run on a Motor at a time; SdoClient has no ownership layer.
Auto Setup uses the existing read/write helpers and shared drive-state command
helper. After the two precondition checks, its command order follows the chart
on page 28 of the PD1-C CANopen Technical Manual V1.1.0:

1. Read statusword and require Switch on disabled.
2. Read NanoJ Control 2300h (UNSIGNED32); require bit 0 clear.
3. Write Shutdown (6040h = 0006h); verify Ready to switch on and bits 9, 5, 0.
4. Set Auto Setup mode (6060h = FEh, signed -2).
5. Write Switch on (6040h = 0007h); verify Switched on and bits 9, 5, 4, 1, 0.
6. Write Enable operation (6040h = 000Fh); verify Operation enabled and bits
   9, 5, 4, 2, 1, 0. Additionally require bit 12 clear so a stale completion
   flag causes a stage timeout, not false success.
7. Read 6061h and confirm FEh. Poll until confirmed or the stage times out;
   do not trigger measurements before confirmation.
8. Write 6040h = 001Fh once to raise bit 4 and trigger measurements.
9. Poll until statusword bits 12, 9, 5, 4, 2, 1, 0 are set while Operation
   enabled. Record bit 10
   as encoder-index information; no index is not by itself a failure.
10. Disable voltage (6040h = 0000h) and confirm Switch on disabled.
11. Report completion and require a **manual drive restart**.

Parameters are saved automatically by the drive; the library sends no additional
save command and no automatic restart. Keep the Arduino running while restarting
the motor controller so it can observe the new boot-up frame. The sketch calls
`motor.onBootUp(frame)` on received frames; a boot-up from the correct node clears
the restart requirement after the sequence has finished. An ordinary heartbeat
does not clear it. A boot-up during the sequence fails the sequence instead.
This does not clear an SDO recovery requirement or re-enable the drive.

`autoSetupComplete()` means measurement and final disable verification succeeded.
`autoSetupRestartRequired()` remains set until the manual restart is observed.
`autoSetupMeasurementComplete()`, `autoSetupDisabledConfirmed()`,
`autoSetupIndexFound()`, `autoSetupLastState()`, `autoSetupError()`, and
`autoSetupLastResult(result)` expose the outcome. Completion/state information is
historical, not continuous monitoring.

The optional arguments to `startAutoSetup(now, measurementTimeoutMs,
stageTimeoutMs, sdoTimeoutMs, pollIntervalMs)` default to 120000, 5000, 1000, and
100 ms respectively. These are configurable application budgets, not timing
guarantees from the manual. The manual warns that Auto Setup can delay fieldbus
processing. Polling does not renew the measurement deadline.

Failures stop further sequence requests and drain outstanding results. They do
not prove standstill or automatically disable the motor. The measurement trigger
is never retried; once it is attempted, both sequence-start methods require a
manual restart before another attempt. Generic low-level commands remain
available after the sequence ends. Recover an uncertain SDO channel externally
before sending more SDO requests.

Manual references: pp. 26-28 and 79 for Auto Setup; p. 254 for NanoJ Control.

## Tests and builds

From the repository root, with a native C++11 compiler and assertions enabled:

```sh
mkdir -p tmp
g++ -std=c++11 -Wall -Wextra -Werror -pedantic tests/power_up_test.cpp ReadDiagnostics/*.cpp -o tmp/power_up_test
./tmp/power_up_test
g++ -std=c++11 -Wall -Wextra -Werror -pedantic tests/sdo_client_test.cpp ReadDiagnostics/*.cpp -o tmp/sdo_client_test
./tmp/sdo_client_test
g++ -std=c++11 -Wall -Wextra -Werror -pedantic tests/auto_setup_test.cpp ReadDiagnostics/*.cpp -o tmp/auto_setup_test
./tmp/auto_setup_test
```

On Windows, create `tmp` with PowerShell `New-Item -ItemType Directory -Force tmp`,
use `.exe` output names, and run those executables. In PowerShell, collect the
source files with `$sources = (Get-ChildItem ReadDiagnostics/*.cpp).FullName`
and pass `$sources` to `g++` in place of `ReadDiagnostics/*.cpp`.
Tests use mock CAN transport
and do not access a motor. They cover transitions, starting states, exclusive
shared-client busy handling, mode verification, polling, timeouts, rollover, late replies, faults,
SDO aborts, TX failure, and the existing SDO/controlword behavior.

All three suites have been compiled and linked with the split implementation using
Arduino ARM GCC, strict warnings, and `--specs=nosys.specs`. These ARM executables
were not run; use a native compiler with the commands above to execute the tests.
Auto Setup tests cover preconditions, the page-28 command order, mode confirmation
after enabling (including mismatch polling and timeout without triggering), index/no-index
completion, stale flags, faults, timeouts, lost trigger acknowledgements, disable
failure, late replies, and restart handling.
Runtime assertions and physical motor behavior have not been verified here.

To compile the sketch with the installed board core:

```sh
arduino-cli compile --fqbn arduino:renesas_uno:minima --build-path tmp/arduino-build ReadDiagnostics
```
