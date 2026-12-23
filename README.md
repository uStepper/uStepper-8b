# uStepper 8b

The uStepper 8b library (version 1.1.0) provides smooth second-order motion
profiling, microstepping configuration, encoder feedback, closed-loop PID
position control, torque-limited compliant position, stall detection/homing,
drop-in step/direction operation with EEPROM-stored tuning and RC servo
outputs for the uStepper 8b board (ATmega328PB + TMC2208/TMC2209 + AS5600).
Tested with Arduino IDE 2.3.7.

**[uStepper 8b Technical Manual](https://ustepper.com/docs/ustepper8b/html/index.html)** ·
[Getting started](https://ustepper.com/docs/ustepper8b/html/getting-started/index.html) ·
[API reference](https://ustepper.com/docs/ustepper8b/html/reference/api/index.html) ·
[Example gallery](https://ustepper.com/docs/ustepper8b/html/reference/examples/index.html)

## Documentation

The [uStepper 8b Technical Manual](https://ustepper.com/docs/ustepper8b/html/index.html)
is the single home for concepts, how-to guides, the complete API reference, the
EEPROM/CLI reference and example documentation. It has full-text search and a
dark mode.

| I want to… | Read |
|---|---|
| Install the hardware package and library, and run my first sketch | [Getting started](https://ustepper.com/docs/ustepper8b/html/getting-started/index.html) · [Your first sketch](https://ustepper.com/docs/ustepper8b/html/getting-started/first-sketch.html) |
| Understand the modes and how the board works | [Concepts](https://ustepper.com/docs/ustepper8b/html/concepts/index.html) · [Control modes](https://ustepper.com/docs/ustepper8b/html/concepts/control-modes.html) |
| Move the motor, set speed, acceleration and units | [Move the motor](https://ustepper.com/docs/ustepper8b/html/guides/move-motor.html) · [Motion & units](https://ustepper.com/docs/ustepper8b/html/concepts/motion-and-units.html) · [Speed, acceleration & units](https://ustepper.com/docs/ustepper8b/html/guides/speed-and-limits.html) |
| Stop the motor, hold position or set currents | [Stop, hold & current](https://ustepper.com/docs/ustepper8b/html/guides/stop-and-hold.html) |
| Read the encoder, check the magnet or detect stalls | [Encoder & PID](https://ustepper.com/docs/ustepper8b/html/concepts/encoder-and-pid.html) · [Read feedback & detect stalls](https://ustepper.com/docs/ustepper8b/html/guides/feedback-and-stalls.html) |
| Use closed-loop PID position control | [Tune PID position control](https://ustepper.com/docs/ustepper8b/html/guides/pid-tuning.html) |
| Hold position with a torque limit that yields when pushed | [Compliant position](https://ustepper.com/docs/ustepper8b/html/concepts/compliant-position.html) - [Tune compliant position](https://ustepper.com/docs/ustepper8b/html/guides/compliant-position.html) - [Compliant controller in detail](https://ustepper.com/docs/ustepper8b/html/reference/compliant-control.html) |
| Use the board as a step-stick replacement | [Use drop-in mode](https://ustepper.com/docs/ustepper8b/html/guides/drop-in.html) · [EEPROM & drop-in CLI](https://ustepper.com/docs/ustepper8b/html/reference/eeprom-and-cli.html) |
| Drive RC servos from a digital pin | [Servo outputs](https://ustepper.com/docs/ustepper8b/html/concepts/servo-outputs.html) · [Drive RC servos](https://ustepper.com/docs/ustepper8b/html/guides/rc-servo.html) |
| Look up an API method, unit, constant or state code | [API reference](https://ustepper.com/docs/ustepper8b/html/reference/api/index.html) · [Constants, units & codes](https://ustepper.com/docs/ustepper8b/html/reference/constants-and-codes.html) |
| Browse complete, runnable sketches | [Example gallery](https://ustepper.com/docs/ustepper8b/html/reference/examples/index.html) |
| Fix an upload, magnet, PID, compliant or drop-in problem | [Troubleshooting](https://ustepper.com/docs/ustepper8b/html/troubleshooting.html) |
| See what changed in a release | [Release notes](https://ustepper.com/docs/ustepper8b/html/releases.html) |

## Quick start

The [Getting started guide](https://ustepper.com/docs/ustepper8b/html/getting-started/index.html)
covers the installation and first sketch in detail.

1. In Arduino IDE, open **File → Preferences** and add this URL to
   **Additional Boards Manager URLs**:
   `https://raw.githubusercontent.com/uStepper/uStepperHardware/master/package_ustepper_index.json`
2. Open **Tools → Board → Boards Manager…**, search for **uStepper**, install
   the package by **uStepper ApS**, then select **Tools → Board → uStepper 8b**.
3. Open **Sketch → Include Library → Manage Libraries…**, search for
   **uStepper 8b** and install it.
4. On macOS and some Windows systems install the Silicon Labs **CP210x VCP
   driver** so the board's USB-serial port appears under **Tools → Port**:
   <https://www.silabs.com/software-and-tools/usb-to-uart-bridge-vcp-drivers?tab=downloads>.
5. Open an example from **File → Examples → uStepper 8b**, starting with
   `01_Basics -> BasicMove`, select the port and upload. Keep the shaft free at reset: `setup()`
   briefly moves the motor to check the connector orientation.

A minimal sketch:

```cpp
#include <uStepper8b.h>

uStepper8b stepper;

void setup() {
  Serial.begin(9600);
  stepper.setMicrostepping(16);     // optional; default is 256, 16 allows higher speed
  if (!stepper.setup(NORMAL)) {     // NORMAL mode, encoder home
    Serial.println(F("Setup failed"));
    while (1);
  }
  stepper.setMaxAcceleration(2000); // microsteps/s^2
  stepper.setMaxVelocity(1500);     // microsteps/s
  stepper.moveAngle(360.0f, HARD);  // one revolution, hold at the end
}

void loop() {}
```

Notes:

- The library supports only the **ATmega328PB**; select the uStepper 8b board.
- Most examples use **9600 baud**; the `COMPLIANT` examples use **115200 baud**
  on the Serial Monitor. In `DROPIN` mode `setup()` sets `Serial` to 9600
  itself and waits 10 seconds before printing its CLI help.
- `setup()` returns `false` when the mode, current settings, microstepping
  resolution or driver configuration are invalid. Ramp limits are validated by
  `setMaxAcceleration()` and `setMaxVelocity()`.
- The microstepping default is **256**. Lower resolutions give higher maximum
  shaft speed because the 8b step generator runs at 100 kHz. Select the
  resolution with `setMicrostepping()` before `setup()`, or while stationary
  after `setup()`.
- `uStepperSLite` is kept as an alias for `uStepper8b`; new sketches should
  include `<uStepper8b.h>`.

## Choosing a control mode

The mode passed to `setup(mode, stepsPerRevolution, ...)` is selected when the
sketch starts. To change it, reset with a different `setup()` call.

| Mode | Use it for | Notes |
|---|---|---|
| [`NORMAL`](https://ustepper.com/docs/ustepper8b/html/concepts/control-modes.html) | Simple moves, speed control, sensorless homing with stall detection | Default open-loop second-order motion profile. The encoder is sampled for position readout and stall detection, but does not correct the motion |
| [`PID`](https://ustepper.com/docs/ustepper8b/html/guides/pid-tuning.html) | Closed-loop position control and holding under load | Encoder feedback corrects the profile target at 500 Hz. Uses the P and I gains; the D term is stored but not applied in the current release |
| [`COMPLIANT`](https://ustepper.com/docs/ustepper8b/html/guides/compliant-position.html) | Compliant spring position hold, e.g. a shaft that yields under external force and returns when released | Load-angle spring using step/dir and the AS5600; bounded torque, velocity damping, automatic run/hold current switching, a ramped stiction-break assist and bounded current-off recovery freewheel. Call `compliantService()` in `loop()`. Same tuning command names as the S32. Not the S32 direct-current/vector controller |
| [`DROPIN`](https://ustepper.com/docs/ustepper8b/html/guides/drop-in.html) | Replacing a step-stick on an existing 3D-printer or CNC controller | External STEP/DIR/ENABLE signals drive the closed-loop correction. Motion API calls are ignored; gains/currents/invert are stored in EEPROM and edited through the serial CLI |

## Repository layout

| Path | Contents |
|---|---|
| `src/` | Library sources: `uStepper8b` (motion, PID, compliant controller, stall, drop-in CLI), `uStepperEncoder` (AS5600), `Tmc22xx` driver (with UART read-back, verified microstepping and torque-mode setup), `uStepperServo`, `i2cMaster`, the assembly step generator `stepGenerator.S`, the cycle-exact TMC software UART `tmcUart.S` and the `uStepperSLite.h` compatibility header |
| `Examples/` | Nine example sketches grouped into `01_Basics`, `02_Control`, `03_Applications` and `04_Advanced` (see below and the [example gallery](https://ustepper.com/docs/ustepper8b/html/reference/examples/index.html)) |
| `extras/` | Change log text and additional reference material |
| `keywords.txt`, `library.properties` | Arduino library metadata |

Examples are grouped by purpose like the S32 library:

- **01_Basics** - `BasicMove`: move one revolution back and forth and print the angle; `ContinuousRotation`: continuous rotation plus the four stop/hold modes over serial; `Microstepping`: select a microstep resolution and inspect the applied ramp limits.
- **02_Control** - `PIDPositionControl`: closed-loop PID revolution; `CompliantPosition`: minimal compliant spring hold (no serial commands needed, same layout as the S32 example).
- **03_Applications** - `DropIn`: drop-in mode with its serial tuning CLI; `uStepperServo`: RC servo output from serial input.
- **04_Advanced** - `LimitDetection`: stall-detection homing at both rail ends; `CompliantPositionTuning`: interactive compliant tuning with the same serial command names as the S32 (`p`, `l`, `y`, `m`, `g`, `k`, `z`, `t0`, `s`, `h`).

## Known limitations

- **PID uses P and I only:** the D gain is accepted and stored but not applied by
  the current PID calculation. See [Tune PID position control](https://ustepper.com/docs/ustepper8b/html/guides/pid-tuning.html).
- **`encoder.getSpeed()` returns 0** in the current release; the speed filter in
  the Timer1 interrupt is disabled. Measure `getAngleMoved()` over time instead.
- **Current arguments:** `runCurrent` and `holdCurrent` passed to `setup()` are
  applied in `NORMAL`, `PID` and `COMPLIANT` modes. In `DROPIN` they are stored
  in the EEPROM drop-in settings, and a valid EEPROM record takes precedence.
- **Microstepping and setup units:** `setMicrostepping()` accepts 1, 2, 4, 8,
  16, 32, 64, 128 or 256. `setup()` with no explicit steps/rev uses
  `motorFullSteps * getMicrostepping()`. Legacy calls such as
  `setup(NORMAL, 3200.0f)` select 16 microsteps when consistent; an explicit
  value that conflicts with a previous `setMicrostepping()` makes `setup()`
  return `false`. Ramp limits and speeds are in current microsteps per second.
- **Motor full steps are setup-time configuration:** call
  `setMotorFullSteps()` before `setup()`. Changing it after setup would require
  reinterpreting the hardware phase and pulse history, so it returns `false`
  and requires a fresh setup.
- **DROPIN settings are persistent:** a valid EEPROM record overrides the
  gains/currents/invert passed to `setup()`. Tune through the CLI or clear the
  EEPROM record; there is no public erase API. `setup(DROPIN, ...)` waits 10 s
  before starting the CLI.
- **Timers and setup side effects:** Timer1 (500 Hz), Timer3 (100 kHz) and
  Timer0 (servo pulses while refreshing) are used by the library. `setup()`
  moves the motor briefly for the connector orientation check and sets the
  encoder home unless `setHome=false` is passed. Keep the shaft free at reset.
- **TMC22xx read-back:** `Tmc22xx::readRegister()` is available for diagnostics
  (IFCNT, DRV_STATUS, configuration registers), and microstepping changes are
  verified by reading GCONF/CHOPCONF back. Current getters still return the
  stored configuration codes rather than reading the driver. TMC2208 boards do
  not support the TMC2209 SpreadCycle chopper used by `COMPLIANT` mode.
- **No direct-current torque/vector control:** the TMC2209 is step/dir only. `COMPLIANT` mode is a lower-bandwidth load-angle software spring; expect coarser torque and limited speed compared with the uStepper S32. No Modbus on this board/library.

### COMPLIANT mode notes

`COMPLIANT` mode recommends 16 microsteps/full step (`setMotorFullSteps(200)`,
`setMicrostepping(16)`, then `setup(COMPLIANT, ...)`); other resolutions are
accepted, but higher settings reduce the available shaft speed because the
compliant step follower is limited to 25 kHz. The driver is reconfigured to
SpreadCycle and no interpolation at setup, the AS5600 fast filter is enabled,
and `setup()` verifies the driver configuration by read-back. Stiffness and
torque limit are percent of the run-current maximum torque; the default 60 deg
max load angle caps usable torque at 86.6 % of the active current scale.
The examples use 40 % run / 15 % hold current: `compliantService()` (required
in `loop()`) keeps the hold current while the shaft is stationary and the
spring demand fits well inside the hold-current capability, and switches to the
run current while the target is moving or a significant torque is requested.
Hold-current load-angle compensation preserves the spring stiffness until the
hold current saturates. `setCompliantCurrent(runPercent, holdPercent)` changes
this at runtime. Velocity damping (`setCompliantDampingTime`, default 0.012 s),
a ramped stiction-break assist and a 5 %/deg automatic stiffness cap keep the
free decoupled motor stable and hold against cogging at the 500 Hz loop rate;
both examples use these settings. Current-register writes are verified through
DRV_STATUS.CS_ACTUAL and retried if needed. If the field falls more
than 140 deg behind the rotor during a hard back-drive, the controller enters a
bounded current-off recovery (up to 500 ms): `compliantService()` zeroes the
coil current while keeping the driver enabled so the TMC2209 step phase stays
aligned while the step follower catches up, then restores hold current once the
shaft slows. The TMC2209 UART runs at a fixed ~326 kbit/s with interrupts
disabled per datagram; `Tmc22xx::readRegister()` is available for diagnostics
and configuration verification (IHOLD_IRUN is write-only; use
DRV_STATUS.CS_ACTUAL to verify the applied current).

The two compliant examples mirror the uStepper S32 layout:

- `Examples/02_Control/CompliantPosition`: minimal setup with `MAX_TORQUE_PCT`,
  `YIELD_BAND_DEG`, `TARGET_DEG` and `RESPONSE_LEVEL` defines, no serial
  commands. It prints position, torque, load angle and target every 500 ms.
- `Examples/04_Advanced/CompliantPositionTuning`: interactive serial tuning with the same
  command names as the S32 `CompliantPositionTuning` example:
  `p<deg>`, `l<pct>`, `y<deg>`, `m<steps>,<torqueNm>,<currentA>` (motor full steps require a fresh setup), `g<1..5>`,
  `k<kp>,<ki>`, `z`, `t0`, `s`, `h`. The 8b has no integral action, so `ki` is
  accepted for compatibility and ignored; `g` presets scale the spring
  stiffness (1 soft .. 5 stiff). `t0` zeroes the coil current while keeping
  the driver enabled; the next `p`/`l`/`y`/`g`/`k` command restores the saved
  current and torque limit. 8b-specific extras are `c<run>,<hold>` current,
  `d<0|1>` driver off/on, `q<hz>` stream and `i` TMC diagnostics.

The manual's [Troubleshooting](https://ustepper.com/docs/ustepper8b/html/troubleshooting.html)
page covers upload/port issues, motion, PID and compliant-position problems,
magnet diagnostics, stall/homing, drop-in CLI behaviour, servo outputs and
verified example notes. Compliant position is documented in
[Compliant position](https://ustepper.com/docs/ustepper8b/html/concepts/compliant-position.html),
[Tune compliant position](https://ustepper.com/docs/ustepper8b/html/guides/compliant-position.html)
and [Compliant controller in detail](https://ustepper.com/docs/ustepper8b/html/reference/compliant-control.html).

## Changelog

See [CHANGELOG.md](CHANGELOG.md) for the version history, or the manual's
[Release notes](https://ustepper.com/docs/ustepper8b/html/releases.html).

## License

<a rel="license" href="http://creativecommons.org/licenses/by-nc-sa/4.0/"><img alt="Creative Commons License" style="border-width:0" src="https://i.creativecommons.org/l/by-nc-sa/4.0/88x31.png" /></a><br /><span xmlns:dct="http://purl.org/dc/terms/" property="dct:title">uStepper</span> by <a xmlns:cc="http://creativecommons.org/ns#" href="www.ustepper.com" property="cc:attributionName" property="cc:attributionURL">uStepper</a> is licensed under a <a rel="license" href="http://creativecommons.org/licenses/by-nc-sa/4.0/">Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International License</a>.
