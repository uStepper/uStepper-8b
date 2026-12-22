# uStepper 8b

The uStepper 8b library provides smooth second-order motion profiling, encoder
feedback, closed-loop PID position control, stall detection/homing, drop-in
step/direction operation with EEPROM-stored tuning and RC servo outputs for the
uStepper 8b board (ATmega328PB + TMC2208/TMC2209 + AS5600). Tested with Arduino
IDE 2.3.7.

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
| Use the board as a step-stick replacement | [Use drop-in mode](https://ustepper.com/docs/ustepper8b/html/guides/drop-in.html) · [EEPROM & drop-in CLI](https://ustepper.com/docs/ustepper8b/html/reference/eeprom-and-cli.html) |
| Drive RC servos from a digital pin | [Servo outputs](https://ustepper.com/docs/ustepper8b/html/concepts/servo-outputs.html) · [Drive RC servos](https://ustepper.com/docs/ustepper8b/html/guides/rc-servo.html) |
| Look up an API method, unit, constant or state code | [API reference](https://ustepper.com/docs/ustepper8b/html/reference/api/index.html) · [Constants, units & codes](https://ustepper.com/docs/ustepper8b/html/reference/constants-and-codes.html) |
| Browse complete, runnable sketches | [Example gallery](https://ustepper.com/docs/ustepper8b/html/reference/examples/index.html) |
| Fix an upload, magnet, PID or drop-in problem | [Troubleshooting](https://ustepper.com/docs/ustepper8b/html/troubleshooting.html) |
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
   `Bounce`, select the port and upload. Keep the shaft free at reset: `setup()`
   briefly moves the motor to check the connector orientation.

A minimal sketch:

```cpp
#include <uStepper8b.h>

uStepper8b stepper;

void setup() {
  Serial.begin(9600);
  stepper.setup();                  // NORMAL mode, 3200 steps/rev, encoder home
  stepper.setMaxAcceleration(2000); // steps/s²
  stepper.setMaxVelocity(1500);     // steps/s (~28 RPM at 3200 steps/rev)
  stepper.moveSteps(3200, CW, HARD); // one revolution, hold at the end
}

void loop() {}
```

Notes:

- The library supports only the **ATmega328PB**; select the uStepper 8b board.
- The examples use **9600 baud** on the Serial Monitor. In `DROPIN` mode
  `setup()` sets `Serial` to 9600 itself and waits 10 seconds before printing
  its CLI help.
- `uStepperSLite` is kept as an alias for `uStepper8b`; new sketches should
  include `<uStepper8b.h>`.

## Choosing a control mode

The mode passed to `setup(mode, stepsPerRevolution, ...)` is selected when the
sketch starts. To change it, reset with a different `setup()` call.

| Mode | Use it for | Notes |
|---|---|---|
| [`NORMAL`](https://ustepper.com/docs/ustepper8b/html/concepts/control-modes.html) | Simple moves, speed control, sensorless homing with stall detection | Default open-loop second-order motion profile. The encoder is sampled for position readout and stall detection, but does not correct the motion |
| [`PID`](https://ustepper.com/docs/ustepper8b/html/guides/pid-tuning.html) | Closed-loop position control and holding under load | Encoder feedback corrects the profile target at 500 Hz. Uses the P and I gains; the D term is stored but not applied in version 1.0.0 |
| [`DROPIN`](https://ustepper.com/docs/ustepper8b/html/guides/drop-in.html) | Replacing a step-stick on an existing 3D-printer or CNC controller | External STEP/DIR/ENABLE signals drive the closed-loop correction. Motion API calls are ignored; gains/currents/invert are stored in EEPROM and edited through the serial CLI |

## Repository layout

| Path | Contents |
|---|---|
| `src/` | Library sources: `uStepper8b` (motion, PID, stall, drop-in CLI), `uStepperEncoder` (AS5600), `Tmc22xx` driver, `uStepperServo`, `i2cMaster`, the assembly step generator `stepGenerator.S` and the `uStepperSLite.h` compatibility header |
| `Examples/` | Six runnable sketches (see below and the [example gallery](https://ustepper.com/docs/ustepper8b/html/reference/examples/index.html)) |
| `extras/` | Change log text and additional reference material |
| `keywords.txt`, `library.properties` | Arduino library metadata |

Examples are grouped by purpose in the manual:

- **Basics** — `Bounce`: move one revolution back and forth and print the angle.
- **Motion** — `Continous`: continuous rotation plus the four stop/hold modes over serial.
- **Control** — `PIDPositionControl`: closed-loop PID revolution; `LimitDetection`: stall-detection homing at both rail ends.
- **Applications** — `DropIn`: drop-in mode with its serial tuning CLI; `uStepperServo`: RC servo output from serial input.

## Known limitations

- **PID uses P and I only:** the D gain is accepted and stored but not applied by
  the current PID calculation. See [Tune PID position control](https://ustepper.com/docs/ustepper8b/html/guides/pid-tuning.html).
- **`encoder.getSpeed()` returns 0** in version 1.0.0; the speed filter in the
  Timer1 interrupt is disabled. Measure `getAngleMoved()` over time instead.
- **Current arguments to `setup()` are drop-in defaults only:** `runCurrent` and
  `holdCurrent` passed to `setup()` are stored in the EEPROM drop-in settings.
  In `NORMAL` and `PID` modes call `setCurrent()` after `setup()` to change the
  driver current.
- **DROPIN settings are persistent:** a valid EEPROM record overrides the
  gains/currents/invert passed to `setup()`. Tune through the CLI or clear the
  EEPROM record; there is no public erase API. `setup(DROPIN, ...)` waits 10 s
  before starting the CLI.
- **Timers and setup side effects:** Timer1 (500 Hz), Timer3 (100 kHz) and
  Timer0 (servo pulses while refreshing) are used by the library. `setup()`
  moves the motor briefly for the connector orientation check and sets the
  encoder home. Keep the shaft free at reset.
- **TMC22xx read-back is not implemented:** current getters return the stored
  configuration codes, not a read-back from the driver.
- **No torque/vector control or Modbus** on this board/library.

The manual's [Troubleshooting](https://ustepper.com/docs/ustepper8b/html/troubleshooting.html)
page covers upload/port issues, motion and PID problems, magnet diagnostics,
stall/homing, drop-in CLI behaviour, servo outputs and checks notes on the
checked-in examples (including a duplicate `stepper` declaration in `Continous`
and an uninitialised first print in `LimitDetection`).

## Changelog

See [CHANGELOG.md](CHANGELOG.md) for the version history, or the manual's
[Release notes](https://ustepper.com/docs/ustepper8b/html/releases.html).

## License

<a rel="license" href="http://creativecommons.org/licenses/by-nc-sa/4.0/"><img alt="Creative Commons License" style="border-width:0" src="https://i.creativecommons.org/l/by-nc-sa/4.0/88x31.png" /></a><br /><span xmlns:dct="http://purl.org/dc/terms/" property="dct:title">uStepper</span> by <a xmlns:cc="http://creativecommons.org/ns#" href="www.ustepper.com" property="cc:attributionName" property="cc:attributionURL">uStepper</a> is licensed under a <a rel="license" href="http://creativecommons.org/licenses/by-nc-sa/4.0/">Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International License</a>.
