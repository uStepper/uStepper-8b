# Changelog

All notable changes to the uStepper 8b library.

## Version 1.1.0

- Add load-angle `COMPLIANT` position mode with bounded torque, velocity damping, run/hold current switching with load-angle compensation, ramped stiction-break assist, verified TMC2209 current writes and current-off hard back-drive recovery.
- Replace the TMC22xx bit-banged UART timing with a cycle-exact ATmega328PB implementation and add register read-back diagnostics.
- Add `setMicrostepping()` / `getMicrostepping()` with 1..256 microsteps per full step (default 256), driver read-back verification and stationary runtime changes.
- Make `setup()` return `bool` and validate mode, ramp, current and microstepping configuration before enabling the motor.
- Make `setMaxAcceleration()` / `setMaxVelocity()` overflow-safe, add applied-value getters and validate/clamp their inputs.
- Apply `setup()` run/hold current arguments in NORMAL and PID modes and fix direction-inversion configuration clobbering.
- Reorganize examples into `01_Basics`, `02_Control`, `03_Applications` and `04_Advanced`, add a `Microstepping` example and fix existing example defects.
- Make `setMotorFullSteps()` setup-time only, verify COMPLIANT/torque-mode register read-back, preserve PID/stall state across runtime microstepping changes and restore the original DropIn gain defaults.

## Version 1.0.0

- Initial release, based off of uStepper S-lite library version 1.2.1 (<https://github.com/uStepper/uStepper-S-lite/archive/refs/tags/1.2.1.zip>).
