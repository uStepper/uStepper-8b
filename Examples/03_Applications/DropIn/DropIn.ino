/**
 * uStepper 8b - Drop-in mode
 *
 * Replaces a step/direction driver on a 3D printer or CNC controller.
 *
 * Pin connections:
 *   Controller Enable -> D2
 *   Controller Step   -> D3
 *   Controller Dir    -> D4
 *   GND               -> GND
 *
 * The microstep resolution must match the external controller. It is selected
 * before setup(); 16 is the common default. setup(DROPIN) waits 10 seconds
 * before starting the serial tuning CLI.
 *
 * (C) uStepper ApS - www.ustepper.com
 * Released under Creative Commons Attribution-NonCommercial-ShareAlike 4.0
 * International.
 */

#include <uStepper8b.h>

uStepper8b stepper;

#define FULL_STEPS_PER_REV        200
#define MICROSTEPS_PER_FULL_STEP  16

void setup(void)
{
  stepper.setMotorFullSteps(FULL_STEPS_PER_REV);
  stepper.setMicrostepping(MICROSTEPS_PER_FULL_STEP);
  // Keep the original DropIn tuning defaults: P=50, I=1, D=0.
  if(!stepper.setup(DROPIN, 0.0f, 50.0f, 1.0f, 0.0f, true, 0, 50, 30))
  {
    while(1);
  }
}

void loop()
{
  stepper.dropinCli();
}
