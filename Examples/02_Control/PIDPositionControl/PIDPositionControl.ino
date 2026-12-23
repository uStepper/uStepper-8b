/**
 * uStepper 8b - PID position control
 *
 * Demonstrates closed-loop position control with encoder feedback. The motor
 * makes one counter-clockwise revolution and the measured shaft angle is
 * printed continuously.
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
  Serial.begin(9600);

  stepper.setMotorFullSteps(FULL_STEPS_PER_REV);
  stepper.setMicrostepping(MICROSTEPS_PER_FULL_STEP);
  if(!stepper.setup(PID, 0.0f, 20.0f, 0.5f, 0.0f, true))
  {
    Serial.println(F("Setup failed"));
    while(1);
  }

  stepper.moveAngle(-360.0f, HARD);
}

void loop(void)
{
  Serial.println(stepper.encoder.getAngleMoved(), 2);
  delay(100);
}
