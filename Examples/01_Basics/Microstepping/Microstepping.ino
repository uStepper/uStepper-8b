/**
 * uStepper 8b - Microstepping
 *
 * Selects the microstep resolution before setup(), reads it back and inspects
 * the applied ramp limits. Valid values are 1, 2, 4, 8, 16, 32, 64, 128 and
 * 256 (default 256). Lower values allow higher shaft speed because the 8b step
 * generator is limited to 100 kHz.
 *
 * (C) uStepper ApS - www.ustepper.com
 * Released under Creative Commons Attribution-NonCommercial-ShareAlike 4.0
 * International.
 */

#include <uStepper8b.h>

uStepper8b stepper;

#define FULL_STEPS_PER_REV        200
#define MICROSTEPS_PER_FULL_STEP  64
#define MOVE_DEGREES              90.0f
#define MAX_ACCEL_REV_S2          50.0f
#define MAX_VELOCITY_REV_S        1.0f

void setup()
{
  Serial.begin(9600);

  stepper.setMotorFullSteps(FULL_STEPS_PER_REV);
  if(!stepper.setMicrostepping(MICROSTEPS_PER_FULL_STEP))
  {
    Serial.println(F("Unsupported microstepping value, keeping default"));
  }

  if(!stepper.setup(NORMAL))
  {
    Serial.println(F("Setup failed"));
    while(1);
  }

  float stepsPerRev = (float)(FULL_STEPS_PER_REV * stepper.getMicrostepping());
  bool accelOk = stepper.setMaxAcceleration(MAX_ACCEL_REV_S2 * stepsPerRev);
  bool velOk = stepper.setMaxVelocity(MAX_VELOCITY_REV_S * stepsPerRev);

  Serial.print(F("Microsteps/full step: "));
  Serial.println(stepper.getMicrostepping());
  Serial.print(F("Applied max acceleration (microsteps/s^2): "));
  Serial.print(stepper.getMaxAcceleration(), 1);
  Serial.println(accelOk ? F("") : F(" (clamped)"));
  Serial.print(F("Applied max velocity (microsteps/s): "));
  Serial.print(stepper.getMaxVelocity(), 1);
  Serial.println(velOk ? F("") : F(" (clamped)"));

  stepper.moveAngle(MOVE_DEGREES);
}

void loop()
{
  Serial.print(F("Shaft angle: "));
  Serial.print(stepper.encoder.getAngleMoved(), 1);
  Serial.println(F(" deg"));
  delay(500);
}
