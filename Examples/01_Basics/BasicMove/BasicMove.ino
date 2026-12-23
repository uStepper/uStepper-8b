/**
 * uStepper 8b - Basic move
 *
 * Moves the shaft one revolution, reverses at each end and prints the measured
 * angle. Change MICROSTEPS_PER_FULL_STEP to try another resolution; 16 keeps
 * the maximum step rate practical on the 8b.
 *
 * (C) uStepper ApS - www.ustepper.com
 * Released under Creative Commons Attribution-NonCommercial-ShareAlike 4.0
 * International.
 */

#include <uStepper8b.h>

uStepper8b stepper;

#define FULL_STEPS_PER_REV        200
#define MICROSTEPS_PER_FULL_STEP  16

void setup()
{
  Serial.begin(9600);

  stepper.setMotorFullSteps(FULL_STEPS_PER_REV);
  stepper.setMicrostepping(MICROSTEPS_PER_FULL_STEP);
  if(!stepper.setup(NORMAL))
  {
    Serial.println(F("Setup failed"));
    while(1);
  }

  stepper.setMaxAcceleration(2000);   // microsteps/s^2
  stepper.setMaxVelocity(1500);       // microsteps/s
}

void loop()
{
  static bool clockwise = true;

  if(!stepper.getMotorState())
  {
    stepper.moveAngle(clockwise ? 360.0f : -360.0f, HARD);
    clockwise = !clockwise;
  }

  Serial.print(F("Shaft angle: "));
  Serial.print(stepper.encoder.getAngleMoved(), 1);
  Serial.println(F(" deg"));
  delay(250);
}
