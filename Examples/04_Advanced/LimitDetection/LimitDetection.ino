/**
 * uStepper 8b - Limit detection
 *
 * Homes a linear rail without limit switches using encoder stall detection.
 * The motor first seeks the CW endpoint, then travels to the CCW endpoint and
 * reports the measured rail length.
 *
 * (C) uStepper ApS - www.ustepper.com
 * Released under Creative Commons Attribution-NonCommercial-ShareAlike 4.0
 * International.
 */

#include <uStepper8b.h>

#define FULL_STEPS_PER_REV        200
#define MICROSTEPS_PER_FULL_STEP  16
#define STEPS_PER_REV             ((float)FULL_STEPS_PER_REV * MICROSTEPS_PER_FULL_STEP)
#define RES                       (STEPS_PER_REV / 360.0f)  // steps per degree
#define STEPPRMM                  53.55f                    // steps per mm on the demo rail
#define MMPRSTEP                  (1.0f / STEPPRMM)
#define MMPRDEG                   (MMPRSTEP * RES)
#define STALLSENSITIVITY          0.9f

uStepper8b stepper;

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

  stepper.setCurrent(50);
  stepper.setMaxAcceleration(20000);
  stepper.setMaxVelocity(4000);
}

void loop()
{
  stepper.moveToEnd(CW, STALLSENSITIVITY);
  float railLength = stepper.moveToEnd(CCW, STALLSENSITIVITY);
  Serial.print(F("Rail length (mm): "));
  Serial.println(railLength * MMPRDEG, 1);

  while(1);
}
