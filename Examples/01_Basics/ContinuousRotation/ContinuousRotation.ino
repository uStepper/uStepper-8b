/**
 * uStepper 8b - Continuous rotation
 *
 * Starts rotating continuously and accepts single-character serial commands:
 *   1 = CW, 2 = CCW, 3 = hard stop + brake, 4 = hard stop + freewheel,
 *   5 = soft stop + brake, 6 = soft stop + freewheel.
 *
 * (C) uStepper ApS - www.ustepper.com
 * Released under Creative Commons Attribution-NonCommercial-ShareAlike 4.0
 * International.
 */

#include <uStepper8b.h>

#define FULL_STEPS_PER_REV        200
#define MICROSTEPS_PER_FULL_STEP  16
#define MAXACCELERATION           1500   // microsteps/s^2
#define MAXVELOCITY               1100   // microsteps/s

uStepper8b stepper(MAXACCELERATION, MAXVELOCITY);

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

  Serial.println(F("1=CW 2=CCW 3=hard+brake 4=hard+free 5=soft+brake 6=soft+free"));
  stepper.runContinous(CCW);
}

void loop()
{
  if(!Serial.available())
  {
    return;
  }

  char cmd = (char)Serial.read();
  Serial.print(F("ACK "));
  Serial.println(cmd);

  switch(cmd)
  {
    case '1':
      stepper.runContinous(CW);
      break;
    case '2':
      stepper.runContinous(CCW);
      break;
    case '3':
      stepper.hardStop(HARD);
      break;
    case '4':
      stepper.hardStop(SOFT);
      break;
    case '5':
      stepper.softStop(HARD);
      break;
    case '6':
      stepper.softStop(SOFT);
      break;
    default:
      break;
  }
}
