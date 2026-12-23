/**
 * uStepper 8b - Compliant position
 *
 * Holds a position reference with a strict maximum counter-torque. Push the
 * shaft by hand: inside the yield band it behaves like a spring, outside it
 * applies a constant counter-torque toward the reference and returns when
 * released. Upload, push the shaft, and watch it return. Change TARGET_DEG and
 * upload again to test a position command.
 *
 * No serial commands are required. Keep the shaft free during reset: setup
 * briefly moves the shaft to check the motor connector orientation.
 *
 * The controller is a load-angle spring using the AS5600 encoder and the
 * TMC2209 step/dir interface (the 8b has no direct-current vector mode like
 * the S32).
 *
 * Advanced interactive tuning is available in
 * Examples/04_Advanced/CompliantPositionTuning/CompliantPositionTuning.ino.
 * It uses the same serial command names as the uStepper S32
 * CompliantPositionTuning example.
 *
 * (C) uStepper ApS - www.ustepper.com
 * Released under Creative Commons Attribution-NonCommercial-ShareAlike 4.0
 * International.
 */

#include <uStepper8b.h>

uStepper8b stepper;

#define FULL_STEPS_PER_REV 200
#define MICROSTEPS_PER_FULL_STEP 16  // 16 is recommended for COMPLIANT mode
#define RATED_TORQUE_NM    0.42f
#define RATED_CURRENT_A    1.7f
#define MAX_TORQUE_PCT     40.0f   // strict counter-torque limit, % of run-current scale
#define YIELD_BAND_DEG     2.0f    // spring/servo region around the reference
#define TARGET_DEG         0.0f    // try 90.0f to watch a position command
#define RESPONSE_LEVEL     3       // 1 soft .. 5 stiff
#define RUN_CURRENT_PCT    40
#define HOLD_CURRENT_PCT   15
#define DAMPING_TIME_S     0.012f  // velocity damping time constant

static float compliantStiffness(float torqueLimitPct, float yieldDeg, uint8_t responseLevel)
{
	// Same idea as the S32: automatic stiffness = torque limit / yield band,
	// limited to a stable maximum (5 %/deg on the 8b at its 500 Hz update rate).
	// The response presets scale the 8b spring stiffness because the 8b has no
	// integral action.
	static const float responseScale[5] = {0.50f, 0.75f, 1.00f, 1.30f, 1.60f};
	if(responseLevel < 1) responseLevel = 1;
	if(responseLevel > 5) responseLevel = 5;
	float yMin = torqueLimitPct / 5.0f;
	float y = (yieldDeg > yMin) ? yieldDeg : yMin;
	if(y < 0.02f) y = 0.02f;
	return (torqueLimitPct / y) * responseScale[responseLevel - 1];
}

void setup()
{
	Serial.begin(115200);

	stepper.setMotorFullSteps(FULL_STEPS_PER_REV);
	stepper.setMicrostepping(MICROSTEPS_PER_FULL_STEP);
	if(!stepper.setup(COMPLIANT, 0.0f, 0.75f, 3.0f, 0.0f, true, 0,
					  RUN_CURRENT_PCT, HOLD_CURRENT_PCT))
	{
		Serial.println(F("Setup failed"));
		while(1);
	}
	stepper.setCompliantTorqueLimit(MAX_TORQUE_PCT);
	stepper.setCompliantStiffness(compliantStiffness(MAX_TORQUE_PCT, YIELD_BAND_DEG, RESPONSE_LEVEL));
	stepper.setCompliantDampingTime(DAMPING_TIME_S);
	stepper.setCompliantMaxLoadAngle(60.0f);
	stepper.zeroCompliantPosition();
	stepper.setCompliantPosition(TARGET_DEG);
}

void loop()
{
	stepper.compliantService();

	Serial.print(F("pos=")); Serial.print(stepper.encoder.getAngleMoved(), 2);
	Serial.print(F(" deg  torque=")); Serial.print(stepper.getCompliantTorque(), 1);
	Serial.print(F(" %  load=")); Serial.print(stepper.getCompliantLoadAngle(), 1);
	Serial.print(F(" deg  target=")); Serial.print(stepper.getCompliantTarget(), 2);
	Serial.println(F(" deg"));
	delay(500);
}
