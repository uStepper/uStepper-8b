/**
 * uStepper 8b - compliant position example (interactive tuning)
 *
 * Holds a position reference with a strictly enforced torque limit. Inside
 * the yield band the controller behaves like a spring; outside it the
 * counter-torque is limited and the shaft yields smoothly and returns when
 * released. The 8b is a load-angle spring using the TMC2209 step/dir
 * interface and the AS5600 encoder (no direct-current vector mode like the
 * S32).
 *
 * Serial commands (115200 baud, newline) use the same names as the uStepper
 * S32 CompliantPositionTuning example:
 *   p<deg>   position reference (default 0)
 *   l<pct>   strict maximum counter-torque (default 100 % of run-current scale)
 *   y<deg>   yield band in mechanical degrees (default 2.0; the effective
 *            band is max(configured, limit/5 %/deg) for loop stability)
 *   m<steps>,<torqueNm>,<currentA>  motor (default 200,0.42,1.7; motor full steps are setup-time only)
 *   g<1..5>  response preset (1 soft ... 5 stiff; default 3)
 *   k<kp>,<ki>  custom gains (Kd off; ki is accepted for S32 compatibility
 *            and ignored because the 8b controller has no integral action)
 *   z        zero position at the current shaft angle
 *   t0       release torque (zero current freewheel; next p/l/y/g/k re-engages)
 *   s        status
 *   h        help
 *
 * 8b-specific additions:
 *   c<run>,<hold>  run/hold current in percent (default 40,15)
 *   d<0|1>   driver outputs off/on (test/calibration aid)
 *   q<hz>    compact stream (<=100 Hz, q0 off)
 *   i        TMC2209 diagnostics (IFCNT, CHOPCONF, GCONF, DRV_STATUS)
 *
 * Manual stiffness is capped automatically in the automatic-gain presets so
 * the control stays stable; the plateau still starts at the limit.
 *
 * Rated torque/current defaults: 0.42 N.m / 1.7 A.
 */

#include <uStepper8b.h>

uStepper8b stepper;

static char line[64];
static uint8_t len = 0;
static uint32_t lastPrint = 0;
static uint16_t streamHz = 0;
static uint32_t streamLastUs = 0;

static float torqueLimitPct = 100.0f;
static float savedTorqueLimitPct = 100.0f;
static float yieldBandDeg = 2.0f;
static uint8_t responseLevel = 3;
static bool useManualKp = false;
static float manualKp = 5.0f;
static bool motorEnabled = true;
static bool torqueReleased = false;
static uint8_t runCurrentPct = 40;
static uint8_t holdCurrentPct = 15;

static const float responseScale[5] = {0.50f, 0.75f, 1.00f, 1.30f, 1.60f};
static const float MAX_STIFFNESS_PCT_PER_DEG = 5.0f;
static const float DAMPING_TIME_S = 0.012f;

static float effectiveStiffness()
{
	if(useManualKp)
	{
		return (manualKp > 0.02f) ? manualKp : 0.02f;
	}
	float yMin = torqueLimitPct / MAX_STIFFNESS_PCT_PER_DEG;
	float y = (yieldBandDeg > yMin) ? yieldBandDeg : yMin;
	if(y < 0.02f) y = 0.02f;
	uint8_t level = responseLevel;
	if(level < 1) level = 1;
	if(level > 5) level = 5;
	return (torqueLimitPct / y) * responseScale[level - 1];
}

static float effectiveYieldBand()
{
	if(useManualKp)
	{
		float kp = (manualKp > 0.02f) ? manualKp : 0.02f;
		return torqueLimitPct / kp;
	}
	float yMin = torqueLimitPct / MAX_STIFFNESS_PCT_PER_DEG;
	float y = (yieldBandDeg > yMin) ? yieldBandDeg : yMin;
	if(y < 0.02f) y = 0.02f;
	uint8_t level = responseLevel;
	if(level < 1) level = 1;
	if(level > 5) level = 5;
	return y / responseScale[level - 1];
}

static void applyStiffness()
{
	stepper.setCompliantStiffness(effectiveStiffness());
}

static void ensureTorque()
{
	if(!motorEnabled)
	{
		stepper.enableMotor();
		motorEnabled = true;
		// A driver disable may have been issued while torque was released.
	}
	if(torqueReleased)
	{
		stepper.setCompliantCurrent(runCurrentPct, holdCurrentPct);
		torqueLimitPct = savedTorqueLimitPct;
		stepper.setCompliantTorqueLimit(torqueLimitPct);
		torqueReleased = false;
		applyStiffness();
	}
}

static void printStreamLine()
{
	long posC = lroundf(stepper.encoder.getAngleMoved() * 100.0f);
	long tgtC = lroundf(stepper.getCompliantTarget() * 100.0f);
	long errC = lroundf(stepper.getPidError() * stepper.stepToAngle * 100.0f);
	long loadD = lroundf(stepper.getCompliantLoadAngle() * 10.0f);
	long trqD = lroundf(stepper.getCompliantTorque() * 10.0f);
	uint8_t flags = 0;
	if(stepper.compliantCurrentHigh) flags |= 0x01;
	if(stepper.compliantMotionTicks > 0) flags |= 0x02;
	if(stepper.compliantRecovering) flags |= 0x04;
	if(stepper.compliantFreewheelTicks > 0) flags |= 0x08;
	if(stepper.compliantKickTicks > 0) flags |= 0x10;

	Serial.print(F("D "));
	Serial.print(millis());
	Serial.print(' '); Serial.print(posC);
	Serial.print(' '); Serial.print(tgtC);
	Serial.print(' '); Serial.print(errC);
	Serial.print(' '); Serial.print(loadD);
	Serial.print(' '); Serial.print(trqD);
	Serial.print(' '); Serial.print((long)stepper.compliantStepCount);
	Serial.print(' '); Serial.println(flags);
}

static void printStatus()
{
	Serial.print(F("pos=")); Serial.print(stepper.encoder.getAngleMoved(), 2);
	Serial.print(F(" deg  target=")); Serial.print(stepper.getCompliantTarget(), 2);
	Serial.print(F(" deg  err=")); Serial.print(stepper.getPidError() * stepper.stepToAngle, 2);
	Serial.print(F(" deg  torque=")); Serial.print(stepper.getCompliantTorque(), 1);
	Serial.print(F(" %  load=")); Serial.print(stepper.getCompliantLoadAngle(), 1);
	Serial.print(F(" deg  y=")); Serial.print(yieldBandDeg, 2);
	Serial.print(F(" deg  yEff=")); Serial.print(effectiveYieldBand(), 2);
	Serial.print(F(" deg  vel=")); Serial.print(stepper.getCompliantVelocity(), 1);
	Serial.print(F(" deg/s  hi=")); Serial.print(stepper.compliantCurrentHigh ? 1 : 0);
	Serial.print(F(" g=")); Serial.println(responseLevel);
}

static void printTmcInfo()
{
	int32_t ifcnt = 0, drv = 0, chop = 0, gconf = 0;
	bool okI = stepper.driver.readRegister(0x02, &ifcnt);
	bool okD = stepper.driver.readRegister(0x6F, &drv);
	bool okC = stepper.driver.readRegister(0x6C, &chop);
	bool okG = stepper.driver.readRegister(0x00, &gconf);

	Serial.print(F("TMC read ifcnt=")); Serial.print(okI ? ifcnt : -1);
	Serial.print(F(" chopconf=")); Serial.print(okC ? (uint32_t)chop : 0, HEX);
	Serial.print(F(" gconf=")); Serial.print(okG ? (uint32_t)gconf : 0, HEX);
	Serial.print(F(" drv=")); Serial.print(okD ? (uint32_t)drv : 0, HEX);
	if(okD)
	{
		// DRV_STATUS: CS_ACTUAL [20:16], STST bit 31, STEALTH bit 30,
		// temperature flags T150/T143/T120 bits 10/9/8, OT/OTPW bits 1/0.
		Serial.print(F(" [cs=")); Serial.print((drv >> 16) & 0x1F);
		Serial.print(F(" stst=")); Serial.print((drv >> 31) & 1);
		Serial.print(F(" stealth=")); Serial.print((drv >> 30) & 1);
		Serial.print(F(" otpw=")); Serial.print((drv & 0x01) ? 1 : 0);
		Serial.print(F(" ot=")); Serial.print((drv & 0x02) ? 1 : 0);
		Serial.print(F(" t120=")); Serial.print((drv & 0x100) ? 1 : 0);
		Serial.print(F(" t143=")); Serial.print((drv & 0x200) ? 1 : 0);
		Serial.print(F(" t150=")); Serial.print((drv & 0x400) ? 1 : 0);
		Serial.print(F("]"));
	}
	Serial.println();
}

static void help()
{
	Serial.println(F("Commands: p<deg> position | l<pct> max torque | y<deg> yield band | z zero | t0 free | s status | h help"));
	Serial.println(F("          m<steps>,<torqueNm>,<currentA> motor | g<1..5> response (1 soft .. 5 stiff)"));
	Serial.println(F("Advanced: k<kp>,<ki> custom gains (ki ignored on 8b). Default: 200 steps, 0.42 N.m, 1.7 A, response 3, limit 100 %, yield 2 deg (5 %/deg cap)."));
	Serial.println(F("8b extra: c<run>,<hold> current (default 40,15) | d<0|1> driver off/on | q<hz> stream | i TMC info"));
}

static void handle(char *s)
{
	while(*s == ' ')
	{
		s++;
	}
	if(!*s)
	{
		return;
	}

	char c = *s++;
	switch(c)
	{
		case 'p':
			ensureTorque();
			stepper.setCompliantPosition(atof(s));
			break;

		case 'l':
			ensureTorque();
			torqueLimitPct = atof(s);
			if(torqueLimitPct < 0.0f) torqueLimitPct = 0.0f;
			if(torqueLimitPct > 100.0f) torqueLimitPct = 100.0f;
			stepper.setCompliantTorqueLimit(torqueLimitPct);
			applyStiffness();
			break;

		case 'y':
			ensureTorque();
			yieldBandDeg = atof(s);
			if(yieldBandDeg < 0.02f) yieldBandDeg = 0.02f;
			applyStiffness();
			break;

		case 't':
			if(!torqueReleased)
			{
				savedTorqueLimitPct = torqueLimitPct;
			}
			stepper.setCompliantTorqueLimit(0.0f);
			stepper.setCompliantCurrent(0, 0);
			torqueReleased = true;
			Serial.println(F("torque released (zero current)"));
			break;

		case 'm':
		{
			char *p1 = strchr(s, ',');
			char *p2 = p1 ? strchr(p1 + 1, ',') : nullptr;
			if(p1 && p2)
			{
				uint16_t steps = (uint16_t)atoi(s);
				float ratedTorque = atof(p1 + 1);
				float ratedCurrent = atof(p2 + 1);
				bool motorStepsSet = false;
				if(steps >= 4)
				{
					motorStepsSet = stepper.setMotorFullSteps(steps);
				}
				Serial.print(F("motor set: ")); Serial.print(steps);
				Serial.print(F(" steps, ")); Serial.print(ratedTorque);
				Serial.print(F(" N.m, ")); Serial.print(ratedCurrent);
				Serial.print(F(" A"));
				if(!motorStepsSet)
				{
					Serial.print(F(" (full steps are setup-time only; restart required)"));
				}
				Serial.println();
			}
			break;
		}

		case 'g':
		{
			ensureTorque();
			uint8_t level = (uint8_t)atoi(s);
			if(level < 1) level = 1;
			if(level > 5) level = 5;
			responseLevel = level;
			useManualKp = false;
			applyStiffness();
			Serial.print(F("response preset ")); Serial.println(level);
			break;
		}

		case 'k':
		{
			ensureTorque();
			char *p = strchr(s, ',');
			if(p)
			{
				float kp = atof(s);
				float ki = atof(p + 1);
				if(kp > 0.02f)
				{
					manualKp = kp;
				}
				useManualKp = true;
				responseLevel = 0;
				applyStiffness();
				Serial.print(F("custom gains: kp=")); Serial.print(kp);
				Serial.print(F(" ki=")); Serial.print(ki);
				Serial.println(F(" (ki ignored on 8b)"));
			}
			break;
		}

		case 'c':
		{
			char *comma = strchr(s, ',');
			uint8_t run = (uint8_t)atof(s);
			uint8_t hold = comma ? (uint8_t)atof(comma + 1) : run;
			runCurrentPct = run;
			holdCurrentPct = hold;
			if(!torqueReleased)
			{
				stepper.setCompliantCurrent(run, hold);
			}
			break;
		}

		case 'd':
		{
			motorEnabled = atoi(s) != 0;
			if(motorEnabled)
			{
				stepper.enableMotor();
				Serial.println(F("driver enabled"));
			}
			else
			{
				stepper.disableMotor();
				Serial.println(F("driver disabled"));
			}
			break;
		}

		case 'q':
		{
			int hz = atoi(s);
			if(hz < 0) hz = 0;
			if(hz > 100) hz = 100;
			streamHz = (uint16_t)hz;
			streamLastUs = micros();
			if(streamHz == 0)
			{
				Serial.println(F("STREAM OFF"));
			}
			break;
		}

		case 'i':
			printTmcInfo();
			break;

		case 'z':
			stepper.zeroCompliantPosition();
			Serial.println(F("position zeroed"));
			break;

		case 's':
			printStatus();
			break;

		case 'h':
			help();
			break;

		default:
			break;
	}
}

void setup()
{
	Serial.begin(115200);
	uint32_t t0 = millis();
	while(!Serial && (millis() - t0) < 2000)
		delay(1);

	Serial.println(F("uStepper 8b compliant position example (tuning)"));
	stepper.setMotorFullSteps(200);
	stepper.setMicrostepping(16);
	if(!stepper.setup(COMPLIANT, 0.0f, 0.75f, 3.0f, 0.0f, true, 0, 40, 15))
	{
		Serial.println(F("Setup failed"));
		while(1);
	}
	torqueLimitPct = 100.0f;
	savedTorqueLimitPct = torqueLimitPct;
	yieldBandDeg = 2.0f;
	responseLevel = 3;
	useManualKp = false;
	manualKp = 5.0f;
	motorEnabled = true;
	torqueReleased = false;
	runCurrentPct = 40;
	holdCurrentPct = 15;
	stepper.setCompliantTorqueLimit(torqueLimitPct);
	applyStiffness();
	stepper.setCompliantDampingTime(DAMPING_TIME_S);
	stepper.setCompliantMaxLoadAngle(60.0f);
	stepper.setCompliantPosition(0.0f);
	help();
	printStatus();
}

void loop()
{
	stepper.compliantService();

	while(Serial.available())
	{
		char c = (char)Serial.read();
		if(c == '\r')
		{
			continue;
		}
		if(c == '\n')
		{
			line[len] = '\0';
			handle(line);
			len = 0;
		}
		else if(len < sizeof(line) - 1)
		{
			line[len++] = c;
		}
	}

	if(streamHz > 0)
	{
		uint32_t nowUs = micros();
		uint32_t periodUs = 1000000UL / streamHz;
		if((uint32_t)(nowUs - streamLastUs) >= periodUs)
		{
			streamLastUs = nowUs;
			printStreamLine();
		}
	}
	else if(millis() - lastPrint > 500)
	{
		lastPrint = millis();
		printStatus();
	}
}
