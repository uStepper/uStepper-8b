/********************************************************************************************
 * File:        /uStepper8b.cpp
 * Project:     uStepper 8b (compatible with uStepper S-lite)
 * Description: Part of the uStepper 8b library. TMC22xx (TMC2208/TMC2209) compatible.
 * Author:      Thomas Olsen
 * Copyright:   (C) 2020-2026 uStepper ApS
 * License:     Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
 * Warranty:    Provided "AS IS" without warranty of any kind. Use at your own risk.
 * Website:     https://www.ustepper.com
 * Contact:     administration@ustepper.com
 ********************************************************************************************/
/**
 * @file uStepper8b.cpp
 * @brief      Class implementations for the uStepper 8b library
 *
 *             This file contains the implementations of the classes defined in
 *             uStepper8b.h
 *
 * @author     Thomas Olsen (thomas@ustepper.com)
 */
#include <uStepper8b.h>
#include <math.h>
#include <float.h>
static_assert(__builtin_offsetof(uStepper8b, stepsSinceReset) == 0, "stepGenerator.S offset mismatch");
static_assert(__builtin_offsetof(uStepper8b, cntSinceLastStep) == 4, "stepGenerator.S offset mismatch");
static_assert(__builtin_offsetof(uStepper8b, stepDelay) == 8, "stepGenerator.S offset mismatch");
static_assert(__builtin_offsetof(uStepper8b, stepGeneratorDirection) == 12, "stepGenerator.S offset mismatch");
static_assert(__builtin_offsetof(uStepper8b, decelToStopThreshold) == 13, "stepGenerator.S offset mismatch");
static_assert(__builtin_offsetof(uStepper8b, continous) == 17, "stepGenerator.S offset mismatch");
static_assert(__builtin_offsetof(uStepper8b, pidError) == 18, "stepGenerator.S offset mismatch");
static_assert(__builtin_offsetof(uStepper8b, state) == 19, "stepGenerator.S offset mismatch");
static_assert(__builtin_offsetof(uStepper8b, mode) == 20, "stepGenerator.S offset mismatch");
static_assert(__builtin_offsetof(uStepper8b, stepGeneratorDirectionPid) == 21, "stepGenerator.S offset mismatch");
static_assert(__builtin_offsetof(uStepper8b, compliantStepCount) == 22, "stepGenerator.S offset mismatch");
uStepper8b *pointer;
volatile int32_t *p __attribute__((used));
i2cMaster I2C(1);

static const float MIN_MAX_VELOCITY = 0.5005f;
static const float MAX_MAX_VELOCITY = STEPGENERATORFREQUENCY;
static const float MIN_MAX_ACCELERATION = 1.0f;
static const float MAX_MAX_ACCELERATION = 1000000.0f;

static bool validMicrostepping(uint16_t microstepsPerFullStep)
{
	switch(microstepsPerFullStep)
	{
		case 1:
		case 2:
		case 4:
		case 8:
		case 16:
		case 32:
		case 64:
		case 128:
		case 256:
			return true;
		default:
			return false;
	}
}

// Write IHOLD_IRUN and verify the applied current scale through DRV_STATUS.
// A single lost TMC UART write during COMPLIANT current switching / recovery
// would otherwise leave the motor at the wrong current while the software flag
// claims run current (causing spurious stall-like stalls under load).
static void compliantSetDriverCurrent(Tmc22xx &driver, uint8_t runPercent,
                                      uint8_t holdPercent, uint8_t expectedCS)
{
	for(uint8_t attempt = 0; attempt < 3; attempt++)
	{
		driver.setCurrent(runPercent, holdPercent);
		_delay_us(30);
		int32_t drvStatus = 0;
		if(driver.readRegister(TMC22xx_DRVSTATUS, &drvStatus) &&
		   ((((uint32_t)drvStatus & TMC22xx_CS_ACTUAL_MASK) >> TMC22xx_CS_ACTUAL_SHIFT) == expectedCS))
		{
			return;
		}
	}
}

/** Convert a speed change into a step count without overflowing 32-bit
 *  integer arithmetic. Returns 0 for invalid input and saturates at INT32_MAX. */
static uint32_t rampStepCount(float fromSpeed, float toSpeed, float acceleration)
{
	double a = fabs((double)acceleration);
	double v1 = fabs((double)fromSpeed);
	double v0 = fabs((double)toSpeed);
	if(!isfinite(a) || !isfinite(v1) || !isfinite(v0) || a <= 0.0)
	{
		return 0;
	}
	double distance = (v1 * v1 - v0 * v0) / (2.0 * a);
	if(!(distance > 0.0) || !isfinite(distance))
	{
		return 0;
	}
	if(distance >= 2147483647.0)
	{
		return 2147483647UL;
	}
	return (uint32_t)distance;
}

static bool scalePositionInt32(int32_t value, double scale, int32_t *result)
{
	double scaled = (double)value * scale;
	if(!isfinite(scaled) || scaled > 2147483647.0 || scaled < -2147483648.0)
	{
		return false;
	}
	*result = (int32_t)(scaled >= 0.0 ? (scaled + 0.5) : (scaled - 0.5));
	return true;
}

static bool scalePositionFloat(float value, double scale, float *result)
{
	double scaled = (double)value * scale;
	if(!isfinite(scaled) || scaled > FLT_MAX || scaled < -FLT_MAX)
	{
		return false;
	}
	*result = (float)scaled;
	return true;
}
extern "C" {

void INT0_vect(void)
{
	if(PIND & 0x04)
	{
		PORTD |= (1 << 4);
	}
	else
	{
		PORTD &= ~(1 << 4);
	}
	if((PINB & (0x08)))			//CCW
	{
		if(!pointer->invertPidDropinDirection)
		{
			pointer->stepCnt--;				//DIR is set to CCW, therefore we subtract 1 step from step count (negative values = number of steps in CCW direction from initial postion)
		}
		else
		{
			pointer->stepCnt++;			//DIR is set to CW, therefore we add 1 step to step count (positive values = number of steps in CW direction from initial postion)
		}
		
	}
	else						//CW
	{
		if(!pointer->invertPidDropinDirection)
		{
			pointer->stepCnt++;			//DIR is set to CW, therefore we add 1 step to step count (positive values = number of steps in CW direction from initial postion)
		}
		else
		{
			pointer->stepCnt--;				//DIR is set to CCW, therefore we subtract 1 step from step count (negative values = number of steps in CCW direction from initial postion)
		}
	}
}

void INT1_vect(void)
{
	if(PIND & 0x04)
	{
		PORTD |= (1 << 4);
	}
	else
	{
		PORTD &= ~(1 << 4);
	}
}

void TIMER3_COMPA_vect(void)
{
	asm volatile("push r16 \n\t");
	asm volatile("in r16,0x3F \n\t");
	asm volatile("push r16 \n\t");
	asm volatile("push r30 \n\t");
	asm volatile("push r31 \n\t");
	asm volatile("lds r30,p \n\t");
	asm volatile("lds r31,p+1 \n\t");

	asm volatile("jmp _stepGenerator \n\t");	//Execute the acceleration profile algorithm

}

void TIMER1_COMPA_vect(void)
	{
		uint8_t data[2] = {0, 0};
		uint16_t curAngle;
		int16_t deltaAngle;
		float posError = 0.0;
		static float posEst = 0.0;
		static float velIntegrator = 0.0;
		static float velEst = 0.0;
		uint32_t temp;
		int32_t stepCntTemp;
		int32_t pidTargetPositionTruncated;
		int32_t *stepsSinceResetPointer;
		float tempFloat;
		sei();

		if(I2C.getStatus() != I2CFREE)
		{
			return;
		}

		I2C.read(ENCODERADDR, ANGLE, 2, data);

		curAngle = (((uint16_t)data[0]) << 8 ) | (uint16_t)data[1];
		pointer->encoder.angle = curAngle;
		curAngle -= pointer->encoder.encoderOffset;

		if(curAngle > 4095)
		{
			curAngle -= 61440;
		}

		deltaAngle = (int16_t)pointer->encoder.oldAngle - (int16_t)curAngle;

		if(deltaAngle < -2047)
		{
			deltaAngle += 4096;
		}

		else if(deltaAngle > 2047)
		{
			deltaAngle -= 4096;
		}

		pointer->encoder.angleMoved -= deltaAngle;		//The AS5600 encoder counts in the opposite direction
														//as the AEAT8800 (the encoder on uStepper S).
														//Therefore it is subtracted here, so the two boards
														//behave similar

		pointer->encoder.oldAngle = curAngle;

		if(pointer->mode == COMPLIANT)
		{
			pointer->compliantLoop();
			return;
		}

		if(pointer->mode == DROPIN)
		{
			cli();
				stepCntTemp = pointer->stepCnt;
			sei();

			//		Speed filter
			posEst += velEst * ENCODERINTSAMPLETIME;
			posError = (float)stepCntTemp - posEst;
			velIntegrator += posError * PULSEFILTERKI;
			velEst = (posError * PULSEFILTERKP) + velIntegrator;
			pointer->currentPidSpeed = velIntegrator;

			posError = (float)stepCntTemp - ((float)pointer->encoder.angleMoved * pointer->stepConversion);

			pointer->pidDropin(posError);
			return;
		}
		else
		{
			
			/*
			//		Speed filter
			posEst += velEst * ENCODERINTSAMPLETIME;
			posError = (float)pointer->encoder.angleMoved - posEst;
			velIntegrator += posError * PULSEFILTERKI;
			velEst = (posError * PULSEFILTERKP) + velIntegrator;
			pointer->encoder.curSpeed = velIntegrator * pointer->stepConversion;
			*/

			


			//stepgenerator targetposition integrator
			pointer->pidTargetPosition += pointer->currentPidSpeed * ENCODERINTSAMPLETIME;

			if(pointer->mode == PID)
			{
				pidTargetPositionTruncated = (int32_t)pointer->pidTargetPosition;
				stepsSinceResetPointer = &pidTargetPositionTruncated;
			}
			else
			{
				stepsSinceResetPointer = &pointer->stepsSinceReset;
			}

			if(pointer->continous == 1)
			{
				pointer->targetPosition = (float)pointer->pidTargetPosition;
			}
			else
			{
				if(pointer->targetPosition < 0)
				{
					if(pointer->pidTargetPosition < (float)pointer->targetPosition)
					{
						pointer->pidTargetPosition = (float)pointer->targetPosition;
					}
				}
				else
				{
					if(pointer->pidTargetPosition > (float)pointer->targetPosition)
					{
						pointer->pidTargetPosition = (float)pointer->targetPosition;
					}
				}
			}

			//acceleration profile generator
			if(pointer->state == INITDECEL)
			{
				if(pointer->direction == CW && *stepsSinceResetPointer > 0 && pointer->direction != pointer->stepGeneratorDirection)
				{
					pointer->currentPidAcceleration = pointer->acceleration * ENCODERINTSAMPLETIME;
					if(*stepsSinceResetPointer <= pointer->decelToAccelThreshold)
					{
						pointer->stepGeneratorDirection = pointer->direction;
						if(pointer->decelToAccelThreshold == pointer->accelToCruiseThreshold)
						{
							pointer->state = CRUISE;
						}
						else
						{
							pointer->state = ACCEL;
						}
					}
				}
				else if(pointer->direction == CW && *stepsSinceResetPointer < 0 && pointer->direction != pointer->stepGeneratorDirection)
				{
					pointer->currentPidAcceleration = pointer->acceleration * ENCODERINTSAMPLETIME;
					if(*stepsSinceResetPointer <= pointer->decelToAccelThreshold)
					{
						pointer->stepGeneratorDirection = pointer->direction;
						if(pointer->decelToAccelThreshold == pointer->accelToCruiseThreshold)
						{
							pointer->state = CRUISE;
						}
						else
						{
							pointer->state = ACCEL;
						}
					}
				}
				else if(pointer->direction == CCW && *stepsSinceResetPointer < 0 && pointer->direction != pointer->stepGeneratorDirection)
				{
					pointer->currentPidAcceleration = -pointer->acceleration * ENCODERINTSAMPLETIME;
					if(*stepsSinceResetPointer >= pointer->decelToAccelThreshold)
					{
						pointer->stepGeneratorDirection = pointer->direction;
						if(pointer->decelToAccelThreshold == pointer->accelToCruiseThreshold)
						{
							pointer->state = CRUISE;
						}
						else
						{
							pointer->state = ACCEL;
						}
					}
				}
				else if(pointer->direction == CCW && *stepsSinceResetPointer > 0 && pointer->direction != pointer->stepGeneratorDirection)
				{
					pointer->currentPidAcceleration = -pointer->acceleration * ENCODERINTSAMPLETIME;
					if(*stepsSinceResetPointer >= pointer->decelToAccelThreshold)
					{
						pointer->stepGeneratorDirection = pointer->direction;
						if(pointer->decelToAccelThreshold == pointer->accelToCruiseThreshold)
						{
							pointer->state = CRUISE;
						}
						else
						{
							pointer->state = ACCEL;
						}
					}
				}
				else if(pointer->direction == CW && *stepsSinceResetPointer > 0 )
				{
					pointer->currentPidAcceleration = -pointer->acceleration * ENCODERINTSAMPLETIME;
					if(*stepsSinceResetPointer >= pointer->decelToAccelThreshold)
					{
						pointer->stepGeneratorDirection = pointer->direction;
						if(pointer->decelToAccelThreshold == pointer->accelToCruiseThreshold)
						{
							pointer->state = CRUISE;
						}
						else
						{
							pointer->state = ACCEL;
						}
					}
				}
				else if(pointer->direction == CW && *stepsSinceResetPointer < 0)
				{
					pointer->currentPidAcceleration = -pointer->acceleration * ENCODERINTSAMPLETIME;
					if(*stepsSinceResetPointer >= pointer->decelToAccelThreshold)
					{
						pointer->stepGeneratorDirection = pointer->direction;
						if(pointer->decelToAccelThreshold == pointer->accelToCruiseThreshold)
						{
							pointer->state = CRUISE;
						}
						else
						{
							pointer->state = ACCEL;
						}
					}
				}
				else if(pointer->direction == CCW && *stepsSinceResetPointer < 0)
				{
					pointer->currentPidAcceleration = pointer->acceleration * ENCODERINTSAMPLETIME;
					if(*stepsSinceResetPointer <= pointer->decelToAccelThreshold)
					{
						pointer->stepGeneratorDirection = pointer->direction;
						if(pointer->decelToAccelThreshold == pointer->accelToCruiseThreshold)
						{
							pointer->state = CRUISE;
						}
						else
						{
							pointer->state = ACCEL;
						}
					}
				}
				else if(pointer->direction == CCW && *stepsSinceResetPointer > 0)
				{
					pointer->currentPidAcceleration = pointer->acceleration * ENCODERINTSAMPLETIME;
					if(*stepsSinceResetPointer <= pointer->decelToAccelThreshold)
					{
						pointer->stepGeneratorDirection = pointer->direction;
						if(pointer->decelToAccelThreshold == pointer->accelToCruiseThreshold)
						{
							pointer->state = CRUISE;
						}
						else
						{
							pointer->state = ACCEL;
						}
					}
				}

			}
			else if(pointer->state == ACCEL)
			{
				pointer->stepGeneratorDirection = pointer->direction;
				if(pointer->direction == CCW)
				{
					if(*stepsSinceResetPointer <= pointer->accelToCruiseThreshold)
					{
						pointer->state = CRUISE;
					}
					pointer->currentPidAcceleration = -(pointer->acceleration * ENCODERINTSAMPLETIME);
				}
				else
				{
					if(*stepsSinceResetPointer >= pointer->accelToCruiseThreshold)
					{
						pointer->state = CRUISE;
					}
					pointer->currentPidAcceleration = pointer->acceleration * ENCODERINTSAMPLETIME;
				}
			}
			else if(pointer->state == CRUISE)
			{
				pointer->stepGeneratorDirection = pointer->direction;
				if(pointer->continous == 1)
				{
					pointer->state = CRUISE;
				}
				else
				{
					if(pointer->direction == CCW)
					{
						if(*stepsSinceResetPointer <= pointer->cruiseToDecelThreshold)
						{
							pointer->state = DECEL;
						}
					}
					else
					{
						if(*stepsSinceResetPointer >= pointer->cruiseToDecelThreshold)
						{
							pointer->state = DECEL;
						}
					}
				}

				pointer->currentPidAcceleration = 0;

			}
			else if(pointer->state == DECEL)
			{
				pointer->stepGeneratorDirection = pointer->direction;
				if(pointer->direction == CW)
				{
					if(*stepsSinceResetPointer >= pointer->decelToStopThreshold)
					{
						pointer->state = STOP;
					}
					pointer->currentPidAcceleration = -(pointer->acceleration * ENCODERINTSAMPLETIME);
				}
				else
				{
					if(*stepsSinceResetPointer <= pointer->decelToStopThreshold)
					{
						pointer->state = STOP;
					}
					pointer->currentPidAcceleration = pointer->acceleration * ENCODERINTSAMPLETIME;
				}
			}
			else if(pointer->state == STOP)
			{
				pointer->stepGeneratorDirection = pointer->direction;
				pointer->currentPidAcceleration = 0.0;
				pointer->currentPidSpeed = 0.0;
				TCCR3B &= ~(1 << CS30);
				if(pointer->mode == NORMAL)
				{
					if(pointer->brake == BRAKEON)
					{
						PORTD &= ~(1 << 4);
					}
					else
					{
						PORTD |= (1 << 4);
					}
				}
			}

			if(pointer->mode == PID && !pointer->pidDisabled)
			{
				tempFloat = (float)pointer->encoder.angleMoved * pointer->stepConversion;
				pointer->stepsSinceReset = (int32_t)(tempFloat);
				pointer->pid((float)pointer->pidTargetPosition - tempFloat);
			}
			if(pointer->mode == NORMAL || pointer->pidDisabled)
			{
				if(pointer->currentPidSpeed > 5.0)
				{
					temp = (uint32_t)((STEPGENERATORFREQUENCY/(pointer->currentPidSpeed)) + 0.5);
					cli();
						pointer->stepDelay = temp;
					sei();
				}
				else if(pointer->currentPidSpeed < -5.0)
				{
					temp = (uint32_t)((STEPGENERATORFREQUENCY/(-pointer->currentPidSpeed)) + 0.5);
					cli();
						pointer->stepDelay = temp;
					sei();
				}
				else
				{
					cli();
						pointer->stepDelay = 20000;
					sei();
				}
			}
			//stepGenerator speed integrator
			pointer->currentPidSpeed += pointer->currentPidAcceleration;
			if(pointer->direction == CW)
			{
				if(pointer->currentPidAcceleration > 0)
				{
					if(pointer->currentPidSpeed >= pointer->velocity && pointer->state != INITDECEL)
					{
						pointer->currentPidSpeed = pointer->velocity;
					}
				}
				else if(pointer->currentPidAcceleration < 0)
				{
					if(pointer->currentPidSpeed <= 0.0&& pointer->state != INITDECEL)
					{
						pointer->currentPidSpeed = 0.0;
					}
					else if(pointer->currentPidSpeed <= pointer->velocity&& pointer->state != INITDECEL && pointer->state != DECEL)
					{
						pointer->currentPidSpeed = pointer->velocity;
					}
				}
				else if(pointer->currentPidSpeed < 0.0)
				{
					//pointer->currentPidSpeed = 0.0;
				}
			}
			else
			{
				if(pointer->currentPidAcceleration < 0)
				{
					if(pointer->currentPidSpeed <= -pointer->velocity && pointer->state != INITDECEL)
					{
						pointer->currentPidSpeed = -pointer->velocity;
					}
				}
				else if(pointer->currentPidAcceleration > 0)
				{
					if(pointer->currentPidSpeed >= 0 && pointer->state != INITDECEL)
					{
						pointer->currentPidSpeed = 0;
					}
					else if(pointer->currentPidSpeed >= -pointer->velocity && pointer->state != INITDECEL && pointer->state != DECEL)
					{
						pointer->currentPidSpeed = -pointer->velocity;
					}
				}
				else if(pointer->currentPidSpeed > 0.0)
				{
					//pointer->currentPidSpeed = 0.0;
				}
			}
			
			pointer->detectStall();
		}
	}
}

uStepperEncoder::uStepperEncoder(void)
{
	I2C.begin();
}

float uStepperEncoder::getAngleMoved(void)
{
	return (float)this->angleMoved*0.087890625;
}

float uStepperEncoder::getSpeed(bool unit)
{
	if(unit == RPM)
	{
		return this->curSpeed * pointer->stepsPerSecondToRPM;
	}
	else	//StepsPerSecond
	{
		return this->curSpeed;
	}
}

void uStepperEncoder::configureFastFilter(void)
{
	// AS5600 CONF: SF=11 (2x oversampling, ~286 us settling instead of 2.2 ms)
	// and FTH=000. Register 0x07 is the high byte, 0x08 the low byte.
	uint8_t conf[2] = {0x03, 0x00};
	TIMSK1 &= ~(1 << OCIE1A);
	I2C.write(ENCODERADDR, 0x07, 2, conf);
	TIMSK1 |= (1 << OCIE1A);
}

void uStepperEncoder::setup()
{
	TCNT1 = 0;
	ICR1 = 32000;
	TIFR1 = 0;
	TIMSK1 = (1 << OCIE1A);
	TCCR1A = (1 << WGM11);
	TCCR1B = (1 << WGM12) | (1 << WGM13) | (1 << CS10);
}

void uStepperEncoder::setHome(void)
{
	cli();
        uint8_t data[2];
        TIMSK1 &= ~(1 << OCIE1A);
        I2C.read(ENCODERADDR, ANGLE, 2, data);
        TIMSK1 |= (1 << OCIE1A);
        this->encoderOffset = (((uint16_t)data[0]) << 8 ) | (uint16_t)data[1];
        pointer->stepsSinceReset = 0;
        this->angle = 0;
        this->oldAngle = 0;
        this->angleMoved = 0;
        pointer->pidTargetPosition = 0.0;
        pointer->targetPosition = 0;
        pointer->pidError = 0;
	sei();
}

float uStepperEncoder::getAngle()
{
	return (float)this->angle*0.087890625;
}

uint16_t uStepperEncoder::getStrength()
{
	uint8_t data[2];

	TIMSK1 &= ~(1 << OCIE1A);
	I2C.read(ENCODERADDR, MAGNITUDE, 2, data);
	TIMSK1 |= (1 << OCIE1A);

	return (((uint16_t)data[0]) << 8 )| (uint16_t)data[1];
}

uint8_t uStepperEncoder::getAgc()
{
	uint8_t data;
	TIMSK1 &= ~(1 << OCIE1A);
	I2C.read(ENCODERADDR, AGC, 1, &data);
	TIMSK1 |= (1 << OCIE1A);
	return data;
}

uint8_t uStepperEncoder::detectMagnet()
{
	uint8_t data;
	TIMSK1 &= ~(1 << OCIE1A);
	I2C.read(ENCODERADDR, STATUS, 1, &data);
	TIMSK1 |= (1 << OCIE1A);
	data &= 0x38;					//For some reason the encoder returns random values on reserved bits. Therefore we make sure reserved bits are cleared before checking the reply !

	if(data == 0x08)
	{
		return 1;					//magnet too strong
	}

	else if(data == 0x10)
	{
		return 2;					//magnet too weak
	}

	else if(data == 0x20)
	{
		return 0;					//magnet detected and within limits
	}

	return 3;						//Something went horribly wrong !
}

uStepper8b::uStepper8b(float accel, float vel)
{
	this->state = STOP;
	this->velocity = 1000.0f;
	this->acceleration = 1000.0f;

	this->setMaxVelocity(vel);
	this->setMaxAcceleration(accel);

	pointer = this;

	DDRB |= (1 << 2);		//set direction pin to output
	DDRD |= (1 << 7);		//set step pin to output
	DDRD |= (1 << 4);		//set enable pin to output
}

void uStepper8b::updateConversionConstants(void)
{
	uint16_t fullSteps = this->motorFullSteps ? this->motorFullSteps : 200;
	float stepsPerRevolution = (float)fullSteps * (float)this->microSteps;

	this->stepConversion = stepsPerRevolution / 4096.0f;
	this->angleToStep = stepsPerRevolution / 360.0f;
	this->stepToAngle = 360.0f / stepsPerRevolution;
	this->stepsPerSecondToRPM = 60.0f / stepsPerRevolution;
	this->RPMToStepsPerSecond = stepsPerRevolution / 60.0f;
	this->RPMToStepDelay = STEPGENERATORFREQUENCY / this->RPMToStepsPerSecond;
	this->electricalStepsPerCycle = 4.0f * (float)this->microSteps;
}

bool uStepper8b::setMaxAcceleration(float accel)
{
	if(!isfinite((double)accel))
	{
		return false;
	}

	float applied = accel;
	bool ok = true;
	if(applied < MIN_MAX_ACCELERATION)
	{
		applied = MIN_MAX_ACCELERATION;
		ok = false;
	}
	else if(applied > MAX_MAX_ACCELERATION)
	{
		applied = MAX_MAX_ACCELERATION;
		ok = false;
	}

	if(applied != this->acceleration)
	{
		uint8_t sreg = SREG;
		cli();
		this->acceleration = applied;
		SREG = sreg;
		if(this->state != STOP)
		{
			if(this->continous == 1)
			{
				this->runContinous(this->direction);
			}
			else
			{
				this->moveSteps(abs(this->targetPosition - this->stepsSinceReset), this->direction, this->brake);
			}
		}
	}
	return ok;
}

float uStepper8b::getMaxAcceleration(void) const
{
	return this->acceleration;
}

bool uStepper8b::setMaxVelocity(float vel)
{
	if(!isfinite((double)vel))
	{
		return false;
	}

	float applied = vel;
	bool ok = true;
	if(applied < MIN_MAX_VELOCITY)
	{
		applied = MIN_MAX_VELOCITY;
		ok = false;
	}
	else if(applied > MAX_MAX_VELOCITY)
	{
		applied = MAX_MAX_VELOCITY;
		ok = false;
	}

	if(applied != this->velocity)
	{
		uint8_t sreg = SREG;
		cli();
		this->velocity = applied;
		SREG = sreg;
		if(this->state != STOP)
		{
			if(this->continous == 1)
			{
				this->runContinous(this->direction);
			}
			else
			{
				this->moveSteps(abs(this->targetPosition - this->stepsSinceReset), this->direction, this->brake);
			}
		}
	}
	return ok;
}

float uStepper8b::getMaxVelocity(void) const
{
	return this->velocity;
}

bool uStepper8b::setMicrostepping(uint16_t microstepsPerFullStep)
{
	if(!validMicrostepping(microstepsPerFullStep))
	{
		return false;
	}

	if(!this->configured)
	{
		this->microSteps = microstepsPerFullStep;
		this->microsteppingSpecified = true;
		return true;
	}

	if(this->mode == DROPIN)
	{
		return false;
	}

	uint8_t sreg = SREG;
	cli();
	if(this->state != STOP || fabs((double)this->currentPidSpeed) > 0.01 ||
	   (TCCR3B & (1 << CS30)) != 0 || this->pidError != 0)
	{
		SREG = sreg;
		return false;
	}
	if(microstepsPerFullStep == this->microSteps)
	{
		bool ok = this->driver.setMicrostepping(microstepsPerFullStep);
		SREG = sreg;
		return ok;
	}

	double scale = (double)microstepsPerFullStep / (double)this->microSteps;
	if(!this->driver.setMicrostepping(microstepsPerFullStep))
	{
		SREG = sreg;
		return false;
	}

	uint16_t oldMicroSteps = this->microSteps;
	this->microSteps = microstepsPerFullStep;
	if(!this->rescaleStepCoordinates(scale))
	{
		this->microSteps = oldMicroSteps;
		this->driver.setMicrostepping(oldMicroSteps);
		SREG = sreg;
		return false;
	}
	this->microsteppingSpecified = true;
	SREG = sreg;
	return true;
}

bool uStepper8b::rescaleStepCoordinates(double scale)
{
	int32_t newStepsSinceReset;
	int32_t newTargetPosition;
	int32_t newCompliantStepCount;
	float newPidTargetPosition;
	float newPidStepsSinceReset;
	float newCompliantTargetPosition;
	float newCompliantRotorOffset;
	float newCompliantPrevRotorCw;
	float newCompliantLastRotorCw;
	float newCompliantRotorSlowCw;
	float newCompliantMotionRefCw;
	float newPidIntegral;
	float newCurrentPidError;
	float newStallOldTargetPosition;
	float newStallOldEncoderPosition;
	float newStallEncoderPositionChange;
	float newStallTargetPositionChange;

	bool ok = scalePositionInt32(this->stepsSinceReset, scale, &newStepsSinceReset) &&
			  scalePositionInt32(this->targetPosition, scale, &newTargetPosition) &&
			  scalePositionInt32(this->compliantStepCount, scale, &newCompliantStepCount) &&
			  scalePositionFloat(this->pidTargetPosition, scale, &newPidTargetPosition) &&
			  scalePositionFloat(this->pidStepsSinceReset, scale, &newPidStepsSinceReset) &&
			  scalePositionFloat(this->compliantTargetPosition, scale, &newCompliantTargetPosition) &&
			  scalePositionFloat(this->compliantRotorOffset, scale, &newCompliantRotorOffset) &&
			  scalePositionFloat(this->compliantPrevRotorCw, scale, &newCompliantPrevRotorCw) &&
			  scalePositionFloat(this->compliantLastRotorCw, scale, &newCompliantLastRotorCw) &&
			  scalePositionFloat(this->compliantRotorSlowCw, scale, &newCompliantRotorSlowCw) &&
			  scalePositionFloat(this->compliantMotionRefCw, scale, &newCompliantMotionRefCw) &&
			  scalePositionFloat(this->pidIntegral, scale, &newPidIntegral) &&
			  scalePositionFloat(this->currentPidError, scale, &newCurrentPidError) &&
			  scalePositionFloat(this->stallOldTargetPosition, scale, &newStallOldTargetPosition) &&
			  scalePositionFloat(this->stallOldEncoderPosition, scale, &newStallOldEncoderPosition) &&
			  scalePositionFloat(this->stallEncoderPositionChange, scale, &newStallEncoderPositionChange) &&
			  scalePositionFloat(this->stallTargetPositionChange, scale, &newStallTargetPositionChange);
	if(!ok)
	{
		return false;
	}

	this->updateConversionConstants();
	this->stepsSinceReset = newStepsSinceReset;
	this->targetPosition = newTargetPosition;
	this->compliantStepCount = newCompliantStepCount;
	this->pidTargetPosition = newPidTargetPosition;
	this->pidStepsSinceReset = newPidStepsSinceReset;
	this->compliantTargetPosition = newCompliantTargetPosition;
	this->compliantRotorOffset = newCompliantRotorOffset;
	this->compliantPrevRotorCw = newCompliantPrevRotorCw;
	this->compliantLastRotorCw = newCompliantLastRotorCw;
	this->compliantRotorSlowCw = newCompliantRotorSlowCw;
	this->compliantMotionRefCw = newCompliantMotionRefCw;
	this->pidIntegral = newPidIntegral;
	this->currentPidError = newCurrentPidError;
	this->stallOldTargetPosition = newStallOldTargetPosition;
	this->stallOldEncoderPosition = newStallOldEncoderPosition;
	this->stallEncoderPositionChange = newStallEncoderPositionChange;
	this->stallTargetPositionChange = newStallTargetPositionChange;
	this->pidError = 0;
	this->cntSinceLastStep = 0;
	this->stepDelay = 20000;
	this->currentPidSpeed = 0.0f;
	this->currentPidAcceleration = 0.0f;
	this->pidError = 0;
	this->decelToAccelThreshold = this->targetPosition;
	this->accelToCruiseThreshold = this->targetPosition;
	this->cruiseToDecelThreshold = this->targetPosition;
	this->decelToStopThreshold = this->targetPosition;
	return true;
}

void uStepper8b::runContinous(bool dir)
{
	float curVel, startVelocity = 0;
	uint8_t tempState;
	uint32_t accelSteps;
	uint32_t initialDecelSteps;

	if(this->mode == DROPIN)
	{
		return;		//Drop in feature is activated. just return since this function makes no sense with drop in activated!
	}

	cli();
		curVel = this->currentPidSpeed;
	sei();
	
	if(this->state == STOP)											//If motor is currently running at desired speed
	{
		initialDecelSteps = 0;
		tempState = ACCEL;						//We should just run at cruise speed
		startVelocity = 0.0;//sqrt(2.0*this->acceleration);	//number of interrupts before the first step should be performed.
		accelSteps = rampStepCount(this->velocity, 0.0f, this->acceleration);	//Number of steps to bring the motor to max speed (S = (V^2 - V0^2)/(2*a)))

	}
	else if((dir == CW && curVel < 0) || (dir == CCW && curVel > 0))									//If motor turns CCW and should turn CW, or if motor turns CW and shoÃºld turn CCW
	{
		tempState = INITDECEL;									//We should decelerate the motor to full stop
		initialDecelSteps = rampStepCount(curVel, 0.0f, this->acceleration);		//the amount of steps needed to bring the motor to full stop. (S = (V^2 - V0^2)/(2*-a)))
		accelSteps = rampStepCount(this->velocity, 0.0f, this->acceleration);									//Number of steps to bring the motor to max speed (S = (V^2 - V0^2)/(2*a)))
		startVelocity = curVel;//sqrt((curVel*curVel) + 2.0*this->acceleration);	//number of interrupts before the first step should be performed.
	}
	else if((dir == CW && curVel > 0) || (dir == CCW && curVel < 0))												//If the motor is currently rotating the same direction as the desired direction
	{
		startVelocity = curVel;
		if(abs(curVel) > this->velocity)						//If current velocity is greater than desired velocity
		{
			tempState = INITDECEL;						//We need to decelerate the motor to desired velocity
			initialDecelSteps = rampStepCount(curVel, this->velocity, this->acceleration);		//Number of steps to bring the motor down from current speed to max speed (S = (V^2 - V0^2)/(2*-a)))
			accelSteps = 0;						//No acceleration phase is needed
		}

		else if(abs(curVel) < this->velocity)					//If the current velocity is less than the desired velocity
		{
			tempState = ACCEL;							//Start accelerating
			accelSteps = rampStepCount(this->velocity, curVel, this->acceleration);	//Number of Steps needed to accelerate from current velocity to full speed
			initialDecelSteps = 0;
		}

		else 											//If motor is currently running at desired speed
		{
			initialDecelSteps = 0;
			tempState = CRUISE;						//We should just run at cruise speed
			accelSteps = 0;						//No acceleration phase is needed
		}
	}
	else
	{
		initialDecelSteps = 0;
		tempState = ACCEL;						//We should just run at cruise speed
		startVelocity = 0.0;//sqrt(2.0*this->acceleration);	//number of interrupts before the first step should be performed.
		accelSteps = rampStepCount(this->velocity, 0.0f, this->acceleration);	//Number of steps to bring the motor to max speed (S = (V^2 - V0^2)/(2*a)))
	}
	cli();
		this->direction = dir;

		this->continous = 1;

		if(dir == CW)
		{
			if(this->direction != this->stepGeneratorDirection)
			{
				this->decelToAccelThreshold = this->stepsSinceReset - initialDecelSteps;
			}
			else
			{
				this->decelToAccelThreshold = this->stepsSinceReset + initialDecelSteps;
			}

			this->accelToCruiseThreshold = this->decelToAccelThreshold + accelSteps;
			if(tempState != INITDECEL)
			{
				PORTB |= (1 << 2);
			
			}
			else
			{
				PORTB &= ~(1 << 2);
			}
			
			
		}
		else
		{
			if(this->direction != this->stepGeneratorDirection)
			{
				this->decelToAccelThreshold = this->stepsSinceReset + initialDecelSteps;
			}
			else
			{
				this->decelToAccelThreshold = this->stepsSinceReset - initialDecelSteps;
			}
			
			
			this->accelToCruiseThreshold = this->decelToAccelThreshold - accelSteps;
			if(tempState != INITDECEL)
			{
				PORTB &= ~(1 << 2);
			}
			else
			{
				PORTB |= (1 << 2);
			}
			
			
		}
		this->currentPidSpeed = startVelocity;
		if(pointer->currentPidSpeed > 5.0)
		{
			pointer->stepDelay = (uint32_t)((STEPGENERATORFREQUENCY/(pointer->currentPidSpeed)) + 0.5);
		}
		else if(pointer->currentPidSpeed < -5.0)
		{
			pointer->stepDelay = (uint32_t)((STEPGENERATORFREQUENCY/(-pointer->currentPidSpeed)) + 0.5);
		}
		else
		{
			pointer->stepDelay = 20000;
		}
		this->state = tempState;
	sei();

	PORTD &= ~(1 << 4);
	TCCR3B |= (1 << CS30);
}

void uStepper8b::moveSteps(int32_t steps, bool dir, bool holdMode)
{
	float curVel, startVelocity = 0;
	uint8_t state;
	uint32_t totalSteps;
	uint32_t accelSteps;
	uint32_t decelSteps;
	uint32_t initialDecelSteps;
	uint32_t cruiseSteps = 0;

	if(this->mode == DROPIN)
	{
		return;		//Drop in feature is activated. just return since this function makes no sense with drop in activated!
	}
	
	if(steps < 1)
	{
		return;
	}
	//steps--;
	totalSteps = steps;
	cli();
		curVel = this->currentPidSpeed;
	sei();

	initialDecelSteps = 0;

	if(this->state == STOP)								//If motor is currently at full stop (state = STOP)
	{
		state = ACCEL;
		accelSteps = rampStepCount(this->velocity, 0.0f, this->acceleration);	//Number of steps to bring the motor to max speed (S = (V^2 - V0^2)/(2*a)))
				//No initial deceleration phase needed

		if(accelSteps > (totalSteps >> 1))	//If we need to accelerate for longer than half of the total steps, we need to start decelerating before we reach max speed
		{
			cruiseSteps = 0; 		//No cruise phase needed
			accelSteps = decelSteps = (totalSteps >> 1);				//Accelerate and decelerate for the same amount of steps (half the total steps)
			accelSteps += totalSteps - accelSteps - decelSteps;	//if there are still a step left to perform, due to rounding errors, do this step as an acceleration step
		}

		else
		{
			decelSteps = accelSteps;	//If top speed is reached before half the total steps are performed, deceleration period should be same length as acceleration period
			cruiseSteps = totalSteps - accelSteps - decelSteps;	//Perform remaining steps as cruise steps
		}
		startVelocity = 0.0;//sqrt(2.0*this->acceleration);	//number of interrupts before the first step should be performed.
	}
	else if((dir == CW && curVel < 0) || (dir == CCW && curVel > 0))									//If motor turns CCW and should turn CW, or if motor turns CW and shoÃºld turn CCW
	{
		state = INITDECEL;									//We should decelerate the motor to full stop
		initialDecelSteps = rampStepCount(curVel, 0.0f, this->acceleration);		//the amount of steps needed to bring the motor to full stop. (S = (V^2 - V0^2)/(2*-a)))
		accelSteps = rampStepCount(this->velocity, 0.0f, this->acceleration);									//Number of steps to bring the motor to max speed (S = (V^2 - V0^2)/(2*a)))
		totalSteps += initialDecelSteps;				//Add the steps used for initial deceleration to the totalSteps variable, since we moved this number of steps, passed the initial position, and therefore need to move this amount of steps extra, in the desired direction

		if(accelSteps > (totalSteps >> 1))			//If we need to accelerate for longer than half of the total steps, we need to start decelerating before we reach max speed
		{
			accelSteps = decelSteps = (totalSteps >> 1);	//Accelerate and decelerate for the same amount of steps (half the total steps)
			accelSteps += totalSteps - accelSteps - decelSteps;				//If there are still a step left to perform, due to rounding errors, do this step as an acceleration step
			cruiseSteps = 0;
		}
		else
		{
			decelSteps = accelSteps;					//If top speed is reached before half the total steps are performed, deceleration period should be same length as acceleration period
			cruiseSteps = totalSteps - accelSteps - decelSteps; 			//Perform remaining steps, as cruise steps
		}
		startVelocity = curVel; //sqrt((curVel*curVel) + 2.0*this->acceleration);	//number of interrupts before the first step should be performed.
	}
	else if((dir == CW && curVel > 0) || (dir == CCW && curVel < 0))							//If the motor is currently rotating the same direction as desired, we dont necessarily need to decelerate
	{
		startVelocity = curVel;
		if(abs(curVel) > this->velocity)	//If current velocity is greater than desired velocity
		{
			state = INITDECEL;	//We need to decelerate the motor to desired velocity
			initialDecelSteps = rampStepCount(curVel, this->velocity, this->acceleration);		//Number of steps to bring the motor down from current speed to max speed (S = (V^2 - V0^2)/(2*-a)))
			accelSteps = 0;	//No acceleration phase is needed
			decelSteps = rampStepCount(this->velocity, 0.0f, this->acceleration);	//Number of steps needed to decelerate the motor from top speed to full stop
			if(totalSteps <= (initialDecelSteps + decelSteps))
			{
				cruiseSteps = 0;
			}
			else
			{
				cruiseSteps = steps - initialDecelSteps - decelSteps;					//Perform remaining steps as cruise steps
			}
		}

		else if(abs(curVel) < this->velocity)	//If current velocity is less than desired velocity
		{
			state = ACCEL;			//Start accelerating
			accelSteps = rampStepCount(this->velocity, curVel, this->acceleration);	//Number of Steps needed to accelerate from current velocity to full speed

			if(accelSteps > (totalSteps >> 1))			//If we need to accelerate for longer than half of the total steps, we need to start decelerating before we reach max speed
			{
				accelSteps = decelSteps = (totalSteps >> 1);	//Accelerate and decelerate for the same amount of steps (half the total steps)
				accelSteps += totalSteps - accelSteps - decelSteps;				//If there are still a step left to perform, due to rounding errors, do this step as an acceleration step
				cruiseSteps = 0;
			}
			else
			{
				decelSteps = accelSteps;					//If top speed is reached before half the total steps are performed, deceleration period should be same length as acceleration period
				cruiseSteps = totalSteps - accelSteps - decelSteps; 			//Perform remaining steps, as cruise steps
			}

			cruiseSteps = totalSteps - accelSteps - decelSteps;	//Perform remaining steps as cruise steps
			initialDecelSteps = 0;								//No initial deceleration phase needed
		}

		else						//If current velocity is equal to desired velocity
		{
			state = CRUISE;	//We are already at desired speed, therefore we start at cruise phase
			decelSteps = rampStepCount(this->velocity, 0.0f, this->acceleration);	//Number of steps needed to decelerate the motor from top speed to full stop
			accelSteps = 0;	//No acceleration phase needed
			initialDecelSteps = 0;		//No initial deceleration phase needed

			if(decelSteps >= totalSteps)
			{
				cruiseSteps = 0;
				decelSteps = totalSteps;
			}
			else
			{
				cruiseSteps = totalSteps - decelSteps;	//Perform remaining steps as cruise steps
			}
		}
	}
	else
	{
		state = ACCEL;
		accelSteps = rampStepCount(this->velocity, 0.0f, this->acceleration);	//Number of steps to bring the motor to max speed (S = (V^2 - V0^2)/(2*a)))
				//No initial deceleration phase needed

		if(accelSteps > (totalSteps >> 1))	//If we need to accelerate for longer than half of the total steps, we need to start decelerating before we reach max speed
		{
			cruiseSteps = 0; 		//No cruise phase needed
			accelSteps = decelSteps = (totalSteps >> 1);				//Accelerate and decelerate for the same amount of steps (half the total steps)
			accelSteps += totalSteps - accelSteps - decelSteps;	//if there are still a step left to perform, due to rounding errors, do this step as an acceleration step
		}

		else
		{
			decelSteps = accelSteps;	//If top speed is reached before half the total steps are performed, deceleration period should be same length as acceleration period
			cruiseSteps = totalSteps - accelSteps - decelSteps;	//Perform remaining steps as cruise steps
		}
		startVelocity = 0.0;
	}
	cli();
	
		this->direction = dir;

		this->continous = 0;

		if(dir == CW)
		{
			if(this->direction != this->stepGeneratorDirection)
			{
				this->decelToAccelThreshold = this->stepsSinceReset - initialDecelSteps;
			}
			else
			{
				this->decelToAccelThreshold = this->stepsSinceReset + initialDecelSteps;
			}
			this->accelToCruiseThreshold = this->decelToAccelThreshold + accelSteps;
			this->cruiseToDecelThreshold = this->accelToCruiseThreshold + cruiseSteps;
			this->decelToStopThreshold = this->cruiseToDecelThreshold + decelSteps;
			if(state != INITDECEL)
			{
				PORTB |= (1 << 2);
			}
			else
			{
				PORTB &= ~(1 << 2);
			}
		}
		else
		{
			if(this->direction != this->stepGeneratorDirection)
			{
				this->decelToAccelThreshold = this->stepsSinceReset + initialDecelSteps;
			}
			else
			{
				this->decelToAccelThreshold = this->stepsSinceReset - initialDecelSteps;
			}
			this->accelToCruiseThreshold = this->decelToAccelThreshold - accelSteps;
			this->cruiseToDecelThreshold = this->accelToCruiseThreshold - cruiseSteps;
			this->decelToStopThreshold = this->cruiseToDecelThreshold - decelSteps;
			if(state != INITDECEL)
			{
				PORTB &= ~(1 << 2);
			}
			else
			{
				PORTB |= (1 << 2);
			}
			
		}
		this->currentPidSpeed = startVelocity;

		if(pointer->currentPidSpeed > 5.0)
		{
			pointer->stepDelay = (uint32_t)((STEPGENERATORFREQUENCY/(pointer->currentPidSpeed)) + 0.5);
		}
		else if(pointer->currentPidSpeed < -5.0)
		{
			pointer->stepDelay = (uint32_t)((STEPGENERATORFREQUENCY/(-pointer->currentPidSpeed)) + 0.5);
		}
		else
		{
			pointer->stepDelay = 20000;
		}
		this->state = state;
		this->targetPosition = this->decelToStopThreshold;
		this->brake = holdMode;
		
	sei();
	

	PORTD &= ~(1 << 4);
	TCCR3B |= (1 << CS30);
}

void uStepper8b::hardStop(bool holdMode)
{
	if(this->mode == DROPIN)
	{
		return;		//Drop in feature is activated. just return since this function makes no sense with drop in activated!
	}

	cli();
	
	this->stepsSinceReset = (int32_t)((float)this->encoder.angleMoved * this->stepConversion);
	this->targetPosition = this->stepsSinceReset;
	this->pidTargetPosition = this->targetPosition;
	this->decelToStopThreshold = this->targetPosition;
	pointer->decelToAccelThreshold = pointer->decelToStopThreshold;
	pointer->accelToCruiseThreshold = pointer->decelToStopThreshold;
	pointer->cruiseToDecelThreshold = pointer->decelToStopThreshold;

	this->state = DECEL;
	this->brake = holdMode;
	this->continous = 0;
	this->stepDelay = 2;
	
	sei();
	
	PORTD &= ~(1 << 4);
	TCCR3B |= (1 << CS30);
}

void uStepper8b::stop(bool brake)
{
	this->softStop(brake);
}

void uStepper8b::softStop(bool holdMode)
{
	uint32_t decelSteps = 0;
	float curVel = 0.0;

	if(this->mode == DROPIN)
	{
		return;		//Drop in feature is activated. just return since this function makes no sense with drop in activated!
	}

	cli();
	curVel = this->currentPidSpeed;
	decelSteps = rampStepCount(curVel, 0.0f, this->acceleration);
	if(this->direction == CW)
	{
		this->targetPosition = this->stepsSinceReset + decelSteps;
		pointer->decelToStopThreshold = this->targetPosition;
	}
	else
	{
		this->targetPosition = this->stepsSinceReset - decelSteps;
		pointer->decelToStopThreshold = this->targetPosition;
	}

	pointer->decelToAccelThreshold = pointer->decelToStopThreshold;
	pointer->accelToCruiseThreshold = pointer->decelToStopThreshold;
	pointer->cruiseToDecelThreshold = pointer->decelToStopThreshold;

	this->state = DECEL;
	this->brake = holdMode;
	this->continous = 0;
	this->currentPidSpeed = curVel;
	if(pointer->currentPidSpeed > 5.0)
	{
		pointer->stepDelay = (uint32_t)((STEPGENERATORFREQUENCY/(pointer->currentPidSpeed)) + 0.5);
	}
	else if(pointer->currentPidSpeed < -5.0)
	{
		pointer->stepDelay = (uint32_t)((STEPGENERATORFREQUENCY/(-pointer->currentPidSpeed)) + 0.5);
	}
	else
	{
		pointer->stepDelay = 20000;
	}
	
	sei();
	

	PORTD &= ~(1 << 4);
	TCCR3B |= (1 << CS30);
}

bool uStepper8b::checkConnectorOrientation(uint8_t mode)
{
	uint8_t data[2] = {0, 0};
	uint8_t i;
	uint16_t angle;
	int16_t angleDiff[3];

	// This routine always runs with the driver temporarily set to 16
	// microsteps, matching the original 50-step, 10 ms connector test.
	I2C.read(ENCODERADDR, ANGLE, 2, data);
	angle = (((uint16_t)data[0]) << 8 ) | (uint16_t)data[1];

	PORTB &= ~(1 << 2);

	for(i = 0; i < 50; i++)
	{
		PORTD |= (1 << 7);
		delayMicroseconds(1);
		PORTD &= ~(1 << 7);
		_delay_ms(10);
	}
	_delay_ms(10);

	angleDiff[0] = (int16_t)angle;

	I2C.read(ENCODERADDR, ANGLE, 2, data);
	angle = (((uint16_t)data[0]) << 8 ) | (uint16_t)data[1];

	angleDiff[0] -= (int16_t)angle;

	PORTB |= (1 << 2);

	for(i = 0; i < 50; i++)
	{
		PORTD |= (1 << 7);
		delayMicroseconds(1);
		PORTD &= ~(1 << 7);
		_delay_ms(10);
	}
	_delay_ms(10);

	angleDiff[1] = (int16_t)angle;

	I2C.read(ENCODERADDR, ANGLE, 2, data);
	angle = (((uint16_t)data[0]) << 8 ) | (uint16_t)data[1];

	angleDiff[1] -= (int16_t)angle;

	for(i = 0; i < 2; i++)
	{
		if(angleDiff[i] > 2048)
		{
			angleDiff[i] -= 4096;
		}
		else if(angleDiff[i] < -2048)
		{
			angleDiff[i] += 4096;
		}
	}

	bool directionOk = true;
	if((angleDiff[0] > 2 && angleDiff[1] < -2))
	{
		if(mode == DROPIN)
		{
			directionOk = this->driver.invertDirection();
		}
	}
	else
	{
		if(mode != DROPIN)
		{
			directionOk = this->driver.invertDirection();
		}
	}
	if(!directionOk)
	{
		return false;
	}

	if(mode == COMPLIANT)
	{
		uint8_t rawData[2];
		uint16_t rawBefore, rawAfter;
		TIMSK1 &= ~(1 << OCIE1A);

		I2C.read(ENCODERADDR, ANGLE, 2, rawData);
		rawBefore = (((uint16_t)rawData[0]) << 8) | (uint16_t)rawData[1];

		PORTB &= ~(1 << 2); // DIR low = CW
		for(i = 0; i < 10; i++)
		{
			PORTD |= (1 << 7);
			delayMicroseconds(1);
			PORTD &= ~(1 << 7);
			_delay_ms(10);
		}
		_delay_ms(10);

		I2C.read(ENCODERADDR, ANGLE, 2, rawData);
		rawAfter = (((uint16_t)rawData[0]) << 8) | (uint16_t)rawData[1];
		int16_t delta = (int16_t)rawAfter - (int16_t)rawBefore;
		if(delta > 2048)
		{
			delta -= 4096;
		}
		else if(delta < -2048)
		{
			delta += 4096;
		}
		if(delta > 0)
		{
			this->compliantDirSign = 1;
		}
		else if(delta < 0)
		{
			this->compliantDirSign = -1;
		}

		PORTB |= (1 << 2);
		for(i = 0; i < 10; i++)
		{
			PORTD |= (1 << 7);
			delayMicroseconds(1);
			PORTD &= ~(1 << 7);
			_delay_ms(10);
		}
		_delay_ms(10);

		TIMSK1 |= (1 << OCIE1A);
	}
	return true;
}

bool uStepper8b::setup(	uint8_t mode,
				float stepsPerRevolution,
				float pTerm,
				float iTerm,
				float dTerm,
				bool setHome,
				uint8_t invert,
				uint8_t runCurrent,
				uint8_t holdCurrent)
{
	dropinCliSettings_t tempSettings;

	if(this->configured)
	{
		this->abortSetup();
	}

	if(mode != NORMAL && mode != DROPIN && mode != PID && mode != COMPLIANT)
	{
		return false;
	}
	if(!isfinite((double)stepsPerRevolution) || !isfinite((double)pTerm) ||
	   !isfinite((double)iTerm) || !isfinite((double)dTerm))
	{
		return false;
	}
	if(runCurrent > 100 || holdCurrent > 100 || invert > 1)
	{
		return false;
	}

	uint16_t fullSteps = this->motorFullSteps ? this->motorFullSteps : 200;
	uint16_t selectedMicrosteps = this->microSteps;
	if(stepsPerRevolution != 0.0f)
	{
		if(stepsPerRevolution < 0.0f)
		{
			return false;
		}

		uint16_t requestedMicrosteps;
		if(stepsPerRevolution == (float)FULL || stepsPerRevolution == (float)HALF ||
		   stepsPerRevolution == (float)QUARTER || stepsPerRevolution == (float)EIGHT ||
		   stepsPerRevolution == (float)SIXTEEN)
		{
			// Preserve the original FULL/HALF/... setup constants.
			requestedMicrosteps = (uint16_t)stepsPerRevolution;
		}
		else
		{
			double ratio = (double)stepsPerRevolution / (double)fullSteps;
			double rounded = floor(ratio + 0.5);
			if(rounded < 1.0 || rounded > 256.0 || fabs(ratio - rounded) > 0.0001)
			{
				return false;
			}
			requestedMicrosteps = (uint16_t)rounded;
		}

		if(!validMicrostepping(requestedMicrosteps))
		{
			return false;
		}
		if(this->microsteppingSpecified && requestedMicrosteps != this->microSteps)
		{
			return false;
		}
		selectedMicrosteps = requestedMicrosteps;
	}
	else if(!validMicrostepping(selectedMicrosteps))
	{
		return false;
	}

	p = &(this->stepsSinceReset);
	this->pidDisabled = 1;
	this->mode = mode;
	this->compliantStepCount = 0;
	this->state = STOP;
	this->pidIntegral = 0.0f;
	this->pidIntegralReset = false;
	this->pidDropinIntegral = 0.0f;
	this->pidDropinIntegralReset = false;
	this->stallOldTargetPosition = 0.0f;
	this->stallOldEncoderPosition = 0.0f;
	this->stallEncoderPositionChange = 0.0f;
	this->stallTargetPositionChange = 0.0f;
	this->stallInternal = 0.0f;

	this->driver.setup();
	// Use the fixed 16-microstep, 50-step test configuration for the
	// connector-orientation check; apply the selected resolution afterwards.
	if(!this->driver.setMicrostepping(16))
	{
		this->abortSetup();
		return false;
	}
	this->driver.enableDriver();
	_delay_ms(200);

	this->updateConversionConstants();
	this->encoder.setup();
	if(setHome)
	{
		this->encoder.setHome();
	}
	else
	{
		this->stepsSinceReset = 0;
		this->targetPosition = 0;
		this->pidTargetPosition = 0.0f;
		this->pidError = 0;
	}

	if(this->mode)
	{
		if(this->mode == DROPIN)
		{
			//Set Enable, Step and Dir signal pins from 3dPrinter controller as inputs
			pinMode(2,INPUT);
			pinMode(3,INPUT);
			pinMode(4,INPUT);
			//Enable internal pull-up resistors on the above pins
			digitalWrite(2,HIGH);
			digitalWrite(3,HIGH);
			digitalWrite(4,HIGH);
			EICRA = 0x06;
			EIMSK = 0x03;

			Serial.begin(9600);

			tempSettings.P.f = pTerm;
			tempSettings.I.f = iTerm;
			tempSettings.D.f = dTerm;
			tempSettings.invert = invert;
			tempSettings.runCurrent = runCurrent;
			tempSettings.holdCurrent = holdCurrent;
			tempSettings.checksum = this->dropinSettingsCalcChecksum(&tempSettings);

			if(tempSettings.checksum != EEPROM.read(sizeof(dropinCliSettings_t)))
			{
				this->dropinSettings = tempSettings;
				this->saveDropinSettings();
				EEPROM.put(sizeof(dropinCliSettings_t),this->dropinSettings.checksum);
				this->loadDropinSettings();
			}
			else
			{
				if(!this->loadDropinSettings())
				{
					this->dropinSettings = tempSettings;
					this->saveDropinSettings();
					EEPROM.put(sizeof(dropinCliSettings_t),this->dropinSettings.checksum);
					this->loadDropinSettings();
				}
			}
			delay(10000);
  			this->dropinPrintHelp();
		}
		else
		{
			//Scale supplied controller coefficents. This is done to enable the user to use easier to manage numbers for these coefficients.
		    this->pTerm = pTerm;
			this->iTerm = iTerm * ENCODERINTSAMPLETIME;
		    this->dTerm = dTerm * ENCODERINTFREQ;
		}
	}

	if(this->mode != DROPIN)
	{
		this->driver.setCurrent(runCurrent, holdCurrent);
	}

	if(!this->checkConnectorOrientation(mode))
	{
		this->abortSetup();
		return false;
	}

	if(!this->driver.setMicrostepping(selectedMicrosteps))
	{
		this->abortSetup();
		return false;
	}
	this->microSteps = selectedMicrosteps;
	this->updateConversionConstants();

	if(setHome)
	{
		this->encoder.setHome();
	}
	else
	{
		this->stepsSinceReset = 0;
		this->targetPosition = 0;
		this->pidTargetPosition = 0.0f;
		this->pidError = 0;
	}

	if(this->mode == COMPLIANT)
	{
		if(!this->driver.configureTorqueMode(this->microSteps))
		{
			this->abortSetup();
			return false;
		}
		this->encoder.configureFastFilter();
		this->compliantStepCount = 0;
		this->compliantRotorOffset = 0.0f;
		this->compliantTargetPosition = 0.0f;
		this->compliantLoadAngle = 0.0f;
		this->compliantTorque = 0.0f;
		this->compliantSpringDemand = 0.0f;
		this->compliantStallTicks = 0;
		this->compliantKickCooldown = 0;
		this->compliantKickTicks = 0;
		this->compliantRecovering = false;
		this->compliantRecoverTicks = 0;
		this->compliantDriverOff = false;
		this->compliantFreewheelTicks = 0;
		this->compliantPrevRotorCw = 0.0f;
		this->compliantLastRotorCw = 0.0f;
		this->compliantMotionTicks = 0;
		this->compliantMotionRefCw = 0.0f;
		this->compliantRotorSlowCw = 0.0f;
		this->compliantRotorVelocity = 0.0f;
		this->compliantStictionAssist = 0.0f;
		this->compliantMotionDiv = 0;
		this->compliantRunCurrent = runCurrent;
		this->compliantHoldCurrent = holdCurrent;
		{
			uint8_t runCS = (uint8_t)((float)runCurrent * 0.31f);
			uint8_t holdCS = (uint8_t)((float)holdCurrent * 0.31f);
			this->compliantRunCS = runCS > 31 ? 31 : runCS;
			this->compliantHoldCS = holdCS > 31 ? 31 : holdCS;
			this->compliantHoldScale = (float)(this->compliantHoldCS + 1) /
									   (float)(this->compliantRunCS + 1);
		}
		this->compliantCurrentHigh = false;
		this->compliantLastCurrentChangeMs = millis();
		this->state = STOP;
		this->continous = 0;
		this->pidError = 0;
		this->stepGeneratorDirectionPid = CW;
		this->stepDelay = 4;
		this->currentPidSpeed = 0.0f;
		this->currentPidAcceleration = 0.0f;
		compliantSetDriverCurrent(this->driver, holdCurrent, holdCurrent, this->compliantHoldCS);
	}

	this->pidDisabled = 0;
	TCNT3 = 0;
	ICR3 = 159;
	TIFR3 = 0;
	TIMSK3 = (1 << OCIE3A);
	TCCR3A = (1 << WGM31);
	TCCR3B = (1 << WGM32) | (1 << WGM33);
	this->configured = true;
	sei();
	return true;
}

void uStepper8b::abortSetup(void)
{
	uint8_t sreg = SREG;
	cli();
	TIMSK1 &= ~(1 << OCIE1A);
	TIMSK3 = 0;
	TCCR3B &= ~(1 << CS30);
	this->driver.disableDriver();
	this->configured = false;
	SREG = sreg;
}

void uStepper8b::enableMotor(void)
{
	this->driver.enableDriver();				//Enable motor driver
}

void uStepper8b::disableMotor(void)
{
	this->driver.disableDriver();			//Disable motor driver
}

bool uStepper8b::getCurrentDirection(void)
{
	return this->direction;
}

uint8_t uStepper8b::getMotorState(void)
{
	if(this->state != STOP)
	{
		return this->state;		//Motor running
	}

	return 0;			//Motor not running
}

int32_t uStepper8b::getStepsSinceReset(void)
{
	return this->stepsSinceReset;
}

void uStepper8b::setCurrent(uint8_t runCurrent, uint8_t holdCurrent)
{
	this->driver.setCurrent(runCurrent, holdCurrent);
}

void uStepper8b::setHoldCurrent(uint8_t holdCurrent)
{
	this->driver.setHoldCurrent(holdCurrent);
}

void uStepper8b::setRunCurrent(uint8_t runCurrent)
{
	this->driver.setRunCurrent(runCurrent);
}

//Skal GennemgÃ¥s !
float uStepper8b::moveToEnd(bool dir, float stallSensitivity)
{
	uint8_t checks = 0;
  	float pos = 0.0;
  	float lengthMoved;

  	if(this->mode == DROPIN)
  	{
  		return 0.0;		//Doesn't make sense in dropin mode
  	}

  	lengthMoved = this->encoder.getAngleMoved();

  	this->stop(HARD);
	_delay_ms(50);
  	this->runContinous(dir);
  	_delay_ms(200);
	while(!this->isStalled(stallSensitivity));
	this->stop(SOFT);//stop motor without brake

	this->moveSteps(20, !dir, SOFT);
	while(this->getMotorState())
	{
		_delay_ms(1);
	}
	_delay_ms(100);
	if(dir == CW)
	{
		lengthMoved = this->encoder.getAngleMoved() - lengthMoved;
	}
	else
	{
		lengthMoved -= this->encoder.getAngleMoved();
	}
  	this->encoder.setHome();//set new home position

  	return lengthMoved;
}

void uStepper8b::moveToAngle(float angle, bool holdMode)
{
	float diff;
	uint32_t steps;

	diff = angle - this->encoder.getAngleMoved();
	steps = (uint32_t)((abs(diff)*angleToStep) + 0.5);

	if(diff < 0.0)
	{
		this->moveSteps(steps, CCW, holdMode);
	}
	else
	{
		this->moveSteps(steps, CW, holdMode);
	}
}

void uStepper8b::moveAngle(float angle, bool holdMode)
{
	int32_t steps;

	if(angle < 0.0)
	{
		steps = -(int32_t)((angle*angleToStep) - 0.5);
		this->moveSteps(steps, CCW, holdMode);
	}
	else
	{
		steps = (int32_t)((angle*angleToStep) + 0.5);
		this->moveSteps(steps, CW, holdMode);
	}
}

void uStepper8b::pid(float error)
{
	float u, uSat, temp;
	float limit = abs(this->currentPidSpeed) + 6000.0;

	if(this->pidDisabled)
	{
		this->pidIntegral = 0.0f;
		this->pidIntegralReset = false;
		this->currentPidError = 0.0;
		if(this->state == STOP)
		{
			if(this->brake == BRAKEON)
			{
				PORTD &= ~(1 << 4);
			}
			else
			{
				PORTD |= (1 << 4);
			}
		}
		
		return;
	}

	PORTD &= ~(1 << 4);

	this->currentPidError = error;

	u = error*this->pTerm;

	if(u > 0.0)
	{
		if(u > limit)
		{
			u = limit;
		}
	}
	else if(u < 0.0)
	{
		if(u < -limit)
		{
			u = -limit;
		}
	}

	this->pidIntegral += error*this->iTerm;

	if(this->pidIntegral > 10000.0f)
	{
		this->pidIntegral = 10000.0f;
	}
	else if(this->pidIntegral < -10000.0f)
	{
		this->pidIntegral = -10000.0f;
	}

	u += this->pidIntegral;

	if(u > 100000 || u < -100000)
	{
		uSat = 100000;
		uSat = ((u > 0) - (u < 0)) * uSat;
	}
	else
	{
		uSat = u;
	}

	if(error < -2.0 || error > 2.0)
	{
		if(error < 0.0)
		{
			if(error < -255.0)
			{
				this->pidError = 255;
			}
			else
			{
				this->pidError = (uint8_t)-error;
			}
		}
		else
		{
			if(error > 255.0)
			{
				this->pidError = 255;
			}
			else
			{
				this->pidError = (uint8_t)error;
			}
		}
		TCCR3B |= (1 << CS30);
	}
	else
	{

		if(this->state == STOP)
		{
			TCCR3B &= ~(1 << CS30);
		}
		this->pidError = 0;
	}

	if(uSat > 5.0)
	{
		temp = (uint32_t)((STEPGENERATORFREQUENCY/uSat) + 0.5);
		this->stepGeneratorDirectionPid = CW;

		cli();
		pointer->stepDelay = temp;
		sei();
	}
	else if(uSat < -5.0)
	{
		this->stepGeneratorDirectionPid = CCW;

		temp = (uint32_t)((STEPGENERATORFREQUENCY/-uSat) + 0.5);
		cli();
		pointer->stepDelay = temp;
		sei();
	}
	else if(uSat > 0.0)
	{
		this->stepGeneratorDirectionPid = CW;
		cli();
		pointer->stepDelay = 20000;
		sei();
	}
	else if(uSat < 0.0)
	{
		this->stepGeneratorDirectionPid = CCW;

		cli();
		pointer->stepDelay = 20000;
		sei();
	}
	else
	{
		this->stepGeneratorDirectionPid = this->stepGeneratorDirection;
		cli();
		pointer->stepDelay = 20000;
		sei();
	}
}

void uStepper8b::compliantLoop(void)
{
	const float PI_F = 3.14159265f;
	const uint32_t STEP_DELAY = 4UL; // 25 kHz max step rate from the 100 kHz timer

	float rotorSteps = (float)this->encoder.angleMoved * this->stepConversion;
	float rotorCw = (float)this->compliantDirSign * rotorSteps;
	float prevRotorCw = this->compliantPrevRotorCw;
	this->compliantPrevRotorCw = rotorCw;
	float rawVelocity = (rotorCw - prevRotorCw) * this->stepToAngle * ENCODERINTFREQ;
	this->compliantRotorVelocity += (rawVelocity - this->compliantRotorVelocity) * 0.25f;
	this->compliantRotorSlowCw += (rotorCw - this->compliantRotorSlowCw) * 0.08f;
	float targetCw = (float)this->compliantDirSign * this->compliantTargetPosition;
	float errorSteps = targetCw - rotorCw;
	float errorDeg = errorSteps * this->stepToAngle;

	// Motion detector for the idle/run current switch. Evaluated every 16 ms
	// with a slight leak so encoder jitter does not accumulate. The 0.45 deg
	// threshold is well above the AS5600 fast-filter noise (sigma ~0.04 deg)
	// so a stationary shaft does not pulse the run current.
	this->compliantMotionDiv++;
	if(this->compliantMotionDiv >= 8)
	{
		this->compliantMotionDiv = 0;
		float deltaCw = rotorCw - this->compliantMotionRefCw;
		if(fabsf(deltaCw) * this->stepToAngle > 0.45f)
		{
			this->compliantMotionRefCw = rotorCw;
			this->compliantMotionTicks = 60; // about 120 ms
		}
		else
		{
			this->compliantMotionRefCw += deltaCw * 0.2f;
		}
	}
	if(this->compliantMotionTicks > 0)
	{
		this->compliantMotionTicks--;
	}

	float limit = this->compliantTorqueLimit;
	if(limit < 0.0f) limit = 0.0f;
	if(limit > 100.0f) limit = 100.0f;

	// Spring torque in percent of the run-current maximum torque. The load
	// angle is compensated for the active current scale below so the spring
	// keeps its stiffness when the current is reduced at standstill.
	// Velocity damping supplies phase lead so the discrete 500 Hz loop stays
	// damped on a free (low-inertia) motor instead of oscillating or running away.
	float torque = errorDeg * this->compliantStiffness;
	torque -= this->compliantRotorVelocity * this->compliantStiffness * this->compliantDampingTime;
	if(torque > limit) torque = limit;
	else if(torque < -limit) torque = -limit;

	// Ramped stiction-break assist: while the shaft is stationary near the
	// target, ramp a small extra torque toward the target until the shaft
	// starts to move, then decay it quickly so it cannot launch the rotor.
	bool assistAllowed = !this->compliantRecovering && limit > 0.0f &&
	                     this->compliantStiffness > 0.0f &&
	                     fabsf(errorDeg) > 0.30f && fabsf(errorDeg) < 30.0f &&
	                     fabsf(this->compliantRotorVelocity) < 100.0f;
	if(assistAllowed)
	{
		float step = 150.0f * ENCODERINTSAMPLETIME; // %/s -> % per 2 ms tick
		if(errorDeg > 0.0f) this->compliantStictionAssist += step;
		else this->compliantStictionAssist -= step;
		float assistLimit = 85.0f;
		if(assistLimit > limit) assistLimit = limit;
		if(this->compliantStictionAssist > assistLimit) this->compliantStictionAssist = assistLimit;
		else if(this->compliantStictionAssist < -assistLimit) this->compliantStictionAssist = -assistLimit;
	}
	else
	{
		this->compliantStictionAssist *= 0.85f;
		if(fabsf(this->compliantStictionAssist) < 0.05f) this->compliantStictionAssist = 0.0f;
	}
	torque += this->compliantStictionAssist;

	// Keep the spring + assist inside the configured torque limit as well.
	if(torque > limit) torque = limit;
	else if(torque < -limit) torque = -limit;
	if(torque > 100.0f) torque = 100.0f;
	else if(torque < -100.0f) torque = -100.0f;
	this->compliantKickTicks = (fabsf(this->compliantStictionAssist) > 0.5f) ? 1 : 0;
	// Include the assist in the demand seen by compliantService() so a larger
	// static-friction/cogging barrier can request run current.
	this->compliantSpringDemand = torque;

	// With a reduced hold current the same physical torque needs a larger
	// electrical load angle. Compensate up to the available torque scale; above
	// that the spring saturates at the hold current's maximum torque.
	float currentScale = this->compliantCurrentHigh ? 1.0f : this->compliantHoldScale;
	if(currentScale < 0.01f) currentScale = 0.01f;
	float ratio = (torque * 0.01f) / currentScale;
	if(ratio > 0.9999f) ratio = 0.9999f;
	else if(ratio < -0.9999f) ratio = -0.9999f;

	float loadAngle = asinf(ratio);
	float maxLoad = this->compliantMaxLoadAngle * (PI_F / 180.0f);
	if(loadAngle > maxLoad) loadAngle = maxLoad;
	else if(loadAngle < -maxLoad) loadAngle = -maxLoad;
	float appliedTorque = sinf(loadAngle) * currentScale * 100.0f;

	float loadSteps = loadAngle * this->electricalStepsPerCycle / (2.0f * PI_F);
	float rotorAdjusted = rotorCw + this->compliantRotorOffset;
	float desired = rotorAdjusted + loadSteps;

	cli();
	int32_t currentCount = this->compliantStepCount;
	float actualLoadAngle = ((float)currentCount - rotorAdjusted) * 360.0f / this->electricalStepsPerCycle;
	// Trigger only when the field is close to the unstable 180 deg lag point.
	// The old 80 deg threshold left almost no margin above the normal 60 deg
	// working lead, so an ordinary hand push tripped recovery continuously.
	if(fabsf(actualLoadAngle) > 140.0f)
	{
		if(!this->compliantRecovering)
		{
			this->compliantRecoverTicks = 250; // up to 500 ms catch-up/freewheel
		}
		this->compliantRecovering = true;
	}
	if(this->compliantRecovering)
	{
		// The commanded vector has fallen far behind the rotor (a hard
		// back-drive). Remove torque and let the step follower catch up while
		// the driver stays enabled (compliantService zeroes the current) so its
		// internal step phase keeps tracking every catch-up STEP pulse.
		desired = rotorAdjusted;
		appliedTorque = 0.0f;
		this->compliantSpringDemand = 0.0f;
		this->compliantStictionAssist = 0.0f;
		this->compliantKickTicks = 0;
		if(this->compliantRecoverTicks > 0)
		{
			this->compliantRecoverTicks--;
		}
		bool slow = fabsf(this->compliantRotorVelocity) < 150.0f;
		bool aligned = fabsf(actualLoadAngle) < 20.0f;
		if((slow && aligned) || this->compliantRecoverTicks == 0)
		{
			this->compliantRecovering = false;
		}
	}
	int32_t targetCount = (int32_t)(desired >= 0.0f ? desired + 0.5f : desired - 0.5f);
	int32_t delta = targetCount - currentCount;
	bool timerRunning = (TCCR3B & (1 << CS30)) != 0;

	if(delta != 0)
	{
		uint32_t steps = (delta > 0) ? (uint32_t)delta : (uint32_t)(-delta);
		uint32_t window = steps * STEP_DELAY + 1UL;
		if(window > 255UL) window = 255UL;
		if(window < STEP_DELAY + 1UL) window = STEP_DELAY + 1UL;

		this->stepGeneratorDirectionPid = (delta > 0) ? CW : CCW;
		this->stepDelay = STEP_DELAY;
		this->pidError = (uint8_t)window;
		this->state = STOP;
		if(!timerRunning)
		{
			this->cntSinceLastStep = 0;
		}
		TCCR3B |= (1 << CS30);
	}
	else
	{
		this->pidError = 0;
		this->state = STOP;
		TCCR3B &= ~(1 << CS30);
	}

	this->compliantLoadAngle = (float)(currentCount - rotorAdjusted) * 360.0f / this->electricalStepsPerCycle;
	this->compliantTorque = appliedTorque;
	this->currentPidError = errorSteps;
	sei();
}

void uStepper8b::compliantService(void)
{
	if(this->mode != COMPLIANT)
	{
		return;
	}

	uint32_t now = millis();

	// During a hard back-drive recovery the field cannot follow the rotor at
	// 500 Hz with the normal lead. Zero the coil current but keep the driver
	// enabled while the Timer3 step follower catches up: the TMC2209 then keeps
	// its internal microstep phase aligned with compliantStepCount. Disabling
	// ENN here caused the catch-up pulses to be lost, leaving an arbitrary
	// electrical phase offset that made the shaft run away or settle off target.
	if(this->compliantRecovering)
	{
		if(!this->compliantDriverOff)
		{
			compliantSetDriverCurrent(this->driver, 0, 0, 0);
			this->compliantDriverOff = true;
			this->compliantCurrentHigh = false;
			this->compliantLastCurrentChangeMs = now;
		}
		return;
	}
	if(this->compliantDriverOff)
	{
		this->driver.enableDriver();
		compliantSetDriverCurrent(this->driver, this->compliantHoldCurrent,
		                          this->compliantHoldCurrent, this->compliantHoldCS);
		this->compliantDriverOff = false;
		this->compliantCurrentHigh = false;
		this->compliantLastCurrentChangeMs = now;
		return;
	}

	// With identical run and hold current there is nothing to switch.
	if(this->compliantRunCS == this->compliantHoldCS)
	{
		if(this->compliantCurrentHigh)
		{
			this->compliantCurrentHigh = false;
		}
		return;
	}

	float springDemand = fabsf(this->compliantSpringDemand);
	float maxLoadSin = sinf(this->compliantMaxLoadAngle * (3.14159265f / 180.0f));
	float holdCap = this->compliantHoldScale * maxLoadSin * 100.0f;
	bool active = (this->compliantMotionTicks > 0);
	bool high = this->compliantCurrentHigh;

	if(!high)
	{
		// A larger target step or a real motion starts immediately with run
		// current; a static spring torque that the hold current can supply
		// comfortably stays in hold current.
		if(active || springDemand > holdCap * 0.95f)
		{
			high = true;
		}
	}
	else
	{
		// Drop back to hold current only when the shaft is stationary and the
		// spring demand is inside what the hold current can deliver.
		if(!active && springDemand < holdCap * 0.88f)
		{
			if((uint32_t)(now - this->compliantLastCurrentChangeMs) > 60UL)
			{
				high = false;
			}
		}
	}

	if(high != this->compliantCurrentHigh)
	{
		this->compliantCurrentHigh = high;
		this->compliantLastCurrentChangeMs = now;
		uint8_t current = high ? this->compliantRunCurrent : this->compliantHoldCurrent;
		uint8_t currentCS = high ? this->compliantRunCS : this->compliantHoldCS;
		compliantSetDriverCurrent(this->driver, current, current, currentCS);
	}
}

void uStepper8b::setCompliantCurrent(uint8_t runPercent, uint8_t holdPercent)
{
	this->compliantRunCurrent = runPercent;
	this->compliantHoldCurrent = holdPercent;
	uint8_t runCS = (uint8_t)((float)runPercent * 0.31f);
	uint8_t holdCS = (uint8_t)((float)holdPercent * 0.31f);
	this->compliantRunCS = runCS > 31 ? 31 : runCS;
	this->compliantHoldCS = holdCS > 31 ? 31 : holdCS;
	this->compliantHoldScale = (float)(this->compliantHoldCS + 1) /
							   (float)(this->compliantRunCS + 1);
	if(this->mode == COMPLIANT)
	{
		this->compliantCurrentHigh = false;
		this->compliantLastCurrentChangeMs = millis();
		compliantSetDriverCurrent(this->driver, holdPercent, holdPercent, this->compliantHoldCS);
	}
}

void uStepper8b::setCompliantPosition(float degrees)
{
	cli();
	this->compliantStictionAssist = 0.0f;
	this->compliantTargetPosition = degrees * this->angleToStep;
	this->compliantMotionRefCw = (float)this->compliantDirSign *
								 (float)this->encoder.angleMoved * this->stepConversion;
	this->compliantMotionTicks = 100;
	sei();
}

void uStepper8b::setCompliantStiffness(float percentPerDegree)
{
	if(percentPerDegree < 0.0f) percentPerDegree = 0.0f;
	this->compliantStiffness = percentPerDegree;
}

void uStepper8b::setCompliantDampingTime(float seconds)
{
	if(seconds < 0.0f) seconds = 0.0f;
	if(seconds > 0.2f) seconds = 0.2f;
	this->compliantDampingTime = seconds;
}

float uStepper8b::getCompliantVelocity(void)
{
	return this->compliantRotorVelocity;
}

void uStepper8b::setCompliantTorqueLimit(float percent)
{
	if(percent < 0.0f) percent = 0.0f;
	if(percent > 100.0f) percent = 100.0f;
	this->compliantTorqueLimit = percent;
}

void uStepper8b::setCompliantMaxLoadAngle(float degrees)
{
	if(degrees < 0.0f) degrees = 0.0f;
	if(degrees > 85.0f) degrees = 85.0f;
	this->compliantMaxLoadAngle = degrees;
}

void uStepper8b::zeroCompliantPosition(void)
{
	if(this->mode != COMPLIANT)
	{
		return;
	}

	cli();
	float rotorBefore = (float)this->compliantDirSign * (float)this->encoder.angleMoved * this->stepConversion;
	this->pidError = 0;
	TCCR3B &= ~(1 << CS30);
	sei();

	this->encoder.setHome();

	cli();
	this->compliantRotorOffset += rotorBefore;
	this->compliantTargetPosition = 0.0f;
	this->compliantLoadAngle = 0.0f;
	this->compliantTorque = 0.0f;
	this->compliantSpringDemand = 0.0f;
	this->compliantStallTicks = 0;
	this->compliantKickCooldown = 0;
	this->compliantKickTicks = 0;
	this->compliantRecovering = false;
	this->compliantRecoverTicks = 0;
	if(this->compliantDriverOff)
	{
		this->driver.enableDriver();
		compliantSetDriverCurrent(this->driver, this->compliantHoldCurrent,
		                          this->compliantHoldCurrent, this->compliantHoldCS);
		this->compliantDriverOff = false;
		this->compliantCurrentHigh = false;
	}
	this->compliantFreewheelTicks = 0;
	this->compliantPrevRotorCw = 0.0f;
	this->compliantLastRotorCw = 0.0f;
	this->compliantRotorVelocity = 0.0f;
	this->compliantStictionAssist = 0.0f;
	this->compliantMotionTicks = 0;
	this->compliantMotionRefCw = 0.0f;
	this->compliantRotorSlowCw = 0.0f;
	this->compliantMotionDiv = 0;
	this->compliantLastCurrentChangeMs = millis();
	this->pidError = 0;
	this->state = STOP;
	sei();
}

bool uStepper8b::setMotorFullSteps(uint16_t fullSteps)
{
	if(fullSteps == 0)
	{
		return false;
	}
	if(this->configured)
	{
		// Changing the mechanical full-step model after setup would require
		// reinterpreting the hardware phase/pulse history. Require a fresh
		// setup() instead of corrupting position or COMPLIANT load-angle state.
		return false;
	}
	this->motorFullSteps = fullSteps;
	return true;
}

float uStepper8b::getCompliantLoadAngle(void)
{
	return this->compliantLoadAngle;
}

float uStepper8b::getCompliantTorque(void)
{
	return this->compliantTorque;
}

float uStepper8b::getCompliantTarget(void)
{
	return this->compliantTargetPosition * this->stepToAngle;
}

void uStepper8b::disablePid(void)
{
	this->pidDisabled = 1;
}

void uStepper8b::enablePid(void)
{
	cli();
		this->pidDisabled = 0;
		this->pidTargetPosition = this->encoder.angleMoved * this->stepConversion;
		this->targetPosition = this->pidTargetPosition;
		this->state = STOP;
		this->pidError = 0;
	sei();
}

float uStepper8b::getPidError(void)
{
	return this->currentPidError;
}

void uStepper8b::pidDropin(float error)
{
	float u;
	float limit = abs(this->currentPidSpeed) + 6000.0;

	PORTD &= ~(1 << 4);

	this->currentPidError = error;

	u = error*this->pTerm;

	if(u > 0.0)
	{
		if(u > limit)
		{
			u = limit;
		}
	}
	else if(u < 0.0)
	{
		if(u < -limit)
		{
			u = -limit;
		}
	}

	this->pidDropinIntegral += error*this->iTerm;

	if(this->pidDropinIntegral > 10000.0f)
	{
		this->pidDropinIntegral = 10000.0f;
	}
	else if(this->pidDropinIntegral < -10000.0f)
	{
		this->pidDropinIntegral = -10000.0f;
	}

	if(error > -10 && error < 10)
	{
		if(!this->pidDropinIntegralReset)
		{
			this->pidDropinIntegralReset = true;
			this->pidDropinIntegral = 0.0f;
		}
	}
	else
	{
		this->pidDropinIntegralReset = false;
	}

	u += this->pidDropinIntegral;
	u *= this->stepsPerSecondToRPM;

	this->driver.setVelocity(u);
}

bool uStepper8b::detectStall(void)
{
	float encoderPosition = ((float)this->encoder.angleMoved*this->stepConversion);

	this->stallEncoderPositionChange *= 0.99f;
	this->stallEncoderPositionChange += 0.01f*(this->stallOldEncoderPosition - encoderPosition);
	this->stallOldEncoderPosition = encoderPosition;

	this->stallTargetPositionChange *= 0.99f;
	this->stallTargetPositionChange += 0.01f*(this->stallOldTargetPosition - this->pidTargetPosition);
	this->stallOldTargetPosition = this->pidTargetPosition;

	if(abs(this->stallEncoderPositionChange) < abs(this->stallTargetPositionChange)*0.5f)
	{
		this->stallInternal *= this->stallSensitivity;
		this->stallInternal += 1.0f-this->stallSensitivity;
	}
	else
	{
		this->stallInternal *= this->stallSensitivity;
	}

	if(this->stallInternal >= 0.95f)		//3 timeconstants
	{
		this->stall = true;
	}
	else
	{
		this->stall = false;
	}
	return this->stall;
}

bool uStepper8b::isStalled(float stallSensitivity)
{
	if(stallSensitivity > 1.0f)
	{
		stallSensitivity = 1.0f;
	}
	else if(stallSensitivity < 0.0f)
	{
		stallSensitivity = 0.0f;
	}
	this->stallSensitivity = stallSensitivity;

	return this->stall;
}

void uStepper8b::setProportional(float P)
{
	this->pTerm = P;
}

void uStepper8b::setIntegral(float I)
{
	this->iTerm = I * ENCODERINTSAMPLETIME; 
}

void uStepper8b::setDifferential(float D)
{
	this->dTerm = D * ENCODERINTFREQ;
}

void uStepper8b::invertDropinDir(bool invert)
{
	this->invertPidDropinDirection = invert;
}

void uStepper8b::parseCommand(String *cmd)
{
  uint8_t i = 0;
  String value;

  if(cmd->charAt(2) == ';')
  {
    Serial.println("COMMAND NOT ACCEPTED");
    return;
  }

  value.remove(0);
  /****************** SET P Parameter ***************************
  *                                                            *
  *                                                            *
  **************************************************************/
  if(cmd->substring(0,2) == String("P="))
  {
    for(i = 2;;i++)
    {
      if(cmd->charAt(i) >= '0' && cmd->charAt(i) <= '9')
      {
        value.concat(cmd->charAt(i));
      }
      else if(cmd->charAt(i) == '.')
      {
        value.concat(cmd->charAt(i));
        i++;
        break;
      }
      else if(cmd->charAt(i) == ';')
      {
        break;
      }
      else
      {
        Serial.println("COMMAND NOT ACCEPTED");
        return;
      }
    }
    
    for(;;i++)
    {
      if(cmd->charAt(i) >= '0' && cmd->charAt(i) <= '9')
      {
        value.concat(cmd->charAt(i));
      }
      else if(cmd->charAt(i) == ';')
      {
        Serial.print("COMMAND ACCEPTED. P = ");
        Serial.println(value.toFloat(),4);
        this->dropinSettings.P.f = value.toFloat();
    	this->saveDropinSettings();
        this->setProportional(value.toFloat());
        return;
      }
      else
      {
        Serial.println("COMMAND NOT ACCEPTED");
        return;
      }
    }
  }

/****************** SET I Parameter ***************************
  *                                                            *
  *                                                            *
  **************************************************************/
  else if(cmd->substring(0,2) == String("I="))
  {
    for(i = 2;;i++)
    {
      if(cmd->charAt(i) >= '0' && cmd->charAt(i) <= '9')
      {
        value.concat(cmd->charAt(i));
      }
      else if(cmd->charAt(i) == '.')
      {
        value.concat(cmd->charAt(i));
        i++;
        break;
      }
      else if(cmd->charAt(i) == ';')
      {
        break;
      }
      else
      {
        Serial.println("COMMAND NOT ACCEPTED");
        return;
      }
    }
    
    for(;;i++)
    {
      if(cmd->charAt(i) >= '0' && cmd->charAt(i) <= '9')
      {
        value.concat(cmd->charAt(i));
      }
      else if(cmd->charAt(i) == ';')
      {
        Serial.print("COMMAND ACCEPTED. I = ");
        Serial.println(value.toFloat(),4);

        this->dropinSettings.I.f = value.toFloat();
    	this->saveDropinSettings();
        this->setIntegral(value.toFloat());
        return;
      }
      else
      {
        Serial.println("COMMAND NOT ACCEPTED");
        return;
      }
    }
  }

/****************** SET D Parameter ***************************
  *                                                            *
  *                                                            *
  **************************************************************/
  else if(cmd->substring(0,2) == String("D="))
  {
    for(i = 2;;i++)
    {
      if(cmd->charAt(i) >= '0' && cmd->charAt(i) <= '9')
      {
        value.concat(cmd->charAt(i));
      }
      else if(cmd->charAt(i) == '.')
      {
        value.concat(cmd->charAt(i));
        i++;
        break;
      }
      else if(cmd->charAt(i) == ';')
      {
        break;
      }
      else
      {
        Serial.println("COMMAND NOT ACCEPTED");
        return;
      }
    }
    
    for(;;i++)
    {
      if(cmd->charAt(i) >= '0' && cmd->charAt(i) <= '9')
      {
        value.concat(cmd->charAt(i));
      }
      else if(cmd->charAt(i) == ';')
      {
        Serial.print("COMMAND ACCEPTED. D = ");
        Serial.println(value.toFloat(),4);
        this->dropinSettings.D.f = value.toFloat();
    	this->saveDropinSettings();
        this->setDifferential(value.toFloat());
        return;
      }
      else
      {
        Serial.println("COMMAND NOT ACCEPTED");
        return;
      }
    }
  }

/****************** invert Direction ***************************
  *                                                            *
  *                                                            *
  **************************************************************/
  else if(cmd->substring(0,6) == String("invert"))
  {
      if(cmd->charAt(6) != ';')
      {
        Serial.println("COMMAND NOT ACCEPTED");
        return;
      }
      if(this->invertPidDropinDirection)
      {
      	Serial.println(F("Direction normal!"));
      	this->dropinSettings.invert = 0;
    	this->saveDropinSettings();
        this->invertDropinDir(0);
        return;
      }
      else
      {
      	Serial.println(F("Direction inverted!"));
      	this->dropinSettings.invert = 1;
    	this->saveDropinSettings();
        this->invertDropinDir(1);
        return;
      }
  }

  /****************** get Current Pid Error ********************
  *                                                            *
  *                                                            *
  **************************************************************/
  else if(cmd->substring(0,5) == String("error"))
  {
      if(cmd->charAt(5) != ';')
      {
        Serial.println("COMMAND NOT ACCEPTED");
        return;
      }
      Serial.print(F("Current Error: "));
      Serial.print(this->getPidError());
      Serial.println(F(" Steps"));
  }

  /****************** Get run/hold current settings ************
  *                                                            *
  *                                                            *
  **************************************************************/
  else if(cmd->substring(0,7) == String("current"))
  {
      if(cmd->charAt(7) != ';')
      {
        Serial.println("COMMAND NOT ACCEPTED");
        return;
      }
      Serial.print(F("Run Current: "));
      Serial.print(this->driver.getRunCurrent());
      Serial.println(F(" %"));
      Serial.print(F("Hold Current: "));
      Serial.print(this->driver.getHoldCurrent());
      Serial.println(F(" %"));
  }

  /****************** Get PID Parameters ***********************
  *                                                            *
  *                                                            *
  **************************************************************/
  else if(cmd->substring(0,10) == String("parameters"))
  {
      if(cmd->charAt(10) != ';')
      {
        Serial.println("COMMAND NOT ACCEPTED");
        return;
      }
      Serial.print(F("P: "));
      Serial.print(this->dropinSettings.P.f,4);
      Serial.print(F(", "));
      Serial.print(F("I: "));
      Serial.print(this->dropinSettings.I.f,4);
      Serial.print(F(", "));
      Serial.print(F("D: "));
      Serial.println(this->dropinSettings.D.f,4);
  }

  /****************** Help menu ********************************
  *                                                            *
  *                                                            *
  **************************************************************/
  else if(cmd->substring(0,4) == String("help"))
  {
      if(cmd->charAt(4) != ';')
      {
        Serial.println("COMMAND NOT ACCEPTED");
        return;
      }
      this->dropinPrintHelp();
  }
  
/****************** SET run current ***************************
  *                                                            *
  *                                                            *
  **************************************************************/
  else if(cmd->substring(0,11) == String("runCurrent="))
  {
    for(i = 11;;i++)
    {
      if(cmd->charAt(i) >= '0' && cmd->charAt(i) <= '9')
      {
        value.concat(cmd->charAt(i));
      }
      else if(cmd->charAt(i) == '.')
      {
        value.concat(cmd->charAt(i));
        i++;
        break;
      }
      else if(cmd->charAt(i) == ';')
      {
        break;
      }
      else
      {
        Serial.println("COMMAND NOT ACCEPTED");
        return;
      }
    }
    
    for(;;i++)
    {
      if(cmd->charAt(i) >= '0' && cmd->charAt(i) <= '9')
      {
        value.concat(cmd->charAt(i));
      }
      else if(cmd->charAt(i) == ';')
      {
      	if(value.toFloat() >= 0.0 && value.toFloat() <= 100.0)
      	{
      		i = (uint8_t)value.toFloat();
    		break;	
      	}
      	else
      	{
      		Serial.println("COMMAND NOT ACCEPTED");
        	return;
      	}
      }
      else
      {
        Serial.println("COMMAND NOT ACCEPTED");
        return;
      }
    }

    Serial.print("COMMAND ACCEPTED. runCurrent = ");
    Serial.print(i);
    Serial.println(F(" %"));
    this->dropinSettings.runCurrent = i;
    this->saveDropinSettings();
    this->driver.setRunCurrent(i);
  }

  /****************** SET run current ***************************
  *                                                            *
  *                                                            *
  **************************************************************/
  else if(cmd->substring(0,12) == String("holdCurrent="))
  {
    for(i = 12;;i++)
    {
      if(cmd->charAt(i) >= '0' && cmd->charAt(i) <= '9')
      {
        value.concat(cmd->charAt(i));
      }
      else if(cmd->charAt(i) == '.')
      {
        value.concat(cmd->charAt(i));
        i++;
        break;
      }
      else if(cmd->charAt(i) == ';')
      {
        break;
      }
      else
      {
        Serial.println(F("COMMAND NOT ACCEPTED"));
        return;
      }
    }
    
    for(;;i++)
    {
      if(cmd->charAt(i) >= '0' && cmd->charAt(i) <= '9')
      {
        value.concat(cmd->charAt(i));
      }
      else if(cmd->charAt(i) == ';')
      {
      	if(value.toFloat() >= 0.0 && value.toFloat() <= 100.0)
      	{
      		i = (uint8_t)value.toFloat();
    		break;	
      	}
      	else
      	{
      		Serial.println(F("COMMAND NOT ACCEPTED"));
        	return;
      	}
      }
      else
      {
        Serial.println(F("COMMAND NOT ACCEPTED"));
        return;
      }
    }

    Serial.print(F("COMMAND ACCEPTED. holdCurrent = "));
    Serial.print(i);
    Serial.println(F(" %"));
    this->dropinSettings.holdCurrent = i;
    this->saveDropinSettings();
    this->driver.setHoldCurrent(i);
  }

  /****************** DEFAULT (Reject!) ************************
  *                                                            *
  *                                                            *
  **************************************************************/
  else
  {
    Serial.println(F("COMMAND NOT ACCEPTED"));
    return;
  }
  
}

void uStepper8b::dropinCli()
{
	static String stringInput;
	static uint32_t t = millis();

	while(1)
	{
		while(!Serial.available())
		{
			delay(1);
			if((millis() - t) >= 500)
			{
				stringInput.remove(0);
				t = millis();
			}
		}
		t = millis();
		stringInput += (char)Serial.read();
		if(stringInput.lastIndexOf(';') > -1)
		{
		  this->parseCommand(&stringInput);
		  stringInput.remove(0);
		}
	}
}

void uStepper8b::dropinPrintHelp()
{
	Serial.println(F("uStepper S-lite Dropin !"));
	Serial.println(F(""));
	Serial.println(F("Usage:"));
	Serial.println(F("Show this command list: 'help;'"));
	Serial.println(F("Get PID Parameters: 'parameters;'"));
	Serial.println(F("Set Proportional constant: 'P=10.002;'"));
	Serial.println(F("Set Integral constant: 'I=10.002;'"));
	Serial.println(F("Set Differential constant: 'D=10.002;'"));
	Serial.println(F("Invert Direction: 'invert;'"));
	Serial.println(F("Get Current PID Error: 'error;'"));
	Serial.println(F("Get Run/Hold Current Settings: 'current;'"));
	Serial.println(F("Set Run Current (percent): 'runCurrent=50.0;'"));
	Serial.println(F("Set Hold Current (percent): 'holdCurrent=50.0;'"));
	Serial.println(F(""));
	Serial.println(F(""));
}

bool uStepper8b::loadDropinSettings(void)
{
	dropinCliSettings_t tempSettings;

	EEPROM.get(0,tempSettings);

	if(this->dropinSettingsCalcChecksum(&tempSettings) != tempSettings.checksum)
	{
		return 0;
	}

	this->dropinSettings = tempSettings;
	this->setProportional(this->dropinSettings.P.f);
	this->setIntegral(this->dropinSettings.I.f);
	this->setDifferential(this->dropinSettings.D.f);
	this->invertDropinDir((bool)this->dropinSettings.invert);
	this->setCurrent(this->dropinSettings.runCurrent,this->dropinSettings.holdCurrent);	
	return 1;
}

void uStepper8b::saveDropinSettings(void)
{
	this->dropinSettings.checksum = this->dropinSettingsCalcChecksum(&this->dropinSettings);

	EEPROM.put(0,this->dropinSettings);
}

uint8_t uStepper8b::dropinSettingsCalcChecksum(dropinCliSettings_t *settings)
{
	uint8_t i;
	uint8_t checksum = 0xAA;
	uint8_t *p = (uint8_t*)settings;

	for(i=0; i < 15; i++)
	{		
		checksum ^= *p++;
	}

	return checksum;
}
