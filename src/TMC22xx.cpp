/********************************************************************************************
 * File:        /TMC22xx.cpp
 * Project:     uStepper 8b (compatible with uStepper S-lite)
 * Description: Part of the uStepper 8b library. TMC22xx (TMC2208/TMC2209) compatible.
 * Author:      Thomas Olsen
 * Copyright:   (C) 2020-2026 uStepper ApS
 * License:     Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
 * Warranty:    Provided "AS IS" without warranty of any kind. Use at your own risk.
 * Website:     https://www.ustepper.com
 * Contact:     administration@ustepper.com
 ********************************************************************************************/
/** @file TMC22xx.cpp
 * @brief      Function prototypes and definitions for the TMC22xx
 *             library
 *
 *             This file contains the implementations of the classes defined in
 *             TMC22xx.h
 *
 * @author     Thomas Olsen (thomas@ustepper.com)
 */

#include "TMC22xx.h"

extern "C" {
void tmc_uart_send_byte(uint8_t value);
int16_t tmc_uart_read_byte(void);
}

static int8_t mresFromMicrosteps(uint16_t microstepsPerFullStep)
{
	switch(microstepsPerFullStep)
	{
		case 256: return 0;
		case 128: return 1;
		case 64:  return 2;
		case 32:  return 3;
		case 16:  return 4;
		case 8:   return 5;
		case 4:   return 6;
		case 2:   return 7;
		case 1:   return 8;
		default:  return -1;
	}
}

uint8_t Tmc22xx::calcCRC(uint8_t datagram[], uint8_t len) {
	uint8_t crc = 0;
	for (uint8_t i = 0; i < len; i++) {
		uint8_t currentByte = datagram[i];
		for (uint8_t j = 0; j < 8; j++) {
			if ((crc >> 7) ^ (currentByte & 0x01)) {
				crc = (crc << 1) ^ 0x07;
			} else {
				crc = (crc << 1);
			}
			crc &= 0xff;
			currentByte = currentByte >> 1;
		} 
	}
	return crc;
}

void Tmc22xx::writeRegister(uint8_t address, int32_t value)
{
	uint8_t writeData[8];
	uint8_t sreg = SREG;
	cli();
	writeData[0] = 0x05;                         // Sync byte
	#if defined(ARDUINO_AVR_USTEPPER_S_LITE)
	writeData[1] = 0x00;    					// Slave address
	#elif defined(ARDUINO_AVR_USTEPPER_8_B)
	writeData[1] = 0x03;    					// Slave address
	#else
	#error "Unsupported uStepper board"
	#endif
	                     
	writeData[2] = address | TMC22xx_WRITE_BIT;  // Register address with write bit set
	writeData[3] = value >> 24;                  // Register Data
	writeData[4] = value >> 16;                  // Register Data
	writeData[5] = value >> 8;                   // Register Data
	writeData[6] = value & 0xFF;                 // Register Data
	writeData[7] = calcCRC(writeData, 7);     // Cyclic redundancy check

	for(uint32_t i = 0; i < ARRAY_SIZE(writeData); i++)
	{
		this->uartSendByte(writeData[i]);	
	}
	SREG = sreg;
}

bool Tmc22xx::readRegister(uint8_t address, int32_t *value)
{
	uint8_t readData[8], dataRequest[4];
	uint8_t sreg = SREG;

	cli();
	// Clear write bit
	address &= ~TMC22xx_WRITE_BIT;

	dataRequest[0] = 0x05;                  // Sync byte
	#if defined(ARDUINO_AVR_USTEPPER_S_LITE)
	dataRequest[1] = 0x00;    					// Slave address
	#elif defined(ARDUINO_AVR_USTEPPER_8_B)
	dataRequest[1] = 0x03;    					// Slave address
	#else
	#error "Unsupported uStepper board"
	#endif
	dataRequest[2] = address;               // Register address
	dataRequest[3] = calcCRC(dataRequest, 3);     // Cyclic redundancy check

	for(uint32_t i = 0; i < ARRAY_SIZE(dataRequest); i++)
	{
		this->uartSendByte(dataRequest[i]);
	}

	bool ok = true;
	for(uint32_t i = 0; i < ARRAY_SIZE(readData); i++)
	{
		int16_t b = tmc_uart_read_byte();
		if(b < 0)
		{
			ok = false;
			break;
		}
		readData[i] = (uint8_t)b;
	}

	SREG = sreg;

	if(!ok)
	{
		return false;
	}

	// Check sync, master address, register address and CRC
	if(readData[0] != 0x05 || readData[1] != 0xFF || readData[2] != address ||
	   readData[7] != calcCRC(readData, 7))
	{
		return false;
	}

	*value = ((int32_t)readData[3] << 24) | ((int32_t)readData[4] << 16) |
			 ((int32_t)readData[5] << 8) | (int32_t)readData[6];
	return true;
}

Tmc22xx::Tmc22xx(void)
{
	this->gconf = R00 | TMC22xx_PDN_DISABLE_MASK | TMC22xx_INDEX_STEP_MASK;
	this->chopconf = R6C;
	this->tpwmthrs = 5000;
	this->microsteps = 0;
}

void Tmc22xx::setup(void)
{
	DDRD |= (1 << 4);			//Set Enable as output
	DDRD |= (1 << 7);			//Set Step pin as output
	DDRB |= (1 << 2);			//Set Dir pin as Output

	this->disableDriver();
	this->uartInit();
	this->gconf = R00 | TMC22xx_PDN_DISABLE_MASK | TMC22xx_INDEX_STEP_MASK;
	this->chopconf = R6C;
	this->tpwmthrs = 5000;
	this->microsteps = 0;
	this->writeRegister(TMC22xx_GCONF, (int32_t)this->gconf);
	this->writeRegister(TMC22xx_CHOPCONF, (int32_t)this->chopconf);
	this->writeRegister(TMC22xx_TPWMTHRS, (int32_t)this->tpwmthrs);
	this->setCurrent(60,30);
	this->setVelocity(0);
}

bool Tmc22xx::setMicrostepping(uint16_t microstepsPerFullStep)
{
	int8_t mres = mresFromMicrosteps(microstepsPerFullStep);
	if(mres < 0)
	{
		return false;
	}

	uint32_t oldGconf = this->gconf;
	uint32_t oldChopconf = this->chopconf;

	this->gconf |= TMC22xx_MSTEP_REG_SELECT_MASK;
	this->chopconf &= ~TMC22xx_MRES_MASK;
	this->chopconf |= ((uint32_t)mres << TMC22xx_MRES_SHIFT);
	this->writeRegister(TMC22xx_GCONF, (int32_t)this->gconf);
	this->writeRegister(TMC22xx_CHOPCONF, (int32_t)this->chopconf);

	int32_t readGconf = 0;
	int32_t readChopconf = 0;
	const uint32_t gconfMask = TMC22xx_MSTEP_REG_SELECT_MASK |
							   TMC22xx_SHAFT_MASK |
							   TMC22xx_EN_SPREADCYCLE_MASK;
	const uint32_t chopMask = TMC22xx_MRES_MASK | TMC22xx_INTPOL_MASK;
	bool ok = this->readRegister(TMC22xx_GCONF, &readGconf) &&
			  this->readRegister(TMC22xx_CHOPCONF, &readChopconf) &&
			  (((uint32_t)readGconf & gconfMask) == (this->gconf & gconfMask)) &&
			  (((uint32_t)readChopconf & chopMask) == (this->chopconf & chopMask));
	if(!ok)
	{
		this->gconf = oldGconf;
		this->chopconf = oldChopconf;
		this->writeRegister(TMC22xx_GCONF, (int32_t)oldGconf);
		this->writeRegister(TMC22xx_CHOPCONF, (int32_t)oldChopconf);
		return false;
	}

	this->microsteps = microstepsPerFullStep;
	return true;
}

bool Tmc22xx::configureTorqueMode(uint16_t microstepsPerFullStep)
{
	int8_t mres = mresFromMicrosteps(microstepsPerFullStep);
	if(mres < 0)
	{
		return false;
	}

	uint32_t oldGconf = this->gconf;
	uint32_t oldChopconf = this->chopconf;
	uint32_t oldTpwmthrs = this->tpwmthrs;
	uint16_t oldMicrosteps = this->microsteps;

	// SpreadCycle at all speeds and no 256-microstep interpolation, so the
	// current vector is always at the commanded step position. Preserve the
	// direction and other configuration bits.
	this->gconf |= TMC22xx_EN_SPREADCYCLE_MASK | TMC22xx_MSTEP_REG_SELECT_MASK;
	this->chopconf &= ~(TMC22xx_INTPOL_MASK | TMC22xx_MRES_MASK);
	this->chopconf |= ((uint32_t)mres << TMC22xx_MRES_SHIFT);
	this->tpwmthrs = 0;
	this->writeRegister(TMC22xx_GCONF, (int32_t)this->gconf);
	this->writeRegister(TMC22xx_CHOPCONF, (int32_t)this->chopconf);
	this->writeRegister(TMC22xx_TPWMTHRS, (int32_t)this->tpwmthrs);

	int32_t readGconf = 0;
	int32_t readChopconf = 0;
	int32_t readTpwmthrs = 0;
	bool ok = this->readRegister(TMC22xx_GCONF, &readGconf) &&
			  this->readRegister(TMC22xx_CHOPCONF, &readChopconf) &&
			  this->readRegister(TMC22xx_TPWMTHRS, &readTpwmthrs) &&
			  ((((uint32_t)readGconf & TMC22xx_EN_SPREADCYCLE_MASK) != 0)) &&
			  ((((uint32_t)readGconf & TMC22xx_MSTEP_REG_SELECT_MASK) != 0)) &&
			  ((((uint32_t)readChopconf & TMC22xx_INTPOL_MASK) == 0)) &&
			  (((uint32_t)readChopconf & TMC22xx_MRES_MASK) ==
			   ((uint32_t)mres << TMC22xx_MRES_SHIFT)) &&
			  ((uint32_t)readTpwmthrs == 0);
	if(!ok)
	{
		this->gconf = oldGconf;
		this->chopconf = oldChopconf;
		this->tpwmthrs = oldTpwmthrs;
		this->microsteps = oldMicrosteps;
		this->writeRegister(TMC22xx_GCONF, (int32_t)oldGconf);
		this->writeRegister(TMC22xx_CHOPCONF, (int32_t)oldChopconf);
		this->writeRegister(TMC22xx_TPWMTHRS, (int32_t)oldTpwmthrs);
		return false;
	}

	this->microsteps = microstepsPerFullStep;
	return true;
}

bool Tmc22xx::invertDirection(bool normal)
{
	uint32_t oldGconf = this->gconf;
	if(normal == NORMALDIRECTION)
	{
		this->gconf &= ~TMC22xx_SHAFT_MASK;
	}
	else
	{
		this->gconf |= TMC22xx_SHAFT_MASK;
	}
	this->writeRegister(TMC22xx_GCONF, (int32_t)this->gconf);

	int32_t readGconf = 0;
	if(!this->readRegister(TMC22xx_GCONF, &readGconf) ||
	   (((uint32_t)readGconf & TMC22xx_SHAFT_MASK) != (this->gconf & TMC22xx_SHAFT_MASK)))
	{
		this->gconf = oldGconf;
		this->writeRegister(TMC22xx_GCONF, (int32_t)oldGconf);
		return false;
	}
	return true;
}

void Tmc22xx::enableDriver(void)
{
	PORTD &= ~(1 << 4);				//Enable motor driver
}

void Tmc22xx::disableDriver(void)
{
	PORTD |= (1 << 4);				//Disable motor driver
}

void Tmc22xx::uartInit(void)
{
	UARTRXDDR &= ~(1 << UARTRXPIN);		//Set RX pin as input
	UARTTXDDR |= (1 << UARTTXPIN);		//Set TX pin as Output

	UARTRXPORT |= (1 << UARTRXPIN);		//Set RX pin pullup enable
	UARTTXPORT |= (1 << UARTTXPIN);		//Set TX pin high
}

void Tmc22xx::uartSendByte(uint8_t value)
{
	tmc_uart_send_byte(value);
}

bool Tmc22xx::uartReceivePacket(uint8_t *packet, uint8_t size)
{
	for(uint8_t i = 0; i < size; i++)
	{
		int16_t b = tmc_uart_read_byte();
		if(b < 0)
		{
			return false;
		}
		packet[i] = (uint8_t)b;
	}
	return true;
}

void Tmc22xx::setCurrent(uint8_t runPercent, uint8_t holdPercent)
{
	// Keep the bit-banged UART transaction as short as possible: update both
	// fields in one register write.
	uint8_t run = (uint8_t)((float)runPercent * 0.31f);
	uint8_t hold = (uint8_t)((float)holdPercent * 0.31f);
	this->runCurrent = run > 31 ? 31 : run;
	this->holdCurrent = hold > 31 ? 31 : hold;

	int32_t registerSetting = 0;
	registerSetting |= (((int32_t)(this->holdCurrent & 0x1F)) << TMC22xx_IHOLD_SHIFT);
	registerSetting |= (((int32_t)(this->runCurrent & 0x1F)) << TMC22xx_IRUN_SHIFT);
	this->writeRegister(TMC22xx_IHOLD_IRUN, registerSetting);
}

void Tmc22xx::setRunCurrent(uint8_t runPercent)
{
	int32_t registerSetting = 0;

	uint8_t temp = (uint8_t)((float)runPercent * 0.31f) ;
	this->runCurrent = temp > 31 ? 31 : temp ;

	registerSetting |= (((int32_t)(this->holdCurrent & 0x1F)) << TMC22xx_IHOLD_SHIFT );
	registerSetting |= (((int32_t)(this->runCurrent & 0x1F)) << TMC22xx_IRUN_SHIFT );

	this->writeRegister(TMC22xx_IHOLD_IRUN, registerSetting);
}

void Tmc22xx::setHoldCurrent(uint8_t holdPercent)
{
	int32_t registerSetting = 0;

 	uint8_t temp = (uint8_t)((float)holdPercent * 0.31f) ;
 	this->holdCurrent = temp > 31 ? 31 : temp ;

 	registerSetting |= (((int32_t)(this->holdCurrent & 0x1F)) << TMC22xx_IHOLD_SHIFT );
 	registerSetting |= (((int32_t)(this->runCurrent & 0x1F)) << TMC22xx_IRUN_SHIFT );

 	this->writeRegister(TMC22xx_IHOLD_IRUN, registerSetting);
}

void Tmc22xx::setVelocity(float RPM)
{
	float dummy;

	dummy = (float)RPM;
	dummy *= 55.925333333;		//0.016666666666*3200*1.0486 = 55.925333333

	RPM = (int32_t)(dummy + 0.5);

	this->writeRegister(TMC22xx_VACTUAL, RPM);
}

float Tmc22xx::getRunCurrent(void)
{
	return ((float)this->runCurrent)/0.31;
}

float Tmc22xx::getHoldCurrent(void)
{
	return ((float)this->holdCurrent)/0.31;
}