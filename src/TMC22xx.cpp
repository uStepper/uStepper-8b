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

}

void Tmc22xx::setup(void)
{
	int32_t registerSetting;

	DDRD |= (1 << 4);			//Set Enable as output
	DDRD |= (1 << 7);			//Set Step pin as output
	DDRB |= (1 << 2);			//Set Dir pin as Output

	this->disableDriver();
	this->uartInit();
	registerSetting = R00;
	registerSetting |= TMC22xx_PDN_DISABLE_MASK | TMC22xx_INDEX_STEP_MASK ;
	this->writeRegister(TMC22xx_GCONF, registerSetting);
	registerSetting = 5000;
	this->writeRegister(TMC22xx_TPWMTHRS, registerSetting);
	this->setCurrent(60,30);
	this->setVelocity(0);	
}

void Tmc22xx::configureTorqueMode(uint16_t microstepsPerFullStep)
{
	// CHOPCONF.MRES encoding: 0=256, 1=128, 2=64, 3=32, 4=16, 5=8, 6=4, 7=2, 8=full step
	uint8_t mres;
	if(microstepsPerFullStep >= 256) mres = 0;
	else if(microstepsPerFullStep >= 128) mres = 1;
	else if(microstepsPerFullStep >= 64) mres = 2;
	else if(microstepsPerFullStep >= 32) mres = 3;
	else if(microstepsPerFullStep >= 16) mres = 4;
	else if(microstepsPerFullStep >= 8) mres = 5;
	else if(microstepsPerFullStep >= 4) mres = 6;
	else if(microstepsPerFullStep >= 2) mres = 7;
	else mres = 8;

	int32_t gconf = R00 | TMC22xx_PDN_DISABLE_MASK | TMC22xx_INDEX_STEP_MASK |
					TMC22xx_EN_SPREADCYCLE_MASK | TMC22xx_MSTEP_REG_SELECT_MASK;
	this->writeRegister(TMC22xx_GCONF, gconf);

	// Explicit microstep resolution (independent of the MS pins) and no
	// 256-microstep interpolation, so the current vector is always at the
	// commanded step position.
	int32_t chopconf = (R6C & ~(TMC22xx_INTPOL_MASK | TMC22xx_MRES_MASK)) |
					   (((int32_t)mres) << TMC22xx_MRES_SHIFT);
	this->writeRegister(TMC22xx_CHOPCONF, chopconf);

	// SpreadCycle at all speeds; StealthChop is voltage PWM and is not
	// suitable for this load-angle loop.
	this->writeRegister(TMC22xx_TPWMTHRS, 0);
}

void Tmc22xx::invertDirection(bool normal)
{
	cli();
	int32_t registerSetting;
	registerSetting = R00;
	if(normal == NORMALDIRECTION)
	{
		registerSetting |= TMC22xx_PDN_DISABLE_MASK | TMC22xx_INDEX_STEP_MASK;
	}
	else
	{
		registerSetting |= TMC22xx_PDN_DISABLE_MASK | TMC22xx_INDEX_STEP_MASK | TMC22xx_SHAFT_MASK;
	}
	this->writeRegister(TMC22xx_GCONF, registerSetting);
	sei();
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