/*==================================================================================================
 * Project : RTD AUTOSAR 4.9
 * Platform : CORTEXM
 * Peripheral : S32K3XX
 * Dependencies : none
 *
 * Autosar Version : 4.9.0
 * Autosar Revision : ASR_REL_4_9_REV_0000
 * Autosar Conf.Variant :
 * SW Version : 7.0.0
 * Build Version : S32K3_RTD_7_0_0_QLP03_D2512_ASR_REL_4_9_REV_0000_20251210
 *
 * Copyright 2020 - 2026 NXP
 *
 *   NXP Proprietary. This software is owned or controlled by NXP and may only be
 *   used strictly in accordance with the applicable license terms. By expressly
 *   accepting such terms or by downloading, installing, activating and/or otherwise
 *   using the software, you are agreeing that you have read, and that you agree to
 *   comply with and are bound by, such license terms. If you do not agree to be
 *   bound by the applicable license terms, then you may not retain, install,
 *   activate or otherwise use the software.
 ==================================================================================================*/

/*==================================================================================================
 *   @file    max30101.c
 *   @brief   MAX30101 Pulse-Oximeter & Heart-Rate Sensor Driver
 *   @details Implements low-level register access (single-byte read/write) and
 *            higher-level functions for sensor initialisation, FIFO management,
 *            and multi-LED sample retrieval via the S32K344 LPI2C peripheral.
 ==================================================================================================*/

/*==================================================================================================
 *                                         INCLUDES
 *==================================================================================================*/
#include "max30101.h"

/*==================================================================================================
 *                                  FUNCTION DEFINITIONS
 *==================================================================================================*/

/**
 * @brief   Write a single byte to a MAX30101 register over LPI2C.
 * @details Packs the register address and data byte into a 2-byte transmit
 *          buffer and issues a blocking LPI2C master send. The transfer uses
 *          a STOP condition after the data byte (sendStop = TRUE).
 *
 * @param[in] reg    Target register address (8-bit).
 * @param[in] value  Byte value to write into the register.
 * @return  true if the LPI2C transfer status is LPI2C_IP_SUCCESS_STATUS,
 *          false on any bus or timeout error.
 */
bool MAX30101_WriteReg(uint8_t reg, uint8_t value) {
	/* Pack register address followed by data into a 2-byte frame */
	uint8_t txBuffer[2] = { reg, value };
	Lpi2c_Ip_StatusType status;

	/* Address the MAX30101 in write mode */
	Lpi2c_Ip_MasterSetSlaveAddr(MAX30101_I2C_INSTANCE, MAX30101_ADDR, FALSE);

	/* Send register address + data byte; issue STOP when done */
	status = Lpi2c_Ip_MasterSendDataBlocking(MAX30101_I2C_INSTANCE, txBuffer, 2,
			TRUE, I2C_TIMEOUT);

	return (status == LPI2C_IP_SUCCESS_STATUS);
}

/**
 * @brief   Read a single byte from a MAX30101 register over LPI2C.
 * @details Uses the standard I2C register-read sequence:
 *            1. Write the register address (with STOP to release the bus).
 *            2. Issue a new START and read one byte from the device.
 *
 * @param[in]  reg    Source register address (8-bit).
 * @param[out] value  Pointer to the variable that receives the read byte.
 * @return  true if both I2C transactions succeed, false on any error.
 */
bool MAX30101_ReadReg(uint8_t reg, uint8_t *value) {
	Lpi2c_Ip_StatusType status;

	/* Step 1: Write register pointer (address phase) */
	Lpi2c_Ip_MasterSetSlaveAddr(MAX30101_I2C_INSTANCE, MAX30101_ADDR, FALSE);
	status = Lpi2c_Ip_MasterSendDataBlocking(MAX30101_I2C_INSTANCE, &reg, 1,
			TRUE, I2C_TIMEOUT);
	if (status != LPI2C_IP_SUCCESS_STATUS)
		return false;

	/* Step 2: Read one byte from the selected register */
	status = Lpi2c_Ip_MasterReceiveDataBlocking(MAX30101_I2C_INSTANCE, value, 1,
			TRUE, I2C_TIMEOUT);
	return (status == LPI2C_IP_SUCCESS_STATUS);
}

/**
 * @brief   Reset the MAX30101 FIFO by zeroing all three FIFO pointer registers.
 * @details Writing 0x00 to FIFO_WR_PTR, OVF_COUNTER, and FIFO_RD_PTR
 *          causes the sensor to discard all unread samples and restart
 *          accumulation from the beginning of the circular FIFO buffer.
 *          Must be called after mode configuration to discard any samples
 *          acquired during the reset/configuration window.
 */
void MAX30101_ClearFIFO(void) {
	MAX30101_WriteReg(MAX30101_REG_FIFO_WR_PTR, 0x00); /* Reset write pointer  */
	MAX30101_WriteReg(MAX30101_REG_OVF_COUNTER, 0x00); /* Clear overflow count */
	MAX30101_WriteReg(MAX30101_REG_FIFO_RD_PTR, 0x00); /* Reset read pointer   */
}

/**
 * @brief   Initialise the MAX30101 for multi-LED (Green + Red + IR) operation.
 * @details Configuration sequence:
 *            1. Software reset (MODE_CFG bit 6) — blocks until reset completes.
 *            2. FIFO_CFG  = 0x1F → SMP_AVE=1 (no averaging), FIFO_ROLLOVER_EN=1,
 *                                   FIFO_A_FULL=15.
 *            3. MODE_CFG  = 0x07 → Multi-LED mode (all three LED channels active).
 *            4. SPO2_CFG  = 0x27 → ADC range 4096 nA, 400 sps, 18-bit resolution.
 *            5. LED1 (Red)     pulse amplitude = 0x3F (~12.6 mA).
 *            6. LED2 (IR)      pulse amplitude = 0x3F (~12.6 mA).
 *            7. LED3 (Green 1) pulse amplitude = 0x7F (~25.0 mA).
 *            8. LED4 (Green 2) pulse amplitude = 0x7F (~25.0 mA).
 *            9. MULTI_LED1 = 0x13 → Slot 1 = Green ch1 (3), Slot 2 = Green ch2 (1)
 *               MULTI_LED2 = 0x02 → Slot 3 = Red (2), Slot 4 = disabled.
 *           10. FIFO cleared to discard samples captured during configuration.
 *
 * @return  true on success, false if any I2C transaction fails (including
 *          the reset-complete poll).
 */
bool MAX30101_Init(void) {
	/* Issue software reset; bit 6 of MODE_CFG self-clears when complete */
	if (!MAX30101_WriteReg(MAX30101_REG_MODE_CFG, 0x40))
		return false;

	/* Poll until the reset-complete bit clears */
	uint8_t mode = 0x40;
	while (mode & 0x40) {
		if (!MAX30101_ReadReg(MAX30101_REG_MODE_CFG, &mode))
			return false;
	}

	/* Configure FIFO: no sample averaging, rollover enabled, almost-full = 15 */
	MAX30101_WriteReg(MAX30101_REG_FIFO_CFG, 0x1F);

	/* Select multi-LED mode (Green + Red + IR all active) */
	MAX30101_WriteReg(MAX30101_REG_MODE_CFG, 0x07);

	/* SpO2: ADC full-scale 4096 nA, 400 samples/s, 18-bit pulse width */
	MAX30101_WriteReg(MAX30101_REG_SPO2_CFG, 0x27);

	/* Set LED drive currents */
	MAX30101_WriteReg(MAX30101_REG_LED1_PA, 0x3F); /* Red      ~12.6 mA */
	MAX30101_WriteReg(MAX30101_REG_LED2_PA, 0x3F); /* IR       ~12.6 mA */
	MAX30101_WriteReg(MAX30101_REG_LED3_PA, 0x7F); /* Green 1  ~25.0 mA */
	MAX30101_WriteReg(MAX30101_REG_LED4_PA, 0x7F); /* Green 2  ~25.0 mA */

	/* Assign LEDs to FIFO slots: slot1=Green, slot2=Red */
	MAX30101_WriteReg(MAX30101_REG_MULTI_LED1, 0x13);
	MAX30101_WriteReg(MAX30101_REG_MULTI_LED2, 0x02);

	/* Flush any samples captured during configuration */
	MAX30101_ClearFIFO();

	return true;
}

/**
 * @brief   Read one 9-byte multi-LED sample from the MAX30101 FIFO.
 * @details Performs a write of the FIFO_DATA register address followed by a
 *          9-byte sequential read. The device auto-increments within the FIFO
 *          payload. Each channel is encoded as 3 bytes (MSB first); the
 *          18-bit ADC result occupies bits [17:0] after masking.
 *
 *          FIFO byte order: [G_MSB][G_MID][G_LSB][R_MSB][R_MID][R_LSB]
 *                           [IR_MSB][IR_MID][IR_LSB]
 *
 * @param[out] green  18-bit green-LED ADC sample (0..262143).
 * @param[out] red    18-bit red-LED   ADC sample (0..262143).
 * @param[out] ir     18-bit IR-LED    ADC sample (0..262143).
 * @return  true on success, false if the address write or data read fails.
 */
bool MAX30101_ReadMultiLED(uint32_t *green, uint32_t *red, uint32_t *ir) {
	uint8_t rxBuffer[9];
	uint8_t regAddr = MAX30101_REG_FIFO_DATA;
	Lpi2c_Ip_StatusType status;

	/* Write FIFO_DATA register pointer */
	Lpi2c_Ip_MasterSetSlaveAddr(MAX30101_I2C_INSTANCE, MAX30101_ADDR, FALSE);
	status = Lpi2c_Ip_MasterSendDataBlocking(MAX30101_I2C_INSTANCE, &regAddr, 1,
			TRUE, I2C_TIMEOUT);
	if (status != LPI2C_IP_SUCCESS_STATUS)
		return false;

	/* Read 9 bytes covering one sample from all three LED channels */
	status = Lpi2c_Ip_MasterReceiveDataBlocking(MAX30101_I2C_INSTANCE, rxBuffer,
			9, TRUE, I2C_TIMEOUT);
	if (status == LPI2C_IP_SUCCESS_STATUS) {
		/* Reconstruct 18-bit values by shifting bytes and masking upper bits */
		*green = (((uint32_t) rxBuffer[0] << 16) | ((uint32_t) rxBuffer[1] << 8)
				| rxBuffer[2]) & 0x03FFFF;
		*red = (((uint32_t) rxBuffer[3] << 16) | ((uint32_t) rxBuffer[4] << 8)
				| rxBuffer[5]) & 0x03FFFF;
		*ir = (((uint32_t) rxBuffer[6] << 16) | ((uint32_t) rxBuffer[7] << 8)
				| rxBuffer[8]) & 0x03FFFF;
		return true;
	}
	return false;
}
