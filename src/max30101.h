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
 *   @file    max30101.h
 *   @brief   MAX30101 Pulse-Oximeter & Heart-Rate Sensor — Public Interface
 *   @details Exposes register-level I2C read/write helpers and high-level
 *            initialisation / FIFO read functions for the MAX30101 operating
 *            in multi-LED (Green + Red + IR) mode via LPI2C instance 1.
 ==================================================================================================*/

#ifndef MAX30101_H
#define MAX30101_H

/*==================================================================================================
 *                                         INCLUDES
 *==================================================================================================*/
#include <stdint.h>
#include <stdbool.h>
#include "Lpi2c_Ip.h"

/*==================================================================================================
 *                                         DEFINES
 *==================================================================================================*/

/** @brief LPI2C peripheral instance connected to the MAX30101 */
#define MAX30101_I2C_INSTANCE   1U

/** @brief 7-bit I2C address of the MAX30101 */
#define MAX30101_ADDR           0x57U

/** @brief Blocking I2C transfer timeout in microseconds */
#define I2C_TIMEOUT             10000U

/* --------------------------------------------------------------------------
 * MAX30101 Register Map
 * -------------------------------------------------------------------------- */
#define MAX30101_REG_INT_STATUS_1   0x00U   /*!< Interrupt Status 1          */
#define MAX30101_REG_INT_STATUS_2   0x01U   /*!< Interrupt Status 2          */
#define MAX30101_REG_FIFO_WR_PTR    0x04U   /*!< FIFO Write Pointer          */
#define MAX30101_REG_OVF_COUNTER    0x05U   /*!< FIFO Overflow Counter       */
#define MAX30101_REG_FIFO_RD_PTR    0x06U   /*!< FIFO Read Pointer           */
#define MAX30101_REG_FIFO_DATA      0x07U   /*!< FIFO Data Output            */
#define MAX30101_REG_FIFO_CFG       0x08U   /*!< FIFO Configuration          */
#define MAX30101_REG_MODE_CFG       0x09U   /*!< Mode Configuration          */
#define MAX30101_REG_SPO2_CFG       0x0AU   /*!< SpO2 Configuration          */

/* --------------------------------------------------------------------------
 * LED Pulse Amplitude Registers
 * -------------------------------------------------------------------------- */
#define MAX30101_REG_LED1_PA        0x0CU   /*!< LED1 (Red)     pulse amplitude  */
#define MAX30101_REG_LED2_PA        0x0DU   /*!< LED2 (IR)      pulse amplitude  */
#define MAX30101_REG_LED3_PA        0x0EU   /*!< LED3 (Green 1) pulse amplitude  */
#define MAX30101_REG_LED4_PA        0x0FU   /*!< LED4 (Green 2) pulse amplitude  */

/* --------------------------------------------------------------------------
 * Multi-LED Mode Slot Control Registers
 * -------------------------------------------------------------------------- */
#define MAX30101_REG_MULTI_LED1     0x11U   /*!< Multi-LED slot 1 & 2 assignment */
#define MAX30101_REG_MULTI_LED2     0x12U   /*!< Multi-LED slot 3 & 4 assignment */

/*==================================================================================================
 *                                  FUNCTION PROTOTYPES
 *==================================================================================================*/

/**
 * @brief   Initialise the MAX30101 sensor for multi-LED acquisition.
 * @details Performs a software reset, waits for completion, then configures:
 *            - FIFO: 32-sample average disabled, FIFO rollover enabled
 *            - Mode: Multi-LED (Green + Red + IR)
 *            - SpO2: 18-bit ADC resolution, 400 samples/s
 *            - LED pulse amplitudes for Red, IR, and two Green channels
 *            - Slot assignments (Green ch1/ch2 in slot 1, Red in slot 2)
 *          Clears the FIFO before returning.
 *
 * @return  true on success, false if any I2C transaction fails.
 */
bool MAX30101_Init(void);

/**
 * @brief   Write a single byte to a MAX30101 register over LPI2C.
 *
 * @param[in] reg    Target register address (8-bit).
 * @param[in] value  Byte value to write.
 * @return  true if the LPI2C transfer completed successfully, false otherwise.
 */
bool MAX30101_WriteReg(uint8_t reg, uint8_t value);

/**
 * @brief   Read a single byte from a MAX30101 register over LPI2C.
 * @details Performs a write of the register address followed by a repeated-
 *          start read of one byte (standard I2C register-read sequence).
 *
 * @param[in]  reg    Source register address (8-bit).
 * @param[out] value  Pointer to the variable that receives the read byte.
 * @return  true if both I2C transactions succeeded, false otherwise.
 */
bool MAX30101_ReadReg(uint8_t reg, uint8_t *value);

/**
 * @brief   Reset the MAX30101 FIFO pointers and overflow counter to zero.
 * @details Writes 0x00 to FIFO_WR_PTR, OVF_COUNTER, and FIFO_RD_PTR in
 *          sequence. Should be called after mode configuration to discard
 *          any samples collected during the reset / configuration window.
 */
void MAX30101_ClearFIFO(void);

/**
 * @brief   Read one 9-byte multi-LED FIFO sample (Green + Red + IR).
 * @details Each channel occupies 3 bytes in the FIFO; the 18-bit ADC result
 *          is packed into the two MSBs of those 3 bytes (bits [17:0] after
 *          masking with 0x03FFFF).
 *          Byte layout: [G2][G1][G0][R2][R1][R0][IR2][IR1][IR0]
 *
 * @param[out] green  18-bit green-LED ADC value (0..262143).
 * @param[out] red    18-bit red-LED ADC value   (0..262143).
 * @param[out] ir     18-bit IR-LED ADC value    (0..262143).
 * @return  true on success, false if either I2C transfer fails.
 */
bool MAX30101_ReadMultiLED(uint32_t *green, uint32_t *red, uint32_t *ir);

#endif /* MAX30101_H */
