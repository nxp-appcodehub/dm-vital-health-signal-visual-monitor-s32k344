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
 *   @file    heartrate.h
 *   @brief   Heart-Rate & SpO2 Signal Processing — Public Interface
 *   @details Provides functions to initialise the processing pipeline, feed raw
 *            PPG samples from the MAX30101, detect heartbeats, and retrieve the
 *            current BPM, SpO2, and filtered waveform values.
 *
 *   @board   FRDM-A-S32K344
 *   @mcu     S32K344 (Cortex-M7)
 *==================================================================================================*/

#ifndef HEARTRATE_H
#define HEARTRATE_H

/*==================================================================================================
 *                                         INCLUDES
 *==================================================================================================*/
#include <stdint.h>
#include <stdbool.h>

/*==================================================================================================
 *                                         DEFINES
 *==================================================================================================*/

/** @brief Number of inter-beat intervals averaged for BPM smoothing */
#define HR_AVG_WINDOW       4

/** @brief Minimum plausible BPM (used to reject false peaks) */
#define HR_BPM_MIN          30

/** @brief Maximum plausible BPM (used to reject false peaks) */
#define HR_BPM_MAX          220

/*==================================================================================================
 *                                  FUNCTION PROTOTYPES
 *==================================================================================================*/

/**
 * @brief   Reset all internal filter states and accumulators.
 * @details Must be called before the first sample is processed and whenever
 *          the finger is removed/replaced so stale state does not corrupt
 *          the next measurement session.
 */
void HeartRate_Init(void);

/**
 * @brief   Feed one raw multi-LED sample into the processing pipeline.
 * @details Applies band-pass filtering to the green channel, performs
 *          adaptive-threshold beat detection, computes inter-beat intervals
 *          for BPM estimation, and calculates the red/IR AC-DC ratio for SpO2.
 *
 * @param[in] green           Raw green-LED ADC value (18-bit, 0..262143).
 * @param[in] red             Raw red-LED ADC value   (18-bit, 0..262143).
 * @param[in] ir              Raw infrared-LED ADC value (18-bit, 0..262143).
 * @param[in] finger_present  true if the finger-presence threshold is met.
 */
void HeartRate_Process(uint32_t green, uint32_t red, uint32_t ir,
bool finger_present);

/**
 * @brief   Query whether a new heartbeat was detected on the last call to
 *          HeartRate_Process().
 * @details Returns true for exactly one call after HeartRate_Process()
 *          identifies a new peak; subsequent calls return false until the
 *          next beat is detected.
 *
 * @return  true if a new beat occurred, false otherwise.
 */
bool HeartRate_IsBeatDetected(void);

/**
 * @brief   Get the most recent band-pass-filtered PPG value.
 * @details Used by the caller to render the scrolling waveform graph on the
 *          OLED. The value is centred around zero; positive excursions
 *          correspond to the systolic peak of each pulse.
 *
 * @return  Filtered green-channel signal (floating-point, centred at 0).
 */
float HeartRate_GetFilteredSignal(void);

/**
 * @brief   Get the current smoothed heart rate.
 * @details The value is derived from the median of the last BPM_HISTORY_SIZE
 *          inter-beat intervals, then low-pass filtered with an 85/15 weight.
 *
 * @return  Heart rate in beats per minute, or 0.0f if not yet valid.
 */
float HeartRate_GetBPM(void);

/**
 * @brief   Get the current estimated blood-oxygen saturation.
 * @details Computed from the AC/DC ratio (R) of red and IR channels using the
 *          empirical formula: SpO2 = 104 - 17*R, clamped to [85, 100] %.
 *
 * @return  SpO2 percentage (e.g. 97.0f), or 0.0f if not yet valid.
 */
float HeartRate_GetSpO2(void);

#endif /* HEARTRATE_H */
