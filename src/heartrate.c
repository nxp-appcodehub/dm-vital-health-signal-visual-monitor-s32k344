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
 *   @file    heartrate.c
 *   @brief   Heart-Rate & SpO2 DSP Processing Implementation
 *   @details Implements a complete PPG signal-processing pipeline:
 *              - DC component removal via single-pole IIR high-pass filter
 *              - Moving-average smoothing (configurable window MA_SIZE)
 *              - Adaptive-threshold peak detection with hysteresis
 *              - Median-filtered BPM estimation from inter-beat intervals
 *              - SpO2 estimation from AC/DC ratio of red and IR channels
 ==================================================================================================*/

/*==================================================================================================
 *                                         INCLUDES
 *==================================================================================================*/
#include "heartrate.h"

/*==================================================================================================
 *                                DEFINES
 *==================================================================================================*/

/** @brief IIR coefficient for DC estimator (higher = slower DC tracking) */
#define DC_ALPHA            0.95f

/** @brief Number of samples in the moving-average window */
#define MA_SIZE             16

/** @brief Per-sample decay factor applied to the adaptive peak reference */
#define PEAK_DECAY          0.98f

/** @brief Fraction of the adaptive peak used as the beat-detection threshold */
#define THRESHOLD_PCT       0.55f

/** @brief Minimum threshold floor to suppress noise when signal is weak */
#define NOISE_MIN           200.0f

/** @brief Minimum samples between two beats (~200 BPM upper bound at 100 Hz) */
#define MIN_SAMPLES_BPM     30

/** @brief Maximum samples between two beats (~40 BPM lower bound at 100 Hz) */
#define MAX_SAMPLES_BPM     150

/** @brief Number of recent BPM values kept for median filtering */
#define BPM_HISTORY_SIZE    10

/*==================================================================================================
 *                              GLOBAL VARIABLES
 *==================================================================================================*/

/* --- DC removal / band-pass filter state --- */
static float dc_estimator = 0.0f; /*!< Running DC estimate of the green channel    */
static float ma_buffer[MA_SIZE] = { 0 }; /*!< Circular buffer for moving-average filter   */
static int ma_idx = 0; /*!< Write index into ma_buffer                  */
static float ma_sum = 0.0f; /*!< Running sum of all MA buffer entries        */

/* --- Peak / beat detection state --- */
static float max_peak = 0.0f; /*!< Adaptive peak reference, decays each sample */
static bool beat_detected = false; /*!< Hysteresis flag — true while above threshold */
static uint32_t sample_count = 0; /*!< Total samples processed since last init     */
static uint32_t last_beat_sample = 0; /*!< sample_count value at the previous beat     */

/* --- BPM history / output --- */
static float bpm_history[BPM_HISTORY_SIZE] = { 0 }; /*!< Ring buffer of recent instant BPMs  */
static int bpm_history_idx = 0; /*!< Write index into bpm_history         */
static float current_bpm = 0.0f; /*!< Smoothed output BPM                  */
static float filtered_green_signal = 0.0f; /*!< Latest MA-filtered AC signal          */
static bool beat_flag = false; /*!< Single-shot flag cleared each call    */

/* --- SpO2 state --- */
static float dc_red_spo2 = 0.0f; /*!< IIR DC estimate of the red channel        */
static float dc_ir_spo2 = 0.0f; /*!< IIR DC estimate of the IR channel         */
static float max_ac_red = -99999.0f; /*!< Per-beat peak of red AC signal            */
static float min_ac_red = 99999.0f; /*!< Per-beat trough of red AC signal          */
static float max_ac_ir = -99999.0f; /*!< Per-beat peak of IR AC signal             */
static float min_ac_ir = 99999.0f; /*!< Per-beat trough of IR AC signal           */
static float current_spo2 = 0.0f; /*!< Smoothed SpO2 output (%)                  */
static float avg_ac_red_p2p = 0.0f; /*!< EWMA of peak-to-peak red AC amplitude     */
static float avg_ac_ir_p2p = 0.0f; /*!< EWMA of peak-to-peak IR AC amplitude      */
static int beat_counter = 0; /*!< Number of valid beats accumulated so far  */

/*==================================================================================================
 *                                  FUNCTION DEFINITIONS
 *==================================================================================================*/

/**
 * @brief   Reset all internal filter states and accumulators to their
 *          power-on defaults.
 * @details Called on startup and whenever the finger is removed so that
 *          stale filter memory does not contaminate the next session.
 *          Zeroes every static variable and ring buffer used by
 *          HeartRate_Process().
 */
void HeartRate_Init(void) {
	/* Reset DC estimators */
	dc_estimator = 0.0f;

	/* Reset adaptive peak detector */
	max_peak = 0.0f;
	beat_detected = false;

	/* Reset output values */
	current_bpm = 0.0f;
	current_spo2 = 0.0f;

	/* Reset sample counters */
	sample_count = 0;
	last_beat_sample = 0;

	/* Reset moving-average filter */
	ma_sum = 0.0f;
	filtered_green_signal = 0.0f;
	beat_flag = false;

	/* Reset SpO2 DC estimators and AC tracking */
	dc_red_spo2 = 0.0f;
	dc_ir_spo2 = 0.0f;
	max_ac_red = -99999.0f;
	min_ac_red = 99999.0f;
	max_ac_ir = -99999.0f;
	min_ac_ir = 99999.0f;

	/* Reset SpO2 accumulator */
	avg_ac_red_p2p = 0.0f;
	avg_ac_ir_p2p = 0.0f;
	beat_counter = 0;

	/* Clear ring buffers */
	for (int i = 0; i < MA_SIZE; i++)
		ma_buffer[i] = 0.0f;
	for (int i = 0; i < BPM_HISTORY_SIZE; i++)
		bpm_history[i] = 0.0f;
}

/**
 * @brief   Feed one raw multi-LED FIFO sample into the signal-processing
 *          pipeline and update BPM / SpO2 estimates.
 *
 * @details Processing steps performed on each call:
 *          1. Warm-up gate (first 200 samples) — seeds DC estimators only.
 *          2. SpO2 DC removal — IIR filter on red and IR raw values.
 *          3. SpO2 AC tracking — per-beat peak/trough accumulation.
 *          4. BPM DC removal — IIR high-pass filter on green channel.
 *          5. Moving-average smoothing — reduces high-frequency noise.
 *          6. Adaptive-threshold beat detection with hysteresis.
 *          7. On every detected beat:
 *             a. SpO2 calculation from AC/DC ratio (after ≥5 valid beats).
 *             b. BPM calculation from inter-beat interval (if in valid range).
 *             c. Median filter over BPM history; EWMA output smoothing.
 *
 * @param[in] raw_green       Raw 18-bit green-LED ADC reading.
 * @param[in] raw_red         Raw 18-bit red-LED ADC reading.
 * @param[in] raw_ir          Raw 18-bit IR-LED ADC reading.
 * @param[in] finger_present  true when the sensor detects adequate signal
 *                            strength (raw_green > 5000 in main.c).
 */
void HeartRate_Process(uint32_t raw_green, uint32_t raw_red, uint32_t raw_ir,
		bool finger_present) {
	/* Clear single-shot beat flag at the start of every call */
	beat_flag = false;

	/* If no finger is present, reset all state and return immediately */
	if (!finger_present) {
		HeartRate_Init();
		return;
	}

	sample_count++;

	/* -------------------------------------------------------------------
	 * WARM-UP & STABILISATION (first 200 samples)
	 * Seed the DC estimators without running the full pipeline so that
	 * the filters start from a meaningful initial condition.
	 * ------------------------------------------------------------------- */
	if (sample_count < 200) {
		/* Seed green DC estimator with a fast-tracking coefficient */
		dc_estimator = (dc_estimator * 0.9f) + ((float) raw_green * 0.1f);
		/* Seed SpO2 DC estimators with the raw value (no averaging yet) */
		dc_red_spo2 = (float) raw_red;
		dc_ir_spo2 = (float) raw_ir;
		return;
	}

	/* -------------------------------------------------------------------
	 * SPO2 DC REMOVAL
	 * Single-pole IIR low-pass filter isolates the DC component of each
	 * LED channel so the AC (pulsatile) component can be extracted.
	 * ------------------------------------------------------------------- */
	dc_red_spo2 = (dc_red_spo2 * 0.95f) + ((float) raw_red * 0.05f);
	dc_ir_spo2 = (dc_ir_spo2 * 0.95f) + ((float) raw_ir * 0.05f);

	/* Subtract DC to obtain the pulsatile AC component */
	float ac_red = (float) raw_red - dc_red_spo2;
	float ac_ir = (float) raw_ir - dc_ir_spo2;

	/* Track per-beat peak and trough of each AC component */
	if (ac_red > max_ac_red)
		max_ac_red = ac_red;
	if (ac_red < min_ac_red)
		min_ac_red = ac_red;
	if (ac_ir > max_ac_ir)
		max_ac_ir = ac_ir;
	if (ac_ir < min_ac_ir)
		min_ac_ir = ac_ir;

	/* -------------------------------------------------------------------
	 * BPM: DC REMOVAL (IIR HIGH-PASS ON GREEN CHANNEL)
	 * DC_ALPHA close to 1 creates a very slow-moving DC estimate, which
	 * when subtracted from the raw signal leaves only the AC pulsatile
	 * component.
	 * ------------------------------------------------------------------- */
	dc_estimator = (dc_estimator * DC_ALPHA)
			+ ((float) raw_green * (1.0f - DC_ALPHA));
	float ac_signal = dc_estimator - (float) raw_green;

	/* -------------------------------------------------------------------
	 * MOVING-AVERAGE SMOOTHING
	 * Circular buffer accumulator avoids recomputing the full sum each
	 * sample (O(1) per call).
	 * ------------------------------------------------------------------- */
	ma_sum -= ma_buffer[ma_idx]; /* Remove oldest sample from sum   */
	ma_buffer[ma_idx] = ac_signal; /* Insert newest sample            */
	ma_sum += ac_signal; /* Update running sum              */
	ma_idx = (ma_idx + 1) % MA_SIZE;

	/* Compute moving average */
	filtered_green_signal = ma_sum / MA_SIZE;

	/* -------------------------------------------------------------------
	 * ADAPTIVE PEAK TRACKING
	 * max_peak follows the envelope of the filtered signal and decays
	 * slightly every sample so it can track amplitude changes over time.
	 * The detection threshold is a fixed fraction of the current peak.
	 * ------------------------------------------------------------------- */
	if (filtered_green_signal > max_peak)
		max_peak = filtered_green_signal;
	max_peak *= PEAK_DECAY; /* Slowly decay the peak reference */

	float threshold = max_peak * THRESHOLD_PCT;
	if (threshold < NOISE_MIN)
		threshold = NOISE_MIN; /* Noise floor guard */

	/* -------------------------------------------------------------------
	 * BEAT DETECTION WITH HYSTERESIS
	 * Rising edge: signal crosses above threshold → beat onset.
	 * Falling edge: signal drops below 20 % of threshold → reset.
	 * ------------------------------------------------------------------- */
	if (filtered_green_signal > threshold && !beat_detected) {
		/* ---- BEAT ONSET DETECTED ---- */
		beat_detected = true;

		/* Compute peak-to-peak AC amplitudes accumulated since last beat */
		float ac_red_p2p = max_ac_red - min_ac_red;
		float ac_ir_p2p = max_ac_ir - min_ac_ir;

		/* Only use the AC measurements if they exceed the noise floor */
		if (ac_red_p2p > 500.0f && ac_ir_p2p > 500.0f) {
			if (beat_counter == 0) {
				/* First beat: initialise EWMA with the first reading */
				avg_ac_red_p2p = ac_red_p2p;
				avg_ac_ir_p2p = ac_ir_p2p;
			} else {
				/* Subsequent beats: exponentially weighted moving average */
				avg_ac_red_p2p = (avg_ac_red_p2p * 0.7f) + (ac_red_p2p * 0.3f);
				avg_ac_ir_p2p = (avg_ac_ir_p2p * 0.7f) + (ac_ir_p2p * 0.3f);
			}
			beat_counter++;
		}

		/* SpO2 calculation — requires ≥5 valid beats for stability */
		if (beat_counter >= 5 && dc_red_spo2 > 0 && dc_ir_spo2 > 0) {
			/* R = (AC_red / DC_red) / (AC_ir / DC_ir) — perfusion index ratio */
			float R = (avg_ac_red_p2p / dc_red_spo2)
					/ (avg_ac_ir_p2p / dc_ir_spo2);

			/* Empirical linear approximation of the SpO2 calibration curve */
			float instant_spo2 = 104.0f - 17.0f * R;

			/* Clamp to physiologically plausible range */
			if (instant_spo2 > 100.0f)
				instant_spo2 = 100.0f;
			if (instant_spo2 < 85.0f)
				instant_spo2 = 85.0f;

			/* EWMA smoothing of the SpO2 output */
			if (current_spo2 == 0.0f) {
				current_spo2 = instant_spo2; /* Cold start */
			} else {
				current_spo2 = (current_spo2 * 0.8f) + (instant_spo2 * 0.2f);
			}
		}

		/* Reset per-beat AC peak/trough tracking for next interval */
		max_ac_red = -99999.0f;
		min_ac_red = 99999.0f;
		max_ac_ir = -99999.0f;
		min_ac_ir = 99999.0f;

		/* ---- BPM CALCULATION FROM INTER-BEAT INTERVAL ---- */
		uint32_t samples_since_last = sample_count - last_beat_sample;

		/* Reject intervals outside the physiologically valid range */
		if (samples_since_last > MIN_SAMPLES_BPM
				&& samples_since_last < MAX_SAMPLES_BPM) {
			/* Convert sample interval to BPM (sensor runs at ~100 Hz → 6000 samples/min) */
			float instant_bpm = 6000.0f / (float) samples_since_last;

			/* Store in circular BPM history ring buffer */
			bpm_history[bpm_history_idx] = instant_bpm;
			bpm_history_idx = (bpm_history_idx + 1) % BPM_HISTORY_SIZE;

			/* Collect valid (non-zero) entries for median computation */
			float temp_history[BPM_HISTORY_SIZE];
			int valid_beats = 0;
			for (int i = 0; i < BPM_HISTORY_SIZE; i++) {
				if (bpm_history[i] > 0.0f)
					temp_history[valid_beats++] = bpm_history[i];
			}

			/* Require at least 3 samples before reporting a BPM */
			if (valid_beats >= 3) {
				/* Insertion sort to find the median of valid BPM history */
				for (int i = 0; i < valid_beats - 1; i++) {
					for (int j = i + 1; j < valid_beats; j++) {
						if (temp_history[i] > temp_history[j]) {
							float t = temp_history[i];
							temp_history[i] = temp_history[j];
							temp_history[j] = t;
						}
					}
				}

				/* Select median (average of two middle values for even count) */
				float target_bpm =
						(valid_beats % 2 == 0) ?
								(temp_history[valid_beats / 2 - 1]
										+ temp_history[valid_beats / 2])
										/ 2.0f :
								temp_history[valid_beats / 2];

				/* EWMA smoothing of the BPM output */
				if (current_bpm == 0.0f) {
					current_bpm = target_bpm; /* Cold start */
				} else {
					current_bpm = (current_bpm * 0.85f) + (target_bpm * 0.15f);
				}
			}

			/* Signal a valid beat to the caller for this sample */
			beat_flag = true;
		}

		/* Record the sample index of this beat for the next interval */
		last_beat_sample = sample_count;
	} else if (filtered_green_signal < (threshold * 0.2f) && beat_detected) {
		/* Hysteresis reset: signal has dropped well below threshold */
		beat_detected = false;
	}
}

/**
 * @brief   Return the current smoothed BPM.
 * @return  Heart rate in beats per minute, or 0.0f if not yet valid.
 */
float HeartRate_GetBPM(void) {
	return current_bpm;
}

/**
 * @brief   Return the current smoothed SpO2 estimate.
 * @return  Blood-oxygen saturation in percent, or 0.0f if not yet valid.
 */
float HeartRate_GetSpO2(void) {
	return current_spo2;
}

/**
 * @brief   Return the most recent moving-average-filtered green-channel value.
 * @details Used by main.c to render the scrolling PPG waveform on the OLED.
 * @return  Filtered AC signal (floating-point, centred around 0).
 */
float HeartRate_GetFilteredSignal(void) {
	return filtered_green_signal;
}

/**
 * @brief   Return and implicitly clear the single-shot beat flag.
 * @details The flag is set to true once inside HeartRate_Process() on a
 *          detected rising edge, and is cleared at the very beginning of
 *          the next call to HeartRate_Process().
 * @return  true if a beat was detected during the last HeartRate_Process()
 *          call, false otherwise.
 */
bool HeartRate_IsBeatDetected(void) {
	return beat_flag;
}
