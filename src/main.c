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
 *   @file    main.c
 *   @brief   Health Monitoring Application — Main Entry Point
 *   @details Initialises all peripherals (clocks, GPIO, LPI2C, FlexIO I2C, OLED, MAX30101)
 *            and runs the main loop that reads PPG samples, processes heart-rate and SpO2,
 *            and renders a live dashboard with waveform, BPM, SpO2, and beat animation
 *            on an SSD1306 OLED display.
 *
 *            Application flow:
 *              1. Peripheral initialisation (clocks, pins, I2C buses, OLED, sensor).
 *              2. Static dashboard layout drawn once; "Place Finger" prompt shown.
 *              3. Main loop polls the MAX30101 FIFO at the sensor sample rate.
 *              4. Each new sample is fed to HeartRate_Process().
 *              5. Every second sample the waveform graph is scrolled and updated.
 *              6. Every fourth sample the OLED is flushed over FlexIO I2C.
 *              7. Beat detection drives a filled/outline heart animation.
 *
 *   @board   FRDM-A-S32K344
 *   @mcu     S32K344 (Cortex-M7)
 *==================================================================================================*/

/*==================================================================================================
 *                                         INCLUDES
 *==================================================================================================*/
#include "Mcal.h"
#include "Clock_Ip.h"
#include "Siul2_Port_Ip.h"
#include "Lpi2c_Ip.h"
#include "Flexio_Mcl_Ip.h"
#include "Flexio_I2c_Ip.h"
#include "OsIf.h"
#include <stdio.h>
#include <stdbool.h>

#include "max30101.h"
#include "ssd1306.h"
#include "heartrate.h"

/*==================================================================================================
 *                                  GLOBAL VARIABLES
 *==================================================================================================*/

/** @brief  Application exit code; read by the debugger / startup code on exit. */
volatile int exit_code = 0;

/** @brief  Current full-scale amplitude used to normalise the scrolling waveform.
 *  @details Tracks the running peak of the filtered green signal; decays slowly
 *           (×0.99 per sample) and is floored at 20 to prevent division issues. */
float graph_amp = 20.0f;

/** @brief  Y-coordinate of the most recent waveform pixel, used to draw a
 *          connected line segment to the next incoming sample. */
int last_y = 19;

/** @brief  Application-level sample counter incremented for every FIFO sample read.
 *  @details Used to sub-sample graph updates (every 2nd sample) and OLED flushes
 *           (every 4th sample). Reset to zero when the finger is removed. */
uint32_t local_sample_count = 0;

/** @brief  Countdown timer for the beat animation.
 *  @details Set to 10 on each detected beat (filled heart drawn); decremented each
 *           sample until it reaches 0, at which point the outline heart is restored. */
int beat_anim_timer = 0;

/*==================================================================================================
 *                                  FUNCTION PROTOTYPES
 *==================================================================================================*/

/**
 * @brief   Draws an 8×6 pixel heart icon on the OLED frame buffer.
 * @details Clears the target rectangle first, then renders either a filled or
 *          outlined heart using a hard-coded bitmap array. Each row of the bitmap
 *          is walked bit-by-bit to set individual pixels via SSD1306_DrawPixel().
 *
 * @param[in] offset_x  X coordinate of the top-left corner of the 8×6 bounding box.
 * @param[in] offset_y  Y coordinate of the top-left corner of the 8×6 bounding box.
 * @param[in] filled    true  = solid (filled) heart drawn on a beat event.
 *                      false = outline-only heart drawn at idle.
 */
void DrawHeart(int offset_x, int offset_y, bool filled);

/**
 * @brief   Draws the static dashboard layout on the OLED frame buffer.
 * @details Renders three separator lines that divide the 96×39 display into
 *          a left info panel (0–47 px) and a right waveform panel (49–95 px),
 *          and further splits the info panel into three rows: header, BPM, SpO2.
 *          Text labels ("Heart", "Monitor", "BPM:", "SPO2:") and an outline
 *          heart icon are placed in their fixed positions.
 *          Called once on start-up and again whenever the finger is re-detected
 *          after a removal event.
 */
void DrawDashboard(void);

/**
 * @brief   Checks if the MAX30101 FIFO contains unread samples and reads one.
 * @details Reads the FIFO write-pointer and read-pointer registers via I2C.
 *          When they differ, exactly one 9-byte multi-LED sample (green, red, IR)
 *          is read from the FIFO data register and the hardware advances the
 *          read pointer automatically.
 *
 * @param[out] green  Populated with the 18-bit green-LED ADC value on success.
 * @param[out] red    Populated with the 18-bit red-LED ADC value on success.
 * @param[out] ir     Populated with the 18-bit infrared-LED ADC value on success.
 * @return    true  if a new sample was successfully read from the FIFO.
 *            false if the FIFO is empty or an I2C communication error occurred.
 */
bool MAX30101_CheckNewData(uint32_t *green, uint32_t *red, uint32_t *ir);

/*==================================================================================================
 *                                       MAIN
 *==================================================================================================*/

/**
 * @brief   Application entry point.
 * @details Performs the following sequence:
 *          - Initialises system clocks via Clock_Ip.
 *          - Initialises OsIf tick counter.
 *          - Configures all GPIO pins (I2C, FlexIO, RST, etc.).
 *          - Initialises LPI2C1 master for MAX30101 communication.
 *          - Initialises FlexIO I2C master for SSD1306 OLED communication.
 *          - Initialises SSD1306 display and HeartRate DSP pipeline.
 *          - Attempts MAX30101 sensor init; halts with an error message on failure.
 *          - Enters the infinite polling loop described in the file header.
 *
 * @return  exit_code (0 under normal operation; non-zero if set by an error handler).
 */
int main(void) {
	/* -----------------------------------------------------------------------
	 * Peripheral Initialisation
	 * --------------------------------------------------------------------- */
	Clock_Ip_Init(Clock_Ip_aClockConfig);
	OsIf_Init(NULL_PTR);

	/* Configure all pins: LPI2C1 SCL/SDA, FlexIO SCL/SDA, RST (OLED), etc. */
	Siul2_Port_Ip_Init(
	NUM_OF_CONFIGURED_PINS_PortContainer_0_BOARD_InitPeripherals,
			g_pin_mux_InitConfigArr_PortContainer_0_BOARD_InitPeripherals);

	/* LPI2C instance 1 — MAX30101 heart-rate / SpO2 sensor */
	Lpi2c_Ip_MasterInit(MAX30101_I2C_INSTANCE,
			&I2c_Lpi2cMaster_HwChannel1_Channel0);

	/* FlexIO I2C instance 0, channel 0 — SSD1306 OLED display */
	Flexio_Mcl_Ip_InitDevice(&Flexio_Ip_Sa_xFlexioInit);
	Flexio_I2c_Ip_MasterInit(OLED_FLEXIO_INSTANCE, OLED_FLEXIO_CHANNEL,
			&Flexio_I2cMasterChannel0);

	/* Initialise OLED (reset sequence + command stream) and DSP pipeline */
	SSD1306_Init();

	/* Start animation */
	SSD1306_StartupAnimation();
	HeartRate_Init();

	/* Attempt to bring up the MAX30101; show error and halt if unreachable */
	if (!MAX30101_Init()) {
		SSD1306_DrawString(20, 0, "ERROR", 1, true);
		SSD1306_DrawString(10, 10, "I2C BLOCKED!", 1, true);
		SSD1306_UpdateScreen();
		while (1)
			;
	}

	/* -----------------------------------------------------------------------
	 * Local Variables
	 * --------------------------------------------------------------------- */
	uint32_t raw_green = 0, raw_red = 0, raw_ir = 0;
	bool prev_finger_present = false;
	char display_buffer[32];

	/* -----------------------------------------------------------------------
	 * Draw initial "Place Finger" screen
	 * --------------------------------------------------------------------- */
	SSD1306_ClearBuffer();
	DrawDashboard();
	SSD1306_DrawString(26, 19, "---", 1, true); /* BPM placeholder  */
	SSD1306_DrawString(32, 30, "--", 1, true); /* SpO2 placeholder */
	SSD1306_DrawString(55, 12, "Place", 1, true);
	SSD1306_DrawString(52, 22, "Finger", 1, true);
	SSD1306_UpdateScreen();

	/* -----------------------------------------------------------------------
	 * Main Application Loop
	 * --------------------------------------------------------------------- */
	for (;;) {
		bool has_data = false;
		bool display_needs_update = false;

		/* --- Drain the MAX30101 FIFO (may hold several samples per poll) --- */
		while (MAX30101_CheckNewData(&raw_green, &raw_red, &raw_ir)) {
			has_data = true;
			local_sample_count++;

			/* Finger detection: green channel exceeds ambient threshold */
			bool finger_present = ((float) raw_green > 5000.0f);

			/* Feed raw channels into the DSP pipeline */
			HeartRate_Process(raw_green, raw_red, raw_ir, finger_present);

			/* ---- Finger removed ----------------------------------------- */
			if (!finger_present) {
				if (prev_finger_present) {
					/* Reset display to idle state */
					SSD1306_ClearBuffer();
					DrawDashboard();
					SSD1306_DrawString(26, 19, "---", 1, true);
					SSD1306_DrawString(32, 30, "--", 1, true);
					SSD1306_DrawString(55, 12, "Place", 1, true);
					SSD1306_DrawString(52, 22, "Finger", 1, true);
					SSD1306_UpdateScreen();

					/* Reset all processing state */
					HeartRate_Init();
					local_sample_count = 0;
					graph_amp = 20.0f;
					last_y = 19;
					beat_anim_timer = 0;
					prev_finger_present = false;
				}
				continue; /* Skip further processing until finger returns */
			}

			/* ---- Finger just placed (transition from absent to present) -- */
			if (!prev_finger_present) {
				SSD1306_ClearBuffer();
				DrawDashboard();
				display_needs_update = true;
			}
			prev_finger_present = true;

			/* ---- Beat animation ------------------------------------------ */
			if (HeartRate_IsBeatDetected()) {
				/* New beat: draw filled heart and start countdown */
				beat_anim_timer = 10;
				DrawHeart(36, 1, true);
				display_needs_update = true;
			} else if (beat_anim_timer > 0) {
				beat_anim_timer--;
				if (beat_anim_timer == 0) {
					/* Animation expired: restore outline heart */
					DrawHeart(36, 1, false);
					display_needs_update = true;
				}
			}

			/* ---- Waveform + numeric update (every 2nd sample) ------------ */
			if (local_sample_count % 2 == 0) {
				float val = HeartRate_GetFilteredSignal();

				/* Scroll waveform region one pixel to the left */
				SSD1306_ScrollRegionLeft(49, 95, 0, 4);

				/* Auto-scale: track peak amplitude, decay slowly, floor at 20 */
				float abs_val = (val > 0.0f) ? val : -val;
				graph_amp = (abs_val > graph_amp) ? abs_val : graph_amp * 0.99f;
				if (graph_amp < 20.0f)
					graph_amp = 20.0f;

				/* Map signal value to pixel row (0 = top, 38 = bottom) */
				int y = 38
						- (int) (((val + graph_amp) / (2.0f * graph_amp))
								* 38.0f);
				if (y < 0)
					y = 0;
				if (y > 38)
					y = 38;

				/* Draw a line segment from the previous sample to the current one */
				SSD1306_DrawLine(94, last_y, 95, y, true);
				last_y = y;

				/* ---- BPM numeric field ----------------------------------- */
				int bpm = (int) HeartRate_GetBPM();
				SSD1306_FillRect(26, 19, 21, 8, false); /* Erase old value  */
				if (bpm == 0) {
					SSD1306_DrawString(26, 19, "---", 1, true);
				} else {
					snprintf(display_buffer, sizeof(display_buffer), "%3d",
							bpm);
					SSD1306_DrawString(26, 19, display_buffer, 1, true);
				}

				/* ---- SpO2 numeric field ---------------------------------- */
				int spo2 = (int) HeartRate_GetSpO2();
				SSD1306_FillRect(32, 30, 15, 8, false); /* Erase old value  */
				if (spo2 == 0) {
					SSD1306_DrawString(32, 30, "--", 1, true);
				} else {
					snprintf(display_buffer, sizeof(display_buffer), "%2d",
							spo2);
					SSD1306_DrawString(32, 30, display_buffer, 1, true);
				}

				/* Flush OLED every 4th sample to limit I2C bus traffic */
				if (local_sample_count % 4 == 0) {
					display_needs_update = true;
				}
			}
		} /* end while (FIFO has data) */

		/* Send frame buffer to OLED if any region was modified */
		if (display_needs_update) {
			SSD1306_UpdateScreen();
		}

		/* Short busy-wait when no sensor data is available to avoid
		 * hammering the I2C bus with unnecessary pointer reads */
		if (!has_data) {
			for (volatile int i = 0; i < 30000; i++)
				;
		}
	} /* end for(;;) */

	return exit_code;
}

/*==================================================================================================
 *                                  LOCAL FUNCTIONS
 *==================================================================================================*/

/**
 * @brief   Draws the static dashboard layout on the OLED frame buffer.
 * @details Layout (96 × 39 px display, 5 pages of 8 px each):
 *
 *          ┌──────────────────────────────────────────────────────────────────────────────────────┐
 *          │ Heart      ♥  │                                                                      │
 *          │ Monitor       │          Scrolling PPG waveform (49–95 px wide)                      │
 *          │───────────────│                                                                      │
 *          │ BPM:  [  0]   │                                                                      │
 *          │───────────────│                                                                      │
 *          │ SPO2: [ 0]    │                                                                      │
 *          └───────────────┴──────────────────────────────────────────────────────────────────────┘
 *
 *          Column 48 is the vertical separator; rows 16 and 27 are horizontal separators.
 */
void DrawDashboard(void) {
	SSD1306_DrawLine(48, 0, 48, 38, true); /* Vertical separator           */
	SSD1306_DrawLine(0, 16, 48, 16, true); /* Separator below header row   */
	SSD1306_DrawLine(0, 27, 48, 27, true); /* Separator between BPM / SpO2 */

	SSD1306_DrawString(1, 0, "Heart", 1, true);
	SSD1306_DrawString(1, 8, "Monitor", 1, true);
	DrawHeart(36, 1, false); /* Outline heart in header row   */
	SSD1306_DrawString(1, 19, "BPM:", 1, true);
	SSD1306_DrawString(1, 30, "SPO2:", 1, true);
}

/**
 * @brief   Renders an 8×6 pixel heart icon using a hard-coded 6-row bitmap.
 * @details Two bitmaps are defined:
 *            - heart_full[]  : every interior pixel set (beat animation).
 *            - heart_empty[] : only the border pixels set (idle state).
 *          The bounding rectangle is cleared before drawing to prevent
 *          pixel ghosting when switching between filled and outline variants.
 *
 * @param[in] offset_x  X coordinate of the top-left corner (0 … SCREEN_WIDTH-8).
 * @param[in] offset_y  Y coordinate of the top-left corner (0 … SCREEN_HEIGHT-6).
 * @param[in] filled    true  = solid heart (called on beat detection).
 *                      false = outline heart (idle / animation expired).
 */
void DrawHeart(int offset_x, int offset_y, bool filled) {
	/* Clear the 8×6 bounding box before redrawing */
	SSD1306_FillRect(offset_x, offset_y, 8, 6, false);

	/* Column bitmaps — bit 7 = leftmost pixel, bit 0 = rightmost pixel */
	uint8_t heart_full[6] = { 0x66, 0xFF, 0xFF, 0x7E, 0x3C, 0x18 };
	uint8_t heart_empty[6] = { 0x66, 0x99, 0x81, 0x42, 0x24, 0x18 };
	uint8_t *bmp = filled ? heart_full : heart_empty;

	for (int r = 0; r < 6; r++) {
		for (int c = 0; c < 8; c++) {
			if (bmp[r] & (1 << (7 - c))) {
				SSD1306_DrawPixel(offset_x + c, offset_y + r, true);
			}
		}
	}
}

/**
 * @brief   Polls the MAX30101 FIFO and reads one sample when available.
 * @details Reads the FIFO_WR_PTR and FIFO_RD_PTR registers. When they differ
 *          the sensor holds at least one unread sample. A single 9-byte read
 *          of the FIFO_DATA register retrieves the next sample; the sensor
 *          increments FIFO_RD_PTR automatically.
 *
 *          The caller should invoke this function in a tight loop until it
 *          returns false to ensure all queued samples are drained before the
 *          next idle wait.
 *
 * @param[out] green  Raw 18-bit green-LED channel value (bits [17:0]).
 * @param[out] red    Raw 18-bit red-LED channel value   (bits [17:0]).
 * @param[out] ir     Raw 18-bit infrared-LED channel value (bits [17:0]).
 * @return    true  — a valid sample was placed in *green, *red, *ir.
 *            false — FIFO is empty or an I2C error occurred.
 */
bool MAX30101_CheckNewData(uint32_t *green, uint32_t *red, uint32_t *ir) {
	uint8_t wr_ptr = 0, rd_ptr = 0;

	if (!MAX30101_ReadReg(MAX30101_REG_FIFO_WR_PTR, &wr_ptr))
		return false;
	if (!MAX30101_ReadReg(MAX30101_REG_FIFO_RD_PTR, &rd_ptr))
		return false;

	if (wr_ptr != rd_ptr) {
		return MAX30101_ReadMultiLED(green, red, ir);
	}
	return false;
}
