// CellGuard Nano firmware - versions, thresholds and timing
// Author: Yongho Ahn <nanhosoft@gmail.com>
//
// Thresholds are the INITIAL PROPOSED values of the firmware spec section 10.
// They are not approval for unattended operation.
#pragma once
#include <stdint.h>

#define CG_FW_VERSION "0.2.0"
#define CG_PROTOCOL_VERSION "1.0"
#define CG_MAP_VERSION "PCB2-20260918-R2"

#ifndef CG_BENCH_BUILD
#define CG_BENCH_BUILD 0  // 1 = enables the BENCH single-output test command
#endif

namespace cg {
namespace cfg {

// ---- Timing ----
static const uint16_t SAMPLE_PERIOD_MS = 200;      // 5 Hz measurement + safety loop
static const uint16_t STALE_SAMPLE_MS = 600;       // > 3 periods without a sample -> STALE
static const uint16_t TELEMETRY_PERIOD_MS = 1000;  // 1 Hz CGT + CGS
static const uint16_t HEARTBEAT_TIMEOUT_MS = 5000;
static const uint16_t RELAY_SETTLE_MS = 50;        // RLY2 close before MOS on / MOS off before RLY2 open
static const uint16_t DEADTIME_MS = 200;           // charge <-> discharge break-before-make
static const uint8_t SELF_TEST_SAMPLES = 3;        // power-on self test: 3 samples (~0.4 s), see finishSelfTest()

// ---- Maximum on-times (every actuator expires) ----
static const uint32_t CHARGE_MAX_MS = 900000UL;     // 15 min (ideal 22R charge tau ~27.5 s)
static const uint32_t DISCHARGE_MAX_MS = 900000UL;  // 15 min
static const uint32_t ESR_MAX_MS = 600000UL;        // 10 min
static const uint32_t LEAK_MAX_MS = 1800000UL;      // 30 min (leak slope needs long windows)
static const uint32_t HEAT_MAX_MS = 300000UL;       // 5 min
static const uint32_t BENCH_MAX_MS = 5000UL;        // bench single output pulse

// ---- Concurrency limits ----
static const uint8_t MAX_LEAK_CELLS = 2;
static const uint8_t MAX_HEAT_CELLS = 1;
static const uint8_t MAX_HEAT_PWM = 128;  // ~50 % duty, 0.27 W per heater (ideal)

// ---- Voltage limits (mV) ----
static const int16_t PACK_CHARGE_STOP_MV = 4800;
static const int16_t CELL_CHARGE_STOP_MV = 1600;
static const int16_t PACK_TRIP_MV = 5050;
static const int16_t CELL_TRIP_MV = 1700;
static const int16_t CELL_DISCHARGE_STOP_MV = 350;
static const int16_t TAP_INVERSION_TOL_MV = 50;
static const int16_t PACK_NEAR_ZERO_MV = 50;
// Measurement-path plausibility while charging (detects a disconnected 8-pin
// harness / tap divider, which reads ~0 V and would never reach the stop limit).
static const int16_t CHARGE_RESPONSE_BELOW_MV = 1000;   // check only when the pack starts below this
static const int16_t CHARGE_RESPONSE_MIN_RISE_MV = 100; // required rise ... (ideal 22R/1.25F: ~350 mV in 2 s from 0 V)
static const uint16_t CHARGE_RESPONSE_WINDOW_MS = 3000; // ... within this time after the MOSFET turned on
static const int16_t TAP_STEP_DROP_MV = 300;            // any tap falling more than this between samples while charging

// ---- Temperature limits (centi-degC, only applied to VALID readings) ----
static const int16_t HEAT_SOFT_OFF_CC = 5200;
static const int16_t OVER_TEMP_TRIP_CC = 6000;
static const int16_t REARM_MAX_TEMP_CC = 4500;
static const int16_t TEMP_VALID_MIN_CC = -4000;
static const int16_t TEMP_VALID_MAX_CC = 15000;

// ---- ADC ----
static const uint8_t ADC_AVG = 4;           // conversions averaged per channel
static const uint8_t ADC_DISCARD = 1;       // conversions discarded after a mux change
static const uint8_t BANDGAP_DISCARD = 3;   // bandgap needs extra settling
static const uint16_t ADC_SAT_RAW = 1020;   // >= : saturated
static const uint16_t NTC_SHORT_RAW = 5;    // <= : NTC short / abnormal low
static const uint16_t BANDGAP_MIN_RAW = 380;  // 1.1 V nominal / 2.5 V AREF -> ~450
static const uint16_t BANDGAP_MAX_RAW = 540;
// Tap divider: R_top 47k (tap -> ADC), R_bottom 43k (ADC -> GND).
static const uint32_t TAP_DIV_TOP_OHM = 47000UL;
static const uint32_t TAP_DIV_BOTTOM_OHM = 43000UL;

// ---- Power-on self test (POST) ----
// A tap or bandgap reading that moves more than this across the POST samples
// (outputs all off, pack at rest) points to a loose connection or a noisy reference.
static const uint16_t SELF_TEST_MAX_SPREAD_RAW = 10;  // ~51 mV at a tap, ~24 mV at the bandgap
// Calibration plausibility (a typo in calibration.h must not reach the protection limits).
static const uint16_t CAL_AREF_MIN_MV = 2400, CAL_AREF_MAX_MV = 2600;
static const uint16_t CAL_V5_MIN_MV = 4500, CAL_V5_MAX_MV = 5500;
static const int32_t CAL_GAIN_MIN_PPM = 900000L, CAL_GAIN_MAX_PPM = 1100000L;
static const int16_t CAL_OFFSET_MAX_MV = 200;
static const uint16_t CAL_NTC_B_MIN = 2500, CAL_NTC_B_MAX = 5000;
static const uint16_t CAL_OHM_MIN = 1000, CAL_OHM_MAX = 60000;  // NTC R25 and pull-up (uint16)

static const int16_t INVALID_I16 = -32768;  // sentinel for invalid mV / cC fields

}  // namespace cfg
}  // namespace cg
