// CellGuard Nano firmware - safety state machine, command handling, telemetry
// Author: Yongho Ahn <nanhosoft@gmail.com>
#include "cg_controller.h"

#include "hardware_verification.h"

#ifndef CG_HOST_SIM_BUILD
#define CG_HOST_SIM_BUILD 0
#endif

namespace cg {

// ---- Gates -------------------------------------------------------------------

uint16_t Gates::cgvFlags() const {
  uint16_t f = 0;
  if (mapVerified) f |= 1u << 0;
  if (thermalProtectionVerified) f |= 1u << 1;
  if (ina219Declared) f |= 1u << 2;
  if (packRelayVerified) f |= 1u << 3;
  if (esrRelayVerified) f |= 1u << 4;
  if (powerMosVerified) f |= 1u << 5;
  if (r17Verified) f |= 1u << 6;
  if (ntcRevised) f |= 1u << 7;
  if (benchBuild) f |= 1u << 8;
  if (hostSimBuild) f |= 1u << 9;
  if (powerUnlocked()) f |= 1u << 10;
  if (esrUnlocked()) f |= 1u << 11;
  if (leakUnlocked()) f |= 1u << 12;
  if (heatUnlocked()) f |= 1u << 13;
  return f;
}

void compiledGates(Gates& g) {
  g.mapVerified = CG_HW_MAP_VERIFIED != 0;
  g.thermalProtectionVerified = CG_HW_THERMAL_PROTECTION_VERIFIED != 0;
  g.ina219Declared = CG_HW_INA219_DECLARED != 0;
  g.packRelayVerified = CG_HW_PACK_RELAY_VERIFIED != 0;
  g.esrRelayVerified = CG_HW_ESR_RELAY_VERIFIED != 0;
  g.powerMosVerified = CG_HW_POWER_MOS_VERIFIED != 0;
  g.r17Verified = CG_HW_R17_VERIFIED != 0;
  g.ntcRevised = CG_HW_NTC_REVISED != 0;
  g.benchBuild = CG_BENCH_BUILD != 0;
  g.hostSimBuild = CG_HOST_SIM_BUILD != 0;
}

// ---- Names -------------------------------------------------------------------

PStr stateName(uint8_t s) {
  switch (s) {
    case ST_BOOT_SAFE: return PSTR("BOOT_SAFE");
    case ST_SELF_TEST: return PSTR("SELF_TEST");
    case ST_LOCKED: return PSTR("LOCKED");
    case ST_READY: return PSTR("READY");
    case ST_ARMED: return PSTR("ARMED");
    case ST_ACTIVE: return PSTR("ACTIVE");
    case ST_TRIPPED: return PSTR("TRIPPED");
  }
  return PSTR("UNKNOWN");
}

PStr tripName(uint8_t code) {
  switch (code) {
    case TRIP_NONE: return PSTR("NONE");
    case TRIP_PACK_OV: return PSTR("PACK_OV");
    case TRIP_CELL_OV: return PSTR("CELL_OV");
    case TRIP_OVER_TEMP: return PSTR("OVER_TEMP");
    case TRIP_HEARTBEAT_TIMEOUT: return PSTR("HEARTBEAT_TIMEOUT");
    case TRIP_ADC_SATURATED: return PSTR("ADC_SATURATED");
    case TRIP_TAP_INVERSION: return PSTR("TAP_INVERSION");
    case TRIP_AREF_INVALID: return PSTR("AREF_INVALID");
    case TRIP_HOST_TRIP: return PSTR("HOST_TRIP");
    case TRIP_WATCHDOG_RESET: return PSTR("WATCHDOG_RESET");
    case TRIP_BROWNOUT_RESET: return PSTR("BROWNOUT_RESET");
    case TRIP_STALE_SAMPLE: return PSTR("STALE_SAMPLE");
    case TRIP_INTERNAL: return PSTR("INTERNAL");
    case TRIP_CHARGE_NO_RESPONSE: return PSTR("CHARGE_NO_RESPONSE");
    case TRIP_TAP_STEP: return PSTR("TAP_STEP");
    case TRIP_TEMP_SENSOR_FAULT: return PSTR("TEMP_SENSOR_FAULT");
  }
  return PSTR("UNKNOWN");
}

namespace {
uint8_t popcount4(uint8_t v) {
  uint8_t n = 0;
  for (uint8_t i = 0; i < CELL_COUNT; i++) n += (v >> i) & 1u;
  return n;
}
}  // namespace

// ---- Construction / boot -------------------------------------------------------

Controller::Controller(Hal& hal, const Gates& gates, const Calibration& cal)
    : hal_(hal), out_(hal), gates_(gates), cal_(cal) {
  clearMeasurement(m_);
  clearOutputs(o_);
  state_ = ST_BOOT_SAFE;
  trip_ = TRIP_NONE;
  resetFlags_ = 0;
  armed_ = false;
  synced_ = false;
  inCommand_ = false;
  lastSeq_ = -1;
  ackValid_ = false;
  ackOk_ = false;
  ackSeq_ = -1;
  ackText_ = PSTR("NONE");
  hbValid_ = false;
  lastHeartbeatMs_ = 0;
  powerPhase_ = PP_IDLE;
  powerDir_ = DIR_NONE;
  lastPowerDir_ = DIR_NONE;
  powerOffValid_ = false;
  powerPhaseMs_ = lastPowerOffMs_ = chargeStartMs_ = dischargeStartMs_ = benchStartMs_ = 0;
  chargeStartPackMv_ = 0;
  chargeResponseOk_ = false;
  for (uint8_t i = 0; i < CELL_COUNT; i++) prevTapMv_[i] = 0;
  prevTapValid_ = false;
  for (uint8_t i = 0; i < CELL_COUNT; i++) esrStartMs_[i] = leakStartMs_[i] = heatStartMs_[i] = 0;
  now_ = 0;
  lastSampleMs_ = 0;
  postSamples_ = 0;
  postAtBoot_ = false;
  postVq_ = 0;
  postNtcFault_ = postNtcSat_ = false;
  for (uint8_t i = 0; i <= CELL_COUNT; i++) postMin_[i] = postMax_[i] = 0;
  postFail_ = postWarn_ = 0;
  lastTelemetryMs_ = 0;
  telSeq_ = 0;
  eventSeq_ = 0;
  rxOk_ = rxCrcErr_ = rxFormatErr_ = rxOverflow_ = loopOverruns_ = seqGaps_ = 0;
  eventCount_ = 0;
}

void Controller::begin(uint8_t resetFlags) {
  out_.forceSafe();
  clearOutputs(o_);
  resetFlags_ = resetFlags;
  now_ = hal_.millis();
  lastTelemetryMs_ = now_;

  PStr bootReason = PSTR("UNKNOWN");
  if (resetFlags & RESET_WATCHDOG) bootReason = PSTR("WATCHDOG");
  else if (resetFlags & RESET_POWER_ON) bootReason = PSTR("POWER_ON");
  else if (resetFlags & RESET_BROWNOUT) bootReason = PSTR("BROWNOUT");
  else if (resetFlags & RESET_EXTERNAL) bootReason = PSTR("EXTERNAL");

  sendCgv();
  queueEvent(PSTR("BOOT"), 0, resetFlags, 0, bootReason);
  startSelfTest(true);
  flushEvents();
}

// ---- Power-on self test ------------------------------------------------------------
// Runs with every output off: at boot, and again on SELFTEST (READY / LOCKED only).
// Checks what the Nano can check by itself: reference, tap path, NTC path, stability
// at rest, calibration constants, reset cause. Outputs have no read-back on this
// hardware and are NOT verified here (see docs/self_test.md).

void Controller::startSelfTest(bool atBoot) {
  postSamples_ = 0;
  postAtBoot_ = atBoot;
  postVq_ = 0;
  postNtcFault_ = postNtcSat_ = false;
  setState(ST_SELF_TEST);
}

void Controller::accumulateSelfTest() {
  uint16_t v[CELL_COUNT + 1];
  for (uint8_t i = 0; i < CELL_COUNT; i++) v[i] = m_.raw[CELLS[i].tapAdc];
  v[CELL_COUNT] = m_.bandgapRaw;
  for (uint8_t i = 0; i <= CELL_COUNT; i++) {
    if (postSamples_ == 0 || v[i] < postMin_[i]) postMin_[i] = v[i];
    if (postSamples_ == 0 || v[i] > postMax_[i]) postMax_[i] = v[i];
  }
  postVq_ |= m_.vq;
  const bool arefOk = (m_.vq & VQ_AREF_INVALID) == 0;
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    // with a bad reference every NTC reads invalid: that is reported as STF_AREF only
    if (arefOk && (m_.tempQ[i] == TQ_SHORT_OR_LOW || m_.tempQ[i] == TQ_ADC_INVALID)) postNtcFault_ = true;
    if (m_.tempQ[i] == TQ_SATURATED_OR_OPEN) postNtcSat_ = true;
  }
  if (postSamples_ < 255) postSamples_++;
}

bool Controller::calibrationPlausible() const {
  if (cal_.arefMv < cfg::CAL_AREF_MIN_MV || cal_.arefMv > cfg::CAL_AREF_MAX_MV) return false;
  if (cal_.v5Mv < cfg::CAL_V5_MIN_MV || cal_.v5Mv > cfg::CAL_V5_MAX_MV) return false;
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    if (cal_.gainPpm[i] < cfg::CAL_GAIN_MIN_PPM || cal_.gainPpm[i] > cfg::CAL_GAIN_MAX_PPM) return false;
    if (cal_.offsetMv[i] < -cfg::CAL_OFFSET_MAX_MV || cal_.offsetMv[i] > cfg::CAL_OFFSET_MAX_MV) return false;
  }
  if (cal_.ntcB < cfg::CAL_NTC_B_MIN || cal_.ntcB > cfg::CAL_NTC_B_MAX) return false;
  if (cal_.ntcR25 < cfg::CAL_OHM_MIN || cal_.ntcR25 > cfg::CAL_OHM_MAX) return false;
  if (cal_.ntcPullup < cfg::CAL_OHM_MIN || cal_.ntcPullup > cfg::CAL_OHM_MAX) return false;
  return true;
}

void Controller::finishSelfTest() {
  uint8_t fail = 0;
  if (postVq_ & VQ_AREF_INVALID) fail |= STF_AREF;
  if (postVq_ & VQ_ADC_SATURATED) fail |= STF_ADC_SATURATED;
  if (postVq_ & VQ_TAP_INVERSION) fail |= STF_TAP_INVERSION;
  for (uint8_t i = 0; i <= CELL_COUNT; i++) {
    if (postMax_[i] - postMin_[i] > cfg::SELF_TEST_MAX_SPREAD_RAW) fail |= STF_ADC_UNSTABLE;
  }
  if (postNtcFault_) fail |= STF_NTC_FAULT;
  if (!calibrationPlausible()) fail |= STF_CALIBRATION;
  const bool wdt = postAtBoot_ && (resetFlags_ & RESET_WATCHDOG);
  const bool bod = postAtBoot_ && (resetFlags_ & RESET_BROWNOUT) && !(resetFlags_ & RESET_POWER_ON);
  if (wdt || bod) fail |= STF_RESET_CAUSE;

  uint8_t warn = 0;
  if (postVq_ & VQ_PACK_NEAR_ZERO) warn |= STW_PACK_NEAR_ZERO;
  if (postNtcSat_) warn |= STW_NTC_SATURATED;
  if (!cal_.measured) warn |= STW_CAL_NOMINAL;
  if (!gates_.anyUnlocked()) warn |= STW_HW_LOCKED;
  if (gates_.benchBuild || gates_.hostSimBuild) warn |= STW_SIM_OR_BENCH;

  postFail_ = fail & STF_LOCKING;
  postWarn_ = warn;
  queueEvent(PSTR("SELF_TEST"), 0, fail, warn, fail ? PSTR("FAIL") : warn ? PSTR("WARN") : PSTR("PASS"));

  if (wdt) {
    tripNow(TRIP_WATCHDOG_RESET);  // a watchdog reset must never silently re-arm
  } else if (bod) {
    tripNow(TRIP_BROWNOUT_RESET);
  } else {
    setState(desiredState());  // LOCKED while a locking fail bit is latched
  }
}

// ---- Main loop -------------------------------------------------------------------

void Controller::poll() {
  now_ = hal_.millis();
  hal_.watchdogKick();

  for (uint8_t i = 0; i < 64; i++) {  // bounded so RX floods cannot starve sampling
    int c = hal_.rxRead();
    if (c < 0) break;
    handleRxByte((char)c);
  }

  uint32_t sinceSample = now_ - lastSampleMs_;
  if (!m_.present || sinceSample >= cfg::SAMPLE_PERIOD_MS) {
    if (m_.present && sinceSample >= 2u * cfg::SAMPLE_PERIOD_MS) loopOverruns_++;
    if (m_.present && sinceSample > cfg::STALE_SAMPLE_MS && armed_) tripNow(TRIP_STALE_SAMPLE);
    acquire(now_);
    if (state_ == ST_SELF_TEST) {
      accumulateSelfTest();
      if (postSamples_ >= cfg::SELF_TEST_SAMPLES) finishSelfTest();
    }
    evaluateSafety();
  }

  runTimers(now_);
  updateState();

  if (m_.present && now_ - lastTelemetryMs_ >= cfg::TELEMETRY_PERIOD_MS) {
    lastTelemetryMs_ = now_;
    sendCgt();
    sendCgs();
    telSeq_++;
  }
  flushEvents();
}

// ---- Measurement -------------------------------------------------------------------

uint16_t Controller::readAveraged(uint8_t channel, uint8_t discard) {
  for (uint8_t i = 0; i < discard; i++) (void)hal_.adcConvert(channel);
  uint16_t sum = 0;
  for (uint8_t i = 0; i < cfg::ADC_AVG; i++) sum += hal_.adcConvert(channel);
  return (uint16_t)((sum + cfg::ADC_AVG / 2) / cfg::ADC_AVG);
}

void Controller::acquire(uint32_t now) {
  for (uint8_t ch = 0; ch < adc::CHANNELS; ch++) m_.raw[ch] = readAveraged(ch, cfg::ADC_DISCARD);
  m_.bandgapRaw = readAveraged(adc::BANDGAP, cfg::BANDGAP_DISCARD);
  m_.tMs = now;
  m_.present = true;
  evaluateMeasurement(m_, cal_);
  lastSampleMs_ = now;
}

void Controller::evaluateSafety() {
  if (state_ == ST_BOOT_SAFE || state_ == ST_SELF_TEST) return;
  const bool arefOk = (m_.vq & VQ_AREF_INVALID) == 0;
  // Previous taps for the step check; refreshed every sample.
  const bool hadPrev = prevTapValid_;
  int16_t prevTap[CELL_COUNT];
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    prevTap[i] = prevTapMv_[i];
    prevTapMv_[i] = m_.tapMv[i];
  }
  prevTapValid_ = arefOk;

  if (state_ != ST_TRIPPED) {
    if (!arefOk) {
      if (armed_) tripNow(TRIP_AREF_INVALID);  // otherwise LOCKED via updateState()
    } else if (m_.vq & VQ_ADC_SATURATED) {
      tripNow(TRIP_ADC_SATURATED);  // a saturated tap is above the 5.05 V trip anyway
    } else if (m_.packMv() >= cfg::PACK_TRIP_MV) {
      tripNow(TRIP_PACK_OV);
    } else {
      for (uint8_t i = 0; i < CELL_COUNT; i++) {
        if (m_.cellMv[i] != cfg::INVALID_I16 && m_.cellMv[i] >= cfg::CELL_TRIP_MV) {
          tripNow(TRIP_CELL_OV);
          break;
        }
      }
    }
    if (state_ != ST_TRIPPED && armed_ && (m_.vq & VQ_TAP_INVERSION)) tripNow(TRIP_TAP_INVERSION);
    if (state_ != ST_TRIPPED) {
      for (uint8_t i = 0; i < CELL_COUNT; i++) {
        if (m_.tempQ[i] == TQ_VALID && m_.tempCc[i] >= cfg::OVER_TEMP_TRIP_CC) {
          tripNow(TRIP_OVER_TEMP);
          break;
        }
      }
    }
    // A distinguishable NTC fault (short / out of range) while anything is
    // energised. Saturation (cold OR open) cannot be distinguished and is
    // handled by blocking the heaters only - see docs/known_limitations.md.
    if (state_ != ST_TRIPPED && actuatorsOn() && tempSensorFault()) tripNow(TRIP_TEMP_SENSOR_FAULT);
    // Measurement path plausibility while charging: a lost 8-pin harness or
    // tap divider reads ~0 V and the 4.80 V stop would never be reached.
    if (state_ != ST_TRIPPED && o_.charge && hadPrev && arefOk) {
      for (uint8_t i = 0; i < CELL_COUNT; i++) {
        if (prevTap[i] - m_.tapMv[i] > cfg::TAP_STEP_DROP_MV) {
          tripNow(TRIP_TAP_STEP);
          break;
        }
      }
    }
    if (state_ != ST_TRIPPED && o_.charge && !chargeResponseOk_) {
      if (m_.packMv() - chargeStartPackMv_ >= cfg::CHARGE_RESPONSE_MIN_RISE_MV) {
        chargeResponseOk_ = true;
      } else if (now_ - chargeStartMs_ >= cfg::CHARGE_RESPONSE_WINDOW_MS) {
        tripNow(TRIP_CHARGE_NO_RESPONSE);
      }
    }
  }
  if (state_ == ST_TRIPPED) return;

  // Normal end-of-operation limits (no automatic restart).
  if (powerDir_ == DIR_CHARGE) {
    if (m_.packMv() >= cfg::PACK_CHARGE_STOP_MV) {
      stopPower(PSTR("PACK_LIMIT"));
    } else {
      for (uint8_t i = 0; i < CELL_COUNT; i++) {
        if (m_.cellMv[i] >= cfg::CELL_CHARGE_STOP_MV) {
          stopPower(PSTR("CELL_LIMIT"));
          break;
        }
      }
    }
  } else if (powerDir_ == DIR_DISCHARGE) {
    for (uint8_t i = 0; i < CELL_COUNT; i++) {
      if (m_.cellMv[i] != cfg::INVALID_I16 && m_.cellMv[i] <= cfg::CELL_DISCHARGE_STOP_MV) {
        stopPower(PSTR("CELL_UNDERVOLTAGE"));
        break;
      }
    }
  }
  // Heaters run only on a VALID reading below the soft limit.
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    if (!o_.heat[i]) continue;
    if (m_.tempQ[i] != TQ_VALID) stopHeat(i, PSTR("TEMP_INVALID"));
    else if (m_.tempCc[i] >= cfg::HEAT_SOFT_OFF_CC) stopHeat(i, PSTR("TEMP_SOFT_LIMIT"));
  }
}

bool Controller::tempSensorFault() const {
  // Without a sample or with a bad AREF every channel is invalid anyway; that is
  // reported (and handled) as MEAS_INVALID / AREF_INVALID, not as an NTC fault.
  if (!m_.present || (m_.vq & (VQ_AREF_INVALID | VQ_STALE))) return false;
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    if (m_.tempQ[i] == TQ_SHORT_OR_LOW || m_.tempQ[i] == TQ_ADC_INVALID) return true;
  }
  return false;
}

bool Controller::resetConditionsOk() const {
  if (!m_.voltageOk()) return false;
  if (m_.packMv() >= cfg::PACK_TRIP_MV) return false;
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    if (m_.cellMv[i] == cfg::INVALID_I16 || m_.cellMv[i] >= cfg::CELL_TRIP_MV) return false;
    if (m_.tempQ[i] == TQ_VALID && m_.tempCc[i] >= cfg::REARM_MAX_TEMP_CC) return false;
  }
  return true;
}

void Controller::runTimers(uint32_t now) {
  if (armed_ && (!hbValid_ || now - lastHeartbeatMs_ >= cfg::HEARTBEAT_TIMEOUT_MS)) {
    tripNow(TRIP_HEARTBEAT_TIMEOUT);
    return;
  }

  // Power path sequencer: relay closes before the MOSFET, MOSFET opens before the relay.
  if (powerPhase_ == PP_CLOSING && now - powerPhaseMs_ >= cfg::RELAY_SETTLE_MS) {
    powerPhase_ = PP_ON;
    if (powerDir_ == DIR_CHARGE) {
      o_.charge = 1;
      chargeStartMs_ = now;
      chargeStartPackMv_ = m_.packMv();
      chargeResponseOk_ = chargeStartPackMv_ >= cfg::CHARGE_RESPONSE_BELOW_MV;
      queueEvent(PSTR("CHARGE_START"), 0, 1, 1, PSTR("HOST"));
    } else if (powerDir_ == DIR_DISCHARGE) {
      o_.discharge = 1;
      dischargeStartMs_ = now;
      queueEvent(PSTR("DISCHARGE_START"), 0, 1, 1, PSTR("HOST"));
    }
    applyOutputs();
  } else if (powerPhase_ == PP_OPENING && now - powerPhaseMs_ >= cfg::RELAY_SETTLE_MS) {
    powerPhase_ = PP_IDLE;
    o_.relay = 0;
    queueEvent(PSTR("RELAY_OFF"), 0, 0, 0, PSTR("SEQUENCER"));
    applyOutputs();
  }

  if (o_.charge && now - chargeStartMs_ >= cfg::CHARGE_MAX_MS) stopPower(PSTR("TIMEOUT"));
  if (o_.discharge && now - dischargeStartMs_ >= cfg::DISCHARGE_MAX_MS) stopPower(PSTR("TIMEOUT"));
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    if ((o_.esrMask & (1u << i)) && now - esrStartMs_[i] >= cfg::ESR_MAX_MS) stopEsr(i, PSTR("TIMEOUT"));
    if ((o_.leakMask & (1u << i)) && now - leakStartMs_[i] >= cfg::LEAK_MAX_MS) stopLeak(i, PSTR("TIMEOUT"));
    if (o_.heat[i] && now - heatStartMs_[i] >= cfg::HEAT_MAX_MS) stopHeat(i, PSTR("TIMEOUT"));
  }
  if (o_.benchChannel != BENCH_NONE && now - benchStartMs_ >= cfg::BENCH_MAX_MS) stopBench(PSTR("TIMEOUT"));

  // Internal invariant: never both power directions.
  if (o_.charge && o_.discharge) tripNow(TRIP_INTERNAL);
}

// ---- State -------------------------------------------------------------------------

void Controller::setState(State s) {
  if (s == state_) return;
  queueEvent(PSTR("STATE"), 0, state_, s, stateName(s));
  state_ = s;
}

State Controller::desiredState() const {
  if (armed_) return (o_.anyOn() || powerDir_ != DIR_NONE) ? ST_ACTIVE : ST_ARMED;
  bool locked = !m_.voltageOk() || postFail_ != 0 || (!gates_.anyUnlocked() && !gates_.benchBuild);
  return locked ? ST_LOCKED : ST_READY;
}

void Controller::updateState() {
  if (state_ == ST_BOOT_SAFE || state_ == ST_SELF_TEST || state_ == ST_TRIPPED) return;
  setState(desiredState());
}

void Controller::tripNow(uint8_t code) {
  if (state_ == ST_TRIPPED) {
    allOff(PSTR("TRIP"));  // keep the first cause, still force everything off
    return;
  }
  queueEvent(PSTR("TRIP"), 0, 0, 0, tripName(code));
  allOff(PSTR("TRIP"));
  if (armed_) {
    armed_ = false;
    queueEvent(PSTR("DISARM"), 0, 0, 0, PSTR("TRIP"));
  }
  trip_ = code;
  setState(ST_TRIPPED);
}

// ---- Outputs -----------------------------------------------------------------------

void Controller::allOff(PStr reason) {
  if (powerDir_ != DIR_NONE) stopPower(reason);
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    if (o_.esrMask & (1u << i)) stopEsr(i, reason);
    if (o_.leakMask & (1u << i)) stopLeak(i, reason);
    if (o_.heat[i]) stopHeat(i, reason);
  }
  if (o_.benchChannel != BENCH_NONE) stopBench(reason);
  if (o_.relay) queueEvent(PSTR("RELAY_OFF"), 0, 0, 0, reason);
  clearOutputs(o_);
  powerPhase_ = PP_IDLE;
  powerDir_ = DIR_NONE;
  out_.forceSafe();
}

void Controller::stopPower(PStr reason) {
  if (powerDir_ == DIR_NONE) return;
  if (o_.charge) {
    o_.charge = 0;
    queueEvent(PSTR("CHARGE_STOP"), 0, 1, 0, reason);
  }
  if (o_.discharge) {
    o_.discharge = 0;
    queueEvent(PSTR("DISCHARGE_STOP"), 0, 1, 0, reason);
  }
  lastPowerDir_ = powerDir_;
  lastPowerOffMs_ = now_;
  powerOffValid_ = true;
  powerDir_ = DIR_NONE;
  // Relay opens only after the MOSFET is off and the settle time elapsed.
  if (o_.relay) {
    powerPhase_ = PP_OPENING;
    powerPhaseMs_ = now_;
  } else {
    powerPhase_ = PP_IDLE;
  }
  applyOutputs();
}

void Controller::stopEsr(uint8_t idx, PStr reason) {
  o_.esrMask &= (uint8_t)~(1u << idx);
  queueEvent(PSTR("ESR_STOP"), (uint8_t)(idx + 1), 1, 0, reason);
  applyOutputs();
}

void Controller::stopLeak(uint8_t idx, PStr reason) {
  o_.leakMask &= (uint8_t)~(1u << idx);
  queueEvent(PSTR("LEAK_STOP"), (uint8_t)(idx + 1), 1, 0, reason);
  applyOutputs();
}

void Controller::stopHeat(uint8_t idx, PStr reason) {
  int16_t was = o_.heat[idx];
  o_.heat[idx] = 0;
  queueEvent(PSTR("HEAT_STOP"), (uint8_t)(idx + 1), was, 0, reason);
  applyOutputs();
}

void Controller::stopBench(PStr reason) {
  int16_t ch = o_.benchChannel;
  o_.benchChannel = BENCH_NONE;
  queueEvent(PSTR("BENCH_OFF"), 0, ch, 0, reason);
  applyOutputs();
}

// ---- RX / command handling ------------------------------------------------------------

void Controller::handleRxByte(char c) {
  switch (rx_.feed(c)) {
    case RX_NONE: break;
    case RX_FRAME_OK: handleFrame(rx_.payload()); break;
    case RX_CRC_ERROR: rxCrcErr_++; break;  // no reply: the seq cannot be trusted
    case RX_FORMAT_ERROR: rxFormatErr_++; break;
    case RX_OVERFLOW: rxOverflow_++; break;
  }
}

void Controller::handleFrame(char* payload) {
  Command c;
  ParseResult pr = parseCommand(payload, c, gates_.benchBuild);
  if (pr != PARSE_OK) {
    rxFormatErr_++;
    PStr why = pr == PARSE_UNKNOWN_CMD ? PSTR("UNKNOWN_CMD") : pr == PARSE_BAD_ARGS ? PSTR("BAD_ARGS") : PSTR("BAD_FORMAT");
    sendAck(c.seq, false, why);
    return;
  }
  rxOk_++;
  const bool safeStop = c.type == CMD_OFF || c.type == CMD_TRIP;
  inCommand_ = true;

  if (c.type == CMD_SYNC || !synced_) {
    Result r;
    if (c.type == CMD_SYNC) {
      r = execute(c);
    } else if (c.type == CMD_PING || c.type == CMD_STATUS || c.type == CMD_RAW || c.type == CMD_CAL || safeStop) {
      r = execute(c);
    } else {
      r.ok = false;
      r.text = PSTR("NOSYNC");
    }
    sendAck(c.seq, r.ok, r.text);
    if (c.type == CMD_SYNC) {
      ackValid_ = true;
      ackOk_ = r.ok;
      ackSeq_ = c.seq;
      ackText_ = r.text;
    }
    if (r.ok) sendExtras(c);
    inCommand_ = false;
    flushEvents();
    return;
  }

  uint16_t d = (uint16_t)((uint16_t)c.seq - (uint16_t)lastSeq_);
  if (d == 0) {  // duplicate: re-send the original reply, do not execute again
    if (safeStop) (void)execute(c);  // idempotent safety commands still act
    if (ackValid_ && ackSeq_ == c.seq) sendAck(ackSeq_, ackOk_, ackText_);
    inCommand_ = false;
    flushEvents();
    return;
  }
  if (d >= 32768u) {  // older than the last executed command
    if (safeStop) {
      (void)execute(c);
      sendAck(c.seq, true, PSTR("OLDSEQ"));
    } else {
      sendAck(c.seq, false, PSTR("OLDSEQ"));
    }
    inCommand_ = false;
    flushEvents();
    return;
  }
  if (d > 1) seqGaps_++;
  lastSeq_ = c.seq;

  Result r = execute(c);
  if (r.ok) {
    hbValid_ = true;  // only accepted, newly executed commands refresh the heartbeat
    lastHeartbeatMs_ = now_;
  }
  ackValid_ = true;
  ackOk_ = r.ok;
  ackSeq_ = c.seq;
  ackText_ = r.text;
  sendAck(c.seq, r.ok, r.text);
  if (r.ok) sendExtras(c);
  inCommand_ = false;
  flushEvents();
}

void Controller::sendExtras(const Command& c) {
  switch (c.type) {
    case CMD_SYNC: sendCgv(); break;
    case CMD_STATUS: sendCgs(); break;
    case CMD_RAW: sendCgd(c.seq); break;
    case CMD_CAL: sendCgk(c.seq); break;
    default: break;
  }
}

Controller::Result Controller::execute(const Command& c) {
  Result ok = {true, PSTR("NONE")};
  switch (c.type) {
    case CMD_SYNC:
      allOff(PSTR("SYNC"));
      if (armed_) {
        armed_ = false;
        queueEvent(PSTR("DISARM"), 0, 0, 0, PSTR("SYNC"));
      }
      synced_ = true;
      lastSeq_ = c.seq;
      ackValid_ = false;
      queueEvent(PSTR("SYNC"), 0, (int16_t)(c.seq & 0x7FFF), 0, PSTR("HOST"));
      updateState();
      return ok;
    case CMD_PING:
    case CMD_STATUS:
    case CMD_RAW:
    case CMD_CAL:
      return ok;
    case CMD_ARM: return cmdArm();
    case CMD_OFF: return cmdOff(PSTR("OFF"));
    case CMD_TRIP:
      tripNow(TRIP_HOST_TRIP);
      return ok;
    case CMD_RESET: return cmdReset();
    case CMD_SELFTEST: return cmdSelfTest();
    case CMD_CHARGE: return cmdPower(DIR_CHARGE, c.arg[0] != 0);
    case CMD_DISCHARGE: return cmdPower(DIR_DISCHARGE, c.arg[0] != 0);
    case CMD_ESR: return cmdEsr((uint8_t)c.arg[0], c.arg[1] != 0);
    case CMD_LEAK: return cmdLeak((uint8_t)c.arg[0], c.arg[1] != 0);
    case CMD_HEAT: return cmdHeat((uint8_t)c.arg[0], (uint8_t)c.arg[1]);
    case CMD_BENCH: return cmdBench((uint8_t)c.arg[0], c.arg[1] != 0);
    case CMD_NONE: break;
  }
  Result bad = {false, PSTR("UNKNOWN_CMD")};
  return bad;
}

Controller::Result Controller::checkActuationAllowed(bool gateOpen) const {
  Result r = {false, PSTR("NONE")};
  if (state_ == ST_TRIPPED) r.text = PSTR("TRIPPED");
  else if (!armed_) r.text = PSTR("NOT_ARMED");
  else if (!gateOpen) r.text = PSTR("HARDWARE_LOCKED");
  else if (!m_.voltageOk()) r.text = PSTR("MEAS_INVALID");
  else if (tempSensorFault()) r.text = PSTR("TEMP_INVALID");
  else r.ok = true;
  return r;
}

Controller::Result Controller::cmdArm() {
  Result r = {false, PSTR("NONE")};
  if (state_ == ST_TRIPPED) { r.text = PSTR("TRIPPED"); return r; }
  if (armed_) { r.ok = true; r.text = PSTR("ALREADY"); return r; }
  if (!m_.voltageOk()) { r.text = PSTR("MEAS_INVALID"); return r; }
  if (postFail_) { r.text = PSTR("SELF_TEST_FAILED"); return r; }
  if (state_ == ST_LOCKED) { r.text = PSTR("HARDWARE_LOCKED"); return r; }
  if (state_ != ST_READY) { r.text = PSTR("BAD_STATE"); return r; }
  armed_ = true;
  hbValid_ = true;
  lastHeartbeatMs_ = now_;
  queueEvent(PSTR("ARM"), 0, 1, 1, PSTR("HOST"));
  updateState();
  r.ok = true;
  return r;
}

Controller::Result Controller::cmdOff(PStr reason) {
  allOff(reason);
  if (armed_) {
    armed_ = false;
    queueEvent(PSTR("DISARM"), 0, 0, 0, reason);
  }
  updateState();
  Result r = {true, PSTR("NONE")};
  return r;
}

Controller::Result Controller::cmdReset() {
  Result r = {true, PSTR("NONE")};
  if (state_ != ST_TRIPPED) { r.text = PSTR("NOT_TRIPPED"); return r; }
  if (!resetConditionsOk()) { r.ok = false; r.text = PSTR("RESET_BLOCKED"); return r; }
  trip_ = TRIP_NONE;
  queueEvent(PSTR("RESET"), 0, 1, 1, PSTR("HOST"));
  setState(desiredState());  // READY or LOCKED; RESET never re-arms
  return r;
}

Controller::Result Controller::cmdPower(uint8_t dir, bool on) {
  Result r = {true, PSTR("NONE")};
  if (!on) {
    if (powerDir_ == dir) stopPower(PSTR("HOST"));
    else r.text = PSTR("ALREADY");
    return r;
  }
  r = checkActuationAllowed(gates_.powerUnlocked());
  if (!r.ok) return r;
  r.ok = false;
  if (powerDir_ == dir) { r.ok = true; r.text = PSTR("ALREADY"); return r; }
  if (powerDir_ != DIR_NONE || o_.benchChannel != BENCH_NONE) { r.text = PSTR("CONFLICT"); return r; }
  if (powerOffValid_ && lastPowerDir_ != dir && now_ - lastPowerOffMs_ < cfg::DEADTIME_MS) {
    r.text = PSTR("DEADTIME");
    return r;
  }
  if (dir == DIR_CHARGE) {
    bool atLimit = m_.packMv() >= cfg::PACK_CHARGE_STOP_MV;
    for (uint8_t i = 0; i < CELL_COUNT; i++) atLimit = atLimit || m_.cellMv[i] >= cfg::CELL_CHARGE_STOP_MV;
    if (atLimit) { r.text = PSTR("LIMIT"); return r; }
  } else {
    for (uint8_t i = 0; i < CELL_COUNT; i++) {
      if (m_.cellMv[i] <= cfg::CELL_DISCHARGE_STOP_MV) { r.text = PSTR("LIMIT"); return r; }
    }
  }

  powerDir_ = dir;
  r.ok = true;
  if (o_.relay) {
    // Relay still closed from a stop moments ago (same direction): MOSFET on now.
    powerPhase_ = PP_CLOSING;
    powerPhaseMs_ = now_ - cfg::RELAY_SETTLE_MS;
    runTimers(now_);
  } else {
    o_.relay = 1;
    powerPhase_ = PP_CLOSING;
    powerPhaseMs_ = now_;
    queueEvent(PSTR("RELAY_ON"), 0, 1, 1, PSTR("HOST"));
    applyOutputs();
    r.text = PSTR("PENDING");
  }
  updateState();
  return r;
}

Controller::Result Controller::cmdEsr(uint8_t cell, bool on) {
  uint8_t idx = (uint8_t)(cell - 1);
  uint8_t bit = (uint8_t)(1u << idx);
  Result r = {true, PSTR("NONE")};
  if (!on) {
    if (o_.esrMask & bit) stopEsr(idx, PSTR("HOST"));
    else r.text = PSTR("ALREADY");
    return r;
  }
  r = checkActuationAllowed(gates_.esrUnlocked());
  if (!r.ok) return r;
  if (o_.esrMask & bit) { r.text = PSTR("ALREADY"); return r; }
  o_.esrMask |= bit;
  esrStartMs_[idx] = now_;
  queueEvent(PSTR("ESR_START"), cell, 1, 1, PSTR("HOST"));
  applyOutputs();
  updateState();
  return r;
}

Controller::Result Controller::cmdLeak(uint8_t cell, bool on) {
  uint8_t idx = (uint8_t)(cell - 1);
  uint8_t bit = (uint8_t)(1u << idx);
  Result r = {true, PSTR("NONE")};
  if (!on) {
    if (o_.leakMask & bit) stopLeak(idx, PSTR("HOST"));
    else r.text = PSTR("ALREADY");
    return r;
  }
  r = checkActuationAllowed(gates_.leakUnlocked());
  if (!r.ok) return r;
  if (o_.leakMask & bit) { r.text = PSTR("ALREADY"); return r; }
  if (popcount4(o_.leakMask) >= cfg::MAX_LEAK_CELLS) { r.ok = false; r.text = PSTR("CONCURRENCY"); return r; }
  o_.leakMask |= bit;
  leakStartMs_[idx] = now_;
  queueEvent(PSTR("LEAK_START"), cell, 1, 1, PSTR("HOST"));
  applyOutputs();
  updateState();
  return r;
}

Controller::Result Controller::cmdHeat(uint8_t cell, uint8_t pwm) {
  uint8_t idx = (uint8_t)(cell - 1);
  Result r = {true, PSTR("NONE")};
  if (pwm == 0) {
    if (o_.heat[idx]) stopHeat(idx, PSTR("HOST"));
    else r.text = PSTR("ALREADY");
    return r;
  }
  r = checkActuationAllowed(gates_.heatUnlocked());
  if (!r.ok) return r;
  r.ok = false;
  if (pwm > cfg::MAX_HEAT_PWM) { r.text = PSTR("CONCURRENCY"); return r; }
  if (m_.tempQ[idx] != TQ_VALID) { r.text = PSTR("TEMP_INVALID"); return r; }
  if (m_.tempCc[idx] >= cfg::HEAT_SOFT_OFF_CC) { r.text = PSTR("LIMIT"); return r; }
  uint8_t others = 0;
  for (uint8_t i = 0; i < CELL_COUNT; i++)
    if (i != idx && o_.heat[i]) others++;
  if (others >= cfg::MAX_HEAT_CELLS) { r.text = PSTR("CONCURRENCY"); return r; }
  r.ok = true;
  if (o_.heat[idx] == pwm) { r.text = PSTR("ALREADY"); return r; }
  if (o_.heat[idx] == 0) {
    heatStartMs_[idx] = now_;  // changing the duty later never extends the time limit
    queueEvent(PSTR("HEAT_START"), cell, pwm, pwm, PSTR("HOST"));
  } else {
    queueEvent(PSTR("HEAT_SET"), cell, pwm, pwm, PSTR("HOST"));
  }
  o_.heat[idx] = pwm;
  applyOutputs();
  updateState();
  return r;
}

Controller::Result Controller::cmdSelfTest() {
  Result r = {false, PSTR("NONE")};
  if (state_ == ST_TRIPPED) { r.text = PSTR("TRIPPED"); return r; }  // RESET first; a trip stays latched
  if (state_ == ST_SELF_TEST) { r.ok = true; r.text = PSTR("PENDING"); return r; }  // already running (boot)
  if (armed_ || actuatorsOn() || o_.relay || o_.benchChannel != BENCH_NONE ||
      (state_ != ST_READY && state_ != ST_LOCKED)) {
    r.text = PSTR("BAD_STATE");  // only with every output off (OFF first)
    return r;
  }
  startSelfTest(false);
  r.ok = true;
  r.text = PSTR("PENDING");  // result: CGE SELF_TEST after SELF_TEST_SAMPLES samples
  return r;
}

Controller::Result Controller::cmdBench(uint8_t channel, bool on) {
  Result r = {true, PSTR("NONE")};
  if (!on) {
    if (o_.benchChannel == channel) stopBench(PSTR("HOST"));
    else r.text = PSTR("ALREADY");
    return r;
  }
  r.ok = false;
  if (state_ == ST_TRIPPED) { r.text = PSTR("TRIPPED"); return r; }
  if (!armed_) { r.text = PSTR("NOT_ARMED"); return r; }
  if (o_.benchChannel == channel) { r.ok = true; r.text = PSTR("ALREADY"); return r; }
  if (o_.benchChannel != BENCH_NONE) { r.text = PSTR("CONCURRENCY"); return r; }
  OutputState probe = o_;
  probe.benchChannel = BENCH_NONE;
  if (probe.anyOn() || powerDir_ != DIR_NONE) { r.text = PSTR("CONFLICT"); return r; }
  o_.benchChannel = channel;
  benchStartMs_ = now_;
  queueEvent(PSTR("BENCH_ON"), 0, channel, 1, PSTR("HOST"));
  applyOutputs();
  updateState();
  r.ok = true;
  return r;
}

// ---- TX ------------------------------------------------------------------------------

void Controller::sendAck(int32_t seq, bool ok, PStr text) {
  fb_.start(PSTR("CGA"));
  fb_.addI(seq);
  fb_.addP(ok ? PSTR("OK") : PSTR("ERR"));
  fb_.addP(text);
  fb_.send(hal_);
}

void Controller::sendCgt() {
  fb_.start(PSTR("CGT"));
  fb_.addU(telSeq_);
  fb_.addU(m_.tMs);
  for (uint8_t i = 0; i < CELL_COUNT; i++) fb_.addI(m_.cellMv[i]);
  for (uint8_t i = 0; i < CELL_COUNT; i++) fb_.addI(m_.tempQ[i] == TQ_VALID ? m_.tempCc[i] : cfg::INVALID_I16);
  fb_.addU((o_.charge || o_.benchChannel == 9) ? 1 : 0);
  fb_.addU((o_.discharge || o_.benchChannel == 10) ? 1 : 0);
  fb_.addU(armed_ ? 1 : 0);
  fb_.addU(o_.esrMask);
  fb_.addU(o_.leakMask);
  for (uint8_t i = 0; i < CELL_COUNT; i++) fb_.addU(o_.heat[i]);
  fb_.addU(trip_);
  fb_.addU(m_.present ? m_.vq : (uint8_t)VQ_STALE);
  fb_.addU(m_.tempQualityMask());
  fb_.send(hal_);
}

void Controller::sendCgs() {
  uint8_t lockMask = 0;
  if (!gates_.powerUnlocked()) lockMask |= 1u << 0;
  if (!gates_.esrUnlocked()) lockMask |= 1u << 1;
  if (!gates_.leakUnlocked()) lockMask |= 1u << 2;
  if (!gates_.heatUnlocked()) lockMask |= 1u << 3;
  if (!m_.voltageOk()) lockMask |= 1u << 4;
  if (!synced_) lockMask |= 1u << 5;
  if (tempSensorFault()) lockMask |= 1u << 6;
  if (postFail_) lockMask |= 1u << 7;
  uint32_t hbAge = 999999UL;
  if (hbValid_ && now_ - lastHeartbeatMs_ < hbAge) hbAge = now_ - lastHeartbeatMs_;

  fb_.start(PSTR("CGS"));
  fb_.addU(telSeq_);
  fb_.addU(now_);
  fb_.addP(stateName(state_));
  fb_.addU(trip_);
  fb_.addU((o_.relay || o_.benchChannel == 8) ? 1 : 0);
  fb_.addU(lockMask);
  fb_.addU(hbAge);
  fb_.addI(synced_ ? lastSeq_ : -1);
  fb_.addU(rxOk_);
  fb_.addU(rxCrcErr_);
  fb_.addU(rxFormatErr_);
  fb_.addU(rxOverflow_);
  fb_.addU(resetFlags_);
  fb_.addU(loopOverruns_);
  fb_.addU(hal_.freeRam());
  fb_.addU(m_.bandgapRaw);
  fb_.send(hal_);
}

void Controller::sendCgd(int32_t seq) {
  fb_.start(PSTR("CGD"));
  fb_.addI(seq);
  for (uint8_t ch = 0; ch < adc::CHANNELS; ch++) fb_.addU(m_.raw[ch]);
  fb_.send(hal_);
}

void Controller::sendCgk(int32_t seq) {
  fb_.start(PSTR("CGK"));
  fb_.addI(seq);
  fb_.addP(cal_.measured ? PSTR("MEASURED") : PSTR("NOMINAL"));
  fb_.addP(cal_.id);
  fb_.addU(cal_.arefMv);
  fb_.addU(cal_.v5Mv);
  for (uint8_t i = 0; i < 4; i++) fb_.addI(cal_.gainPpm[i]);
  for (uint8_t i = 0; i < 4; i++) fb_.addI(cal_.offsetMv[i]);
  fb_.addU(cal_.ntcB);
  fb_.addU(cal_.ntcR25);
  fb_.send(hal_);
}

void Controller::sendCgv() {
  fb_.start(PSTR("CGV"));
  fb_.addP(PSTR(CG_FW_VERSION));
  fb_.addP(PSTR(CG_PROTOCOL_VERSION));
  fb_.addP(PSTR(CG_MAP_VERSION));
  fb_.addU(gates_.cgvFlags());
  fb_.send(hal_);
}

void Controller::queueEvent(PStr code, uint8_t cell, int16_t requested, int16_t commanded, PStr reason) {
  // Events are held while a command is processed so the CGA goes out first.
  // A full queue is flushed immediately rather than dropping events.
  if (eventCount_ >= EVENT_QUEUE) flushEvents();
  Event& e = events_[eventCount_++];
  e.tMs = now_;
  e.code = code;
  e.reason = reason;
  e.cell = cell;
  e.requested = requested;
  e.commanded = commanded;
}

void Controller::flushEvents() {
  for (uint8_t i = 0; i < eventCount_; i++) {
    const Event& e = events_[i];
    fb_.start(PSTR("CGE"));
    fb_.addU(eventSeq_++);
    fb_.addU(e.tMs);
    fb_.addP(e.code);
    fb_.addU(e.cell);
    fb_.addI(e.requested);
    fb_.addI(e.commanded);
    fb_.addP(e.reason);
    fb_.send(hal_);
  }
  eventCount_ = 0;
}

}  // namespace cg
