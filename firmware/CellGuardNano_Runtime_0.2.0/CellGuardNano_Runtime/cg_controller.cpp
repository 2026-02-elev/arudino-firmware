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
  // Build options can only label a host simulator. They do not grant outputs.
  g = Gates{false, false, false, false, false, false, false, false, false,
            CG_HOST_SIM_BUILD != 0};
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
    case TRIP_CELL_IMBALANCE: return PSTR("CELL_IMBALANCE");
    case TRIP_DISCHARGE_NO_RESPONSE: return PSTR("DISCHARGE_NO_RESPONSE");
  }
  return PSTR("UNKNOWN");
}

namespace {
// SELF_TEST CGE.requested = fail bits; CGE.commanded = warning bits.
// Keep these bit positions compatible with the collector's 0.2.x schema.
static const uint8_t HF_AREF = 1u << 0;
static const uint8_t HF_ADC_SAT = 1u << 1;
static const uint8_t HF_TAP_INVERSION = 1u << 2;
static const uint8_t HF_ADC_UNSTABLE = 1u << 3;
static const uint8_t HF_NTC_FAULT = 1u << 4;
static const uint8_t HF_CALIBRATION = 1u << 5;
static const uint8_t HF_RESET_CAUSE = 1u << 6;
static const uint8_t HW_PACK_NEAR_ZERO = 1u << 0;
static const uint8_t HW_NTC_SATURATED = 1u << 1;
static const uint8_t HW_CAL_NOMINAL = 1u << 2;
static const uint8_t HW_HW_LOCKED = 1u << 3;
static const uint8_t HW_SIM_OR_BENCH = 1u << 4;
}  // namespace

// ---- Construction / boot -------------------------------------------------------

Controller::Controller(Hal& hal, const Gates& gates, const Calibration& cal)
    : hal_(hal), out_(hal), gates_(gates), cal_(cal) {
  clearMeasurement(m_);
  clearOutputs(o_);
  probeKind_ = probeCell_ = 0;
  esrStartMs_ = 0;
  session_ = 0;
  idleSinceMs_ = selfTestOkMs_ = 0;
  probeStartMs_ = loadedAtMs_ = 0;
  probeStartTemp_ = 0;
  loadedDir_ = loadedEsr_ = 0;
  loadedPending_ = false;
  for (uint8_t k = 0; k < 3; k++)
    for (uint8_t i = 0; i < CELL_COUNT; i++) probeUses_[k][i] = 0, featStartMs_[k][i] = 0;
  state_ = ST_BOOT_SAFE;
  trip_ = TRIP_NONE;
  resetFlags_ = 0;
  resetAcknowledged_ = false;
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
  powerPhaseMs_ = lastPowerOffMs_ = chargeStartMs_ = dischargeStartMs_ = 0;
  chargeStartPackMv_ = 0;
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    chargeStartCellMv_[i] = 0;
    dischargeStartCellMv_[i] = 0;
  }
  rampTargetMv_ = 0;
  drainTargetMv_ = 0;
  rampNextCheckpointMv_ = cfg::RAMP_CHECKPOINT_STEP_MV;
  bootMosOnMs_ = 0;
  bootDrainOnMs_ = 0;
  chargeResponseOk_ = false;
  chargePulseSampleMs_ = 0;
  chargeMosOnMs_ = 0;
  chargeQuietSinceMs_ = 0;
  chargeLastLoadedCheckMs_ = 0;
  loadTapVerifyPending_ = false;
  chargeTotalMosOnMs_ = 0;
  chargePulseCount_ = 0;
  for (uint8_t i = 0; i < CELL_COUNT; i++) prevTapMv_[i] = 0;
  prevTapValid_ = false;
  now_ = 0;
  lastSampleMs_ = 0;
  samplesTaken_ = 0;
  lastTelemetryMs_ = 0;
  telSeq_ = 0;
  eventSeq_ = 0;
  rxOk_ = rxCrcErr_ = rxFormatErr_ = rxOverflow_ = loopOverruns_ = seqGaps_ = 0;
  healthStage_ = 0;
  healthLogEnabled_ = false;
  healthSelfTestPending_ = false;
  healthSelfTestFailed_ = false;
  healthSelfTestSamples_ = healthSelfTestFail_ = healthSelfTestWarn_ = 0;
  healthSelfTestStartMs_ = 0;
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    healthCellMinMv_[i] = cfg::INVALID_I16;
    healthCellMaxMv_[i] = cfg::INVALID_I16;
  }
  eventCount_ = 0;
}

void Controller::begin(uint8_t resetFlags) {
  out_.forceSafe();
  clearOutputs(o_);
  resetFlags_ = resetFlags;
  now_ = hal_.millis();
  lastTelemetryMs_ = now_;
  idleSinceMs_ = now_;
  runtime_.load(hal_);

  PStr bootReason = PSTR("UNKNOWN");
  if (resetFlags & RESET_WATCHDOG) bootReason = PSTR("WATCHDOG");
  else if (resetFlags & RESET_POWER_ON) bootReason = PSTR("POWER_ON");
  else if (resetFlags & RESET_BROWNOUT) bootReason = PSTR("BROWNOUT");
  else if (resetFlags & RESET_EXTERNAL) bootReason = PSTR("EXTERNAL");

  sendCgv();
  queueEvent(PSTR("BOOT"), 0, resetFlags, 0, bootReason);
  setState(ST_SELF_TEST);
  flushEvents();
}

void Controller::finishSelfTest() {
  if (resetFlags_ & RESET_WATCHDOG) {
    tripNow(TRIP_WATCHDOG_RESET);  // a watchdog reset must never silently re-arm
  } else if ((resetFlags_ & RESET_BROWNOUT) && !(resetFlags_ & RESET_POWER_ON)) {
    tripNow(TRIP_BROWNOUT_RESET);
  } else {
    setState(desiredState());
  }
}

// This is a fresh, read-only self-test, independent of the boot state machine.
// The Pi must still supervise the staged electrical / thermal experiments.
Controller::Result Controller::cmdHealthSelfTest() {
  if (state_ == ST_TRIPPED) return {false, PSTR("TRIPPED")};
  if (healthSelfTestPending_) return {false, PSTR("BUSY")};
  if (armed_ || actuatorsOn() || o_.anyOn() || o_.relay ||
      powerDir_ != DIR_NONE || powerPhase_ != PP_IDLE)
    return {false, PSTR("NOT_IDLE")};
  if (state_ == ST_BOOT_SAFE || state_ == ST_SELF_TEST)
    return {false, PSTR("NOT_READY")};

  healthSelfTestPending_ = true;
  healthSelfTestSamples_ = 0;
  healthSelfTestFail_ = healthSelfTestWarn_ = 0;
  healthSelfTestStartMs_ = now_;
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    healthCellMinMv_[i] = cfg::INVALID_I16;
    healthCellMaxMv_[i] = cfg::INVALID_I16;
  }
  queueEvent(PSTR("SELF_TEST_BEGIN"), 0, 0, 0, PSTR("READ_ONLY"));
  return {true, PSTR("PENDING")};
}

void Controller::sampleHealthSelfTest() {
  if (!m_.present || !healthSelfTestPending_) return;
  if (m_.vq & VQ_AREF_INVALID) healthSelfTestFail_ |= HF_AREF;
  if (m_.vq & VQ_ADC_SATURATED) healthSelfTestFail_ |= HF_ADC_SAT;
  if (m_.vq & VQ_TAP_INVERSION) healthSelfTestFail_ |= HF_TAP_INVERSION;
  if (m_.vq & VQ_PACK_NEAR_ZERO) healthSelfTestWarn_ |= HW_PACK_NEAR_ZERO;
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    if (m_.tempQ[i] == TQ_SHORT_OR_LOW || m_.tempQ[i] == TQ_ADC_INVALID)
      healthSelfTestFail_ |= HF_NTC_FAULT;
    if (m_.tempQ[i] == TQ_SATURATED_OR_OPEN)
      healthSelfTestWarn_ |= HW_NTC_SATURATED;
    if (m_.cellMv[i] == cfg::INVALID_I16) {
      healthSelfTestFail_ |= HF_ADC_UNSTABLE;
      continue;
    }
    if (healthCellMinMv_[i] == cfg::INVALID_I16 ||
        m_.cellMv[i] < healthCellMinMv_[i]) healthCellMinMv_[i] = m_.cellMv[i];
    if (healthCellMaxMv_[i] == cfg::INVALID_I16 ||
        m_.cellMv[i] > healthCellMaxMv_[i]) healthCellMaxMv_[i] = m_.cellMv[i];
  }
  if (++healthSelfTestSamples_ >= cfg::HEALTH_SELF_TEST_SAMPLES)
    completeHealthSelfTest(false);
}

void Controller::completeHealthSelfTest(bool timedOut) {
  if (!healthSelfTestPending_) return;
  healthSelfTestPending_ = false;
  if (timedOut || healthSelfTestSamples_ != cfg::HEALTH_SELF_TEST_SAMPLES)
    healthSelfTestFail_ |= HF_ADC_UNSTABLE;
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    if (healthCellMinMv_[i] == cfg::INVALID_I16 ||
        healthCellMaxMv_[i] - healthCellMinMv_[i] > cfg::HEALTH_REST_CELL_JITTER_MV)
      healthSelfTestFail_ |= HF_ADC_UNSTABLE;
  }
  if (cal_.arefMv == 0 || cal_.v5Mv == 0 || cal_.ntcB == 0 || cal_.ntcR25 == 0)
    healthSelfTestFail_ |= HF_CALIBRATION;
  if (!resetAcknowledged_ && (resetFlags_ & (RESET_WATCHDOG | RESET_BROWNOUT))) healthSelfTestFail_ |= HF_RESET_CAUSE;
  if (!cal_.measured) healthSelfTestWarn_ |= HW_CAL_NOMINAL;
  if (runtime_.value[RK_ENABLED] != 15) healthSelfTestWarn_ |= HW_HW_LOCKED;
  if (gates_.benchBuild || gates_.hostSimBuild) healthSelfTestWarn_ |= HW_SIM_OR_BENCH;

  healthSelfTestFailed_ = healthSelfTestFail_ != 0;
  if (!healthSelfTestFailed_) selfTestOkMs_ = now_;
  queueEvent(PSTR("SELF_TEST"), 0, healthSelfTestFail_, healthSelfTestWarn_,
             healthSelfTestFailed_ ? PSTR("FAIL") :
             healthSelfTestWarn_ ? PSTR("WARN") : PSTR("PASS"));
}

Controller::Result Controller::cmdHealthLog(bool enabled) {
  healthLogEnabled_ = enabled;
  queueEvent(PSTR("HEALTH_LOG"), 0, enabled ? 1 : 0, enabled ? 1 : 0, PSTR("HOST"));
  return {true, PSTR("NONE")};
}

Controller::Result Controller::cmdHealthMark(uint8_t stage) {
  // Stage labels change neither GPIO nor arm/trip state.
  healthStage_ = stage;
  queueEvent(PSTR("HEALTH_STAGE"), 0, stage, stage, PSTR("HOST"));
  return {true, PSTR("NONE")};
}

// PTEST and normal commands use one bounded engine. Permissions and the normal
// operation envelope can be changed over UART without changing this binary.
Controller::Result Controller::cmdProbe(uint8_t kind, uint8_t cell) {
  return startFeature(kind, cell, kind == 3 ? 32 : 1, false);
}

bool Controller::featureOn(uint8_t kind, uint8_t idx) const {
  if (kind == 1) return (o_.esrMask >> idx) & 1u;
  if (kind == 2) return (o_.leakMask >> idx) & 1u;
  return o_.heat[idx] != 0;
}

uint8_t Controller::featureCount(uint8_t kind) const {
  uint8_t n = 0;
  for (uint8_t i = 0; i < CELL_COUNT; i++) n += featureOn(kind, i);
  return n;
}

Controller::Result Controller::cmdFeature(uint8_t kind, uint8_t cell, uint8_t value) {
  if (kind < 1 || kind > 3 || cell < 1 || cell > CELL_COUNT) return {false, PSTR("BAD_ARGS")};
  uint8_t idx = cell - 1;
  if (!value) {
    if (probeKind_ == kind && probeCell_ == cell) return cmdOff(PSTR("HOST"));
    if (probeKind_ || !featureOn(kind, idx)) return {true, PSTR("ALREADY")};
    // OPERATE: stop only this output; the other features keep running.
    stopFeature(kind, idx, PSTR("HOST"));
    updateState();
    return {true, PSTR("NONE")};
  }
  if (!probeKind_ && featureOn(kind, idx) && (kind != 3 || o_.heat[idx] == value))
    return {true, PSTR("ALREADY")};
  return startFeature(kind, cell, value, true);
}

Controller::Result Controller::startFeature(uint8_t kind, uint8_t cell, uint8_t value, bool operation) {
  if (kind < 1 || kind > 3 || cell < 1 || cell > CELL_COUNT)
    return {false, PSTR("BAD_ARGS")};
  if (runtime_.value[RK_PROFILE] != (operation ? 1 : 0)) return {false, PSTR("PROFILE")};
  Result r = checkActuationAllowed((runtime_.value[RK_ENABLED] & (1u << kind)) != 0);
  if (!r.ok) return r;
  uint8_t idx = cell - 1;
  // A PTEST probe is exclusive. OPERATE features overlap each other (compound
  // faults) but never start while the power path is busy or on an output in use.
  if (probeKind_ || o_.relay || powerPhase_ != PP_IDLE || powerDir_ != DIR_NONE ||
      (operation ? featureOn(kind, idx) : actuatorsOn()))
    return {false, PSTR("CONFLICT")};
  static const uint8_t MAX_CELLS[3] = {cfg::MAX_ESR_CELLS, cfg::MAX_LEAK_CELLS, cfg::MAX_HEAT_CELLS};
  if (featureCount(kind) >= MAX_CELLS[kind - 1]) return {false, PSTR("LIMIT")};
  if (healthSelfTestPending_ || healthSelfTestFailed_)
    return {false, PSTR("SELFTEST_FAILED")};
  if (kind == 3 && value > (operation ? runtime_.value[RK_HEAT_PWM] : 32))
    return {false, PSTR("LIMIT")};
  int16_t lo = 32767, hi = -32767;
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    if (m_.tempQ[i] != TQ_VALID || m_.tempCc[i] < 500 || m_.tempCc[i] > 3500 ||
        m_.cellMv[i] < (kind == 3 ? 0 : 300) || m_.cellMv[i] > 1000)
      return {false, PSTR("PROBE_LIMIT")};
    if (m_.cellMv[i] < lo) lo = m_.cellMv[i];
    if (m_.cellMv[i] > hi) hi = m_.cellMv[i];
  }
  if (hi - lo > cfg::RAMP_MAX_SPREAD_MV) return {false, PSTR("PROBE_LIMIT")};
  if (probeUses_[kind - 1][idx] >= 4) return {false, PSTR("BUDGET")};
  probeUses_[kind - 1][idx]++;
  if (operation) {
    featStartMs_[kind - 1][idx] = now_;
  } else {
    probeKind_ = kind;
    probeCell_ = cell;
    probeStartMs_ = now_;
    probeStartTemp_ = m_.tempCc[idx];
  }
  if (kind == 1) { o_.esrMask |= (uint8_t)(1u << idx); esrStartMs_ = now_; }
  else if (kind == 2) o_.leakMask |= (uint8_t)(1u << idx);
  else o_.heat[idx] = value;
  applyOutputs();
  if (operation) queueEvent(kind == 1 ? PSTR("ESR_START") :
                           kind == 2 ? PSTR("LEAK_START") : PSTR("HEAT_START"),
                           cell, value, value, PSTR("HOST"));
  else queueEvent(PSTR("PROBE_START"), cell, kind, value, PSTR("HOST"));
  updateState();
  return {true, PSTR("NONE")};
}

void Controller::serviceProbe(uint32_t now) {
  if (probeKind_) {
    uint32_t limit = probeKind_ == 1 ? 4000UL : probeKind_ == 2 ? 75000UL : 5000UL;
    if (now - probeStartMs_ >= limit) { cmdOff(PSTR("PROBE_DONE")); return; }
  } else {
    // OPERATE: each feature times out on its own cell and runtime limit.
    static const uint8_t KEYS[3] = {RK_ESR_SECONDS, RK_LEAK_SECONDS, RK_HEAT_SECONDS};
    bool any = false;
    for (uint8_t k = 1; k <= 3; k++) {
      for (uint8_t i = 0; i < CELL_COUNT; i++) {
        if (!featureOn(k, i)) continue;
        if (now - featStartMs_[k - 1][i] < 1000UL * runtime_.value[KEYS[k - 1]]) { any = true; continue; }
        stopFeature(k, i, PSTR("TIMEOUT"));
        updateState();
      }
    }
    if (!any) return;
  }
  // Features outlive the disarm that ends every RAMP/DRAIN stage, never the Pi:
  // like an armed stage they need its heartbeat (any accepted command, < 5 s).
  bool bad = (probeKind_ ? !armed_ : now - lastHeartbeatMs_ >= cfg::HEARTBEAT_TIMEOUT_MS) ||
             !m_.voltageOk();
  int16_t lo = 32767, hi = -32767;
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    if (m_.tempQ[i] != TQ_VALID || m_.tempCc[i] < 0 || m_.tempCc[i] >= 4000 ||
        m_.cellMv[i] < 0 || m_.cellMv[i] > 1050) bad = true;
    if (m_.cellMv[i] < lo) lo = m_.cellMv[i];
    if (m_.cellMv[i] > hi) hi = m_.cellMv[i];
  }
  if (hi - lo > cfg::RAMP_MAX_SPREAD_MV) bad = true;
  if ((probeKind_ == 2 || o_.leakMask) && lo < 250) bad = true;
  if (probeKind_ == 3 && m_.tempCc[probeCell_ - 1] - probeStartTemp_ >= 200) bad = true;
  if (bad) cmdOff(PSTR("PROBE_LIMIT"));
}

bool Controller::idle() const {
  return !armed_ && !actuatorsOn() && !o_.anyOn() && !probeKind_ && powerPhase_ == PP_IDLE;
}

Controller::Result Controller::cmdRuntime(const Command& c) {
  if (!idle() || healthSelfTestPending_) return {false, PSTR("NOT_IDLE")};
  if (c.type == CMD_DEFAULTS) {
    runtime_.defaults();
  } else if (c.type == CMD_CONF) {
    if (runtime_.stored == 3) return {false, PSTR("CONFIG_CORRUPT")};
    if (!runtime_.set((uint8_t)c.arg[0], (uint16_t)c.arg[1])) return {false, PSTR("BAD_ARGS")};
  } else if (c.type == CMD_SAVE) {
    if (!runtime_.save(hal_)) return {false, PSTR("SAVE_FAILED")};
  } else if (c.type == CMD_SESSION) {
    if (state_ == ST_TRIPPED) return {false, PSTR("TRIPPED")};
    if (runtime_.stored != 1) return {false, PSTR("CONFIG_UNSAVED")};
    if (healthSelfTestFailed_ || healthSelfTestSamples_ != cfg::HEALTH_SELF_TEST_SAMPLES ||
        now_ - selfTestOkMs_ > 10000UL) return {false, PSTR("SELFTEST_REQUIRED")};
    if (now_ - idleSinceMs_ < 5000UL) return {false, PSTR("COOLDOWN")};
    if (!m_.voltageOk()) return {false, PSTR("MEAS_INVALID")};
    for (uint8_t i = 0; i < CELL_COUNT; i++)
      if (m_.tempQ[i] != TQ_VALID || m_.tempCc[i] < 500 || m_.tempCc[i] > 3500)
        return {false, PSTR("TEMP_INVALID")};
    bootMosOnMs_ = bootDrainOnMs_ = 0;
    for (uint8_t k = 0; k < 3; k++) for (uint8_t i = 0; i < CELL_COUNT; i++) probeUses_[k][i] = 0;
    if (++session_ == 0) ++session_;
  }
  updateState();
  return {true, PSTR("NONE")};
}

void Controller::sendRuntime(int32_t seq) {
  fb_.start(PSTR("CGR"));
  fb_.addI(seq); fb_.addU(1);
  for (uint8_t i = 0; i < 4; i++) fb_.addU(runtime_.value[i]);
  fb_.addU(runtime_.generation); fb_.addU(runtime_.stored); fb_.addU(session_);
  for (uint8_t i = 4; i < RK_COUNT; i++) fb_.addU(runtime_.value[i]);
  fb_.send(hal_);
}

void Controller::sendCaps(int32_t seq) {
  fb_.start(PSTR("CGF"));
  fb_.addI(seq); fb_.addU(7); fb_.addU(4000); fb_.addU(75000UL);
  fb_.addU(5000); fb_.addU(32); fb_.addU(4); fb_.addU(1000);
  fb_.send(hal_);
}

void Controller::sendLoaded() {
  loadedPending_ = false;
  fb_.start(PSTR("CGP"));
  fb_.addU(hal_.millis()); fb_.addU(loadedAtMs_);
  fb_.addU(loadedDir_); fb_.addU(loadedEsr_);
  for (uint8_t i = 0; i < CELL_COUNT; i++) fb_.addI(loadedCellMv_[i]);
  fb_.send(hal_);
}

// ---- Main loop -------------------------------------------------------------------

void Controller::poll() {
  now_ = hal_.millis();
  if (!idle()) idleSinceMs_ = now_;
  hal_.watchdogKick();
  serviceProbe(now_);
  // Do this before potentially lengthy UART parsing: a missed deadline must
  // never leave the charging MOSFET energised while RX is processed.
  serviceFirstChargeQuiet(now_);

  for (uint8_t i = 0; i < 64; i++) {  // bounded so RX floods cannot starve sampling
    int c = hal_.rxRead();
    if (c < 0) break;
    handleRxByte((char)c);
  }

  now_ = hal_.millis();
  serviceFirstChargeQuiet(now_);
  uint32_t sinceSample = now_ - lastSampleMs_;
  bool quietSampleAllowed = true;
  // ESR contact settling is observed with both power MOSFETs OFF. Do not use
  // a contact-transition sample as a stable tap measurement.
  if (o_.esrMask && now_ - esrStartMs_ < 60u) quietSampleAllowed = false;
  if ((powerDir_ == DIR_CHARGE || powerDir_ == DIR_DISCHARGE) && powerPhase_ == PP_ON) {
    // The loaded tap values in the 0.1.2 CGX were ~319 mV for cell 3,
    // while the measured cap was ~7.7 mV after switching OFF. During the
    // targeted commissioning sequence, sample only after the off-settle time.
    quietSampleAllowed = !o_.charge && !o_.discharge &&
        now_ - chargeQuietSinceMs_ >= cfg::FIRST_CHARGE_QUIET_MS;
  }
  if ((!m_.present || sinceSample >= cfg::SAMPLE_PERIOD_MS) && quietSampleAllowed) {
    if (m_.present && sinceSample >= 2u * cfg::SAMPLE_PERIOD_MS) loopOverruns_++;
    if (m_.present && sinceSample > cfg::STALE_SAMPLE_MS && armed_) tripNow(TRIP_STALE_SAMPLE);
    acquire(now_);
    if (state_ == ST_SELF_TEST && samplesTaken_ >= cfg::SELF_TEST_SAMPLES) finishSelfTest();
    evaluateSafety();
    if (healthSelfTestPending_) sampleHealthSelfTest();
  } else if (m_.present && sinceSample > cfg::STALE_SAMPLE_MS && armed_) {
    // Also protects a stalled quiet-window cycle: never keep a power-path
    // armed indefinitely without a valid, rested voltage measurement.
    tripNow(TRIP_STALE_SAMPLE);
  }

  runTimers(now_);
  serviceProbe(hal_.millis());
  updateState();

  // Loaded data are transmitted only after both MOSFETs are OFF.
  if (loadedPending_ && !o_.charge && !o_.discharge) sendLoaded();

  if (m_.present && now_ - lastTelemetryMs_ >= cfg::TELEMETRY_PERIOD_MS) {
    lastTelemetryMs_ = now_;
    sendCgt();
    sendCgs();
    // Commissioning power pulses are only 120 ms long.  Never let an extra
    // diagnostic UART frame extend a live MOSFET pulse.
    if (healthLogEnabled_ && !o_.charge && !o_.discharge) sendCgh(-1);
    telSeq_++;
  }
  flushEvents();
}

void Controller::checkFirstChargeLoaded(uint32_t now) {
  // Independent emergency guard for power-ON terminal readings. Normal target
  // and all voltage thresholds are checked with BOTH MOSFETs OFF. Loaded tap
  // inversion is a special *suspicion*, not evidence of stored cell reversal:
  // immediately remove drive, then validate a genuinely rested ADC sample.
  // Only four tap channels and AREF are acquired to minimise MOS-on time.
  uint16_t raw[CELL_COUNT];
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    raw[i] = readAveraged(CELLS[i].tapAdc, cfg::ADC_DISCARD);
  }
  uint16_t bandgap = readAveraged(adc::BANDGAP, cfg::BANDGAP_DISCARD);
  uint8_t fault = TRIP_NONE;
  bool invertedOnLoad = false;
  if (bandgap < cfg::BANDGAP_MIN_RAW || bandgap > cfg::BANDGAP_MAX_RAW) {
    fault = TRIP_AREF_INVALID;
  } else {
    int16_t below = 0;
    for (uint8_t i = 0; i < CELL_COUNT; i++) {
      if (raw[i] >= cfg::ADC_SAT_RAW) { fault = TRIP_ADC_SATURATED; break; }
      int16_t tap = tapMvFromRaw(raw[i], cal_, i);
      if (tap < below - cfg::TAP_INVERSION_TOL_MV) {
        invertedOnLoad = true;
      }
      if (tap - below >= cfg::FIRST_CHARGE_LIVE_CELL_HARD_MV) {
        fault = TRIP_CELL_OV;
        break;
      }
      if (i == CELL_COUNT - 1 && tap >= cfg::FIRST_CHARGE_LIVE_PACK_HARD_MV) {
        fault = TRIP_PACK_OV;
        break;
      }
      below = tap;
    }
  }
  chargeLastLoadedCheckMs_ = now;
  if (fault != TRIP_NONE) {
    // OFF first. Even diagnostic ADC conversion / CGX formatting must not
    // extend a pulse once the emergency trip has been detected.
    o_.charge = 0;
    o_.discharge = 0;
    chargeQuietSinceMs_ = hal_.millis();
    applyOutputs();
    // Keep CGX diagnostic compatibility, with the last *loaded* raw A0..A3.
    for (uint8_t i = 0; i < CELL_COUNT; i++) m_.raw[CELLS[i].tapAdc] = raw[i];
    m_.bandgapRaw = bandgap;
    evaluateMeasurement(m_, cal_);
    queueEvent(PSTR("LIVE_GUARD"), 0, 1, 0, tripName(fault));
    tripNow(fault);
    return;
  }
  if (!invertedOnLoad && healthLogEnabled_ && healthStage_ == 3) {
    int16_t below = 0;
    for (uint8_t i = 0; i < CELL_COUNT; i++) {
      int16_t tap = tapMvFromRaw(raw[i], cal_, i);
      loadedCellMv_[i] = tap - below;
      below = tap;
    }
    loadedAtMs_ = hal_.millis();
    loadedDir_ = powerDir_;
    loadedEsr_ = o_.esrMask;
    loadedPending_ = true;
  }
  if (invertedOnLoad) {
    // Absolutely no additional MOS-on time for UART formatting, diagnostics,
    // or confirmation. The relay is left closed while waiting for the quiet
    // ADC sample, but the power MOSFETs are forcibly OFF immediately.
    const uint8_t direction = powerDir_;
    const uint32_t offAt = hal_.millis();
    o_.charge = 0;
    o_.discharge = 0;
    applyOutputs();
    chargeQuietSinceMs_ = offAt;
    const uint32_t pulseOnMs = offAt - chargeMosOnMs_;
    chargeTotalMosOnMs_ += (uint16_t)pulseOnMs;
    if (direction == DIR_CHARGE) bootMosOnMs_ += pulseOnMs;
    else bootDrainOnMs_ += pulseOnMs;
    loadTapVerifyPending_ = true;
    queueEvent(PSTR("LOAD_TAP_SUSPECT"), 0, 1, 0, PSTR("INVERSION_ONLOAD"));
    sendLoadTapSuspect(now, direction, raw, bandgap);
  }
}

void Controller::sendLoadTapSuspect(uint32_t atMs, uint8_t direction,
                                    const uint16_t raw[CELL_COUNT], uint16_t bandgap) {
  // CGY is an ON-load diagnostic, not the trusted CGT reading and not a trip.
  // CGY,time_ms,direction,raw_A0..A3,tap_mV_A0..A3,bandgap_raw
  fb_.start(PSTR("CGY"));
  fb_.addU(atMs);
  fb_.addU(direction);
  for (uint8_t i = 0; i < CELL_COUNT; i++) fb_.addU(raw[i]);
  for (uint8_t i = 0; i < CELL_COUNT; i++) fb_.addI(tapMvFromRaw(raw[i], cal_, i));
  fb_.addU(bandgap);
  fb_.send(hal_);
}

void Controller::serviceFirstChargeQuiet(uint32_t now) {
  if (state_ == ST_TRIPPED || powerPhase_ != PP_ON) return;
  const bool charging = powerDir_ == DIR_CHARGE && o_.charge;
  const bool draining = powerDir_ == DIR_DISCHARGE && o_.discharge;
  if (!charging && !draining) return;
  uint32_t onMs = now - chargeMosOnMs_;
  if (onMs > cfg::FIRST_CHARGE_OVERRUN_TRIP_MS) {
    // A delayed main loop is a fault, NOT permission for a longer pulse.
    o_.charge = 0;
    o_.discharge = 0;
    chargeQuietSinceMs_ = now;
    applyOutputs();
    tripNow(TRIP_INTERNAL);
    return;
  }
  // Total MOS-on energy budgets cannot be reset by SYNC, OFF or changing a
  // target. Resetting the MCU still resets them; unattended use is forbidden.
  if ((charging && bootMosOnMs_ + onMs >= cfg::RAMP_BOOT_ON_BUDGET_MS) ||
      (draining && bootDrainOnMs_ + onMs >= cfg::DRAIN_BOOT_ON_BUDGET_MS)) {
    if (charging) bootMosOnMs_ += onMs;
    else bootDrainOnMs_ += onMs;
    chargeTotalMosOnMs_ += onMs;
    o_.charge = 0;
    o_.discharge = 0;
    chargeQuietSinceMs_ = now;
    applyOutputs();
    stopPower(PSTR("BUDGET"));
    return;
  }
  if (onMs >= cfg::FIRST_CHARGE_MAX_ON_MS) {
    o_.charge = 0;
    o_.discharge = 0;
    chargeQuietSinceMs_ = now;
    chargeTotalMosOnMs_ += (uint16_t)onMs;
    if (charging) bootMosOnMs_ += onMs;
    else bootDrainOnMs_ += onMs;
    applyOutputs();
    return;
  }
  if (now - chargeLastLoadedCheckMs_ >= cfg::FIRST_CHARGE_LIVE_CHECK_MS) {
    checkFirstChargeLoaded(now);
    // Time spent reading the ADC counts toward the 120 ms MOS-on bound.
    if (o_.charge || o_.discharge) serviceFirstChargeQuiet(hal_.millis());
  }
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
  if (samplesTaken_ < 255) samplesTaken_++;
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
    if (state_ != ST_TRIPPED && armed_ && (m_.vq & VQ_TAP_INVERSION)) {
      if (loadTapVerifyPending_)
        queueEvent(PSTR("LOAD_TAP_VERIFY"), 0, 1, 0, PSTR("REST_INVERTED"));
      tripNow(TRIP_TAP_INVERSION);
    }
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
    if (state_ != ST_TRIPPED && powerDir_ == DIR_CHARGE && hadPrev && arefOk) {
      for (uint8_t i = 0; i < CELL_COUNT; i++) {
        if (prevTap[i] - m_.tapMv[i] > cfg::TAP_STEP_DROP_MV) {
          tripNow(TRIP_TAP_STEP);
          break;
        }
      }
    }
    if (state_ != ST_TRIPPED && powerDir_ == DIR_CHARGE && powerPhase_ == PP_ON && !chargeResponseOk_) {
      if (m_.packMv() - chargeStartPackMv_ >= cfg::CHARGE_RESPONSE_MIN_RISE_MV) {
        chargeResponseOk_ = true;
      } else if (now_ - chargeStartMs_ >= cfg::CHARGE_RESPONSE_WINDOW_MS) {
        tripNow(TRIP_CHARGE_NO_RESPONSE);
      }
    }
    // Every RAMP checks that each cell actually rises; an initially charged
    // cell must not be mistaken for a healthy path that never receives energy.
    if (state_ != ST_TRIPPED && powerDir_ == DIR_CHARGE && powerPhase_ == PP_ON) {
      for (uint8_t i = 0; i < CELL_COUNT; i++) {
        if (m_.tempQ[i] != TQ_VALID) {
          tripNow(TRIP_TEMP_SENSOR_FAULT);
          break;
        }
        if (now_ - chargeStartMs_ >= cfg::STAGE_CELL_RISE_CHECK_MS &&
            m_.cellMv[i] - chargeStartCellMv_[i] < cfg::STAGE_CELL_MIN_RISE_MV) {
          tripNow(TRIP_CHARGE_NO_RESPONSE);
          break;
        }
      }
    }
    if (state_ != ST_TRIPPED && powerDir_ == DIR_DISCHARGE && powerPhase_ == PP_ON &&
        now_ - dischargeStartMs_ >= cfg::DRAIN_CELL_FALL_CHECK_MS) {
      for (uint8_t i = 0; i < CELL_COUNT; i++) {
        if (dischargeStartCellMv_[i] - m_.cellMv[i] < cfg::DRAIN_CELL_MIN_FALL_MV) {
          tripNow(TRIP_DISCHARGE_NO_RESPONSE);
          break;
        }
      }
    }
    if (state_ != ST_TRIPPED &&
        (powerDir_ == DIR_CHARGE || powerDir_ == DIR_DISCHARGE) && powerPhase_ == PP_ON) {
      int16_t low = m_.cellMv[0];
      int16_t high = m_.cellMv[0];
      for (uint8_t i = 1; i < CELL_COUNT; i++) {
        if (m_.cellMv[i] < low) low = m_.cellMv[i];
        if (m_.cellMv[i] > high) high = m_.cellMv[i];
      }
      if (high - low > cfg::RAMP_MAX_SPREAD_MV) tripNow(TRIP_CELL_IMBALANCE);
      if (state_ != ST_TRIPPED && powerDir_ == DIR_CHARGE &&
          low >= rampNextCheckpointMv_) {
        // Send checkpoints only after ALL four rested cell measurements reach
        // the milestone; the Pi also checks the post-relay settled values.
        queueEvent(PSTR("CHECKPOINT"), 0, rampNextCheckpointMv_, low, PSTR("MIN_CELL_MV"));
        rampNextCheckpointMv_ += cfg::RAMP_CHECKPOINT_STEP_MV;
      }
    }
  }
  if (state_ == ST_TRIPPED) return;

  if (loadTapVerifyPending_) {
    // Only reached on a fresh, MOS-OFF, >=80ms-rested acquisition. A real
    // inversion/AREF/ADC/high-voltage fault has already latched above. Even
    // if this sample is normal, DO NOT auto-restart: abort this stage,
    // disarm, and require explicit review/ARM for any later operation.
    loadTapVerifyPending_ = false;
    if (!m_.voltageOk()) {
      tripNow(TRIP_INTERNAL);
      return;
    }
    queueEvent(PSTR("LOAD_TAP_VERIFY"), 0, 1, 0, PSTR("REST_OK"));
    stopPower(PSTR("LOAD_TAP_UNSTABLE"));
    return;
  }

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
    if (powerDir_ == DIR_CHARGE && rampTargetMv_ > 0) {
      for (uint8_t i = 0; i < CELL_COUNT; i++) {
        if (m_.cellMv[i] >= rampTargetMv_) {
          stopPower(PSTR("TARGET"));
          break;
        }
      }
    }
  } else if (powerDir_ == DIR_DISCHARGE) {
    if (m_.packMv() <= cfg::PACK_DISCHARGE_STOP_MV) {
      stopPower(PSTR("PACK_FLOOR"));
    } else {
      for (uint8_t i = 0; i < CELL_COUNT; i++) {
        if (m_.cellMv[i] <= cfg::CELL_DISCHARGE_STOP_MV) {
          stopPower(PSTR("CELL_FLOOR"));
          break;
        }
        if (drainTargetMv_ > 0 && m_.cellMv[i] <= drainTargetMv_) {
          stopPower(PSTR("DRAIN_TARGET"));
          break;
        }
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
  if (healthSelfTestPending_ &&
      now - healthSelfTestStartMs_ >= cfg::HEALTH_SELF_TEST_TIMEOUT_MS)
    completeHealthSelfTest(true);
  if (armed_ && (!hbValid_ || now - lastHeartbeatMs_ >= cfg::HEARTBEAT_TIMEOUT_MS)) {
    tripNow(TRIP_HEARTBEAT_TIMEOUT);
    return;
  }

  // Power path sequencer: relay closes before the MOSFET, MOSFET opens before the relay.
  if (powerPhase_ == PP_CLOSING && now - powerPhaseMs_ >= cfg::RELAY_SETTLE_MS) {
    powerPhase_ = PP_ON;
    if (powerDir_ == DIR_CHARGE) {
      // The relay is closed but MOS stays OFF until a NEW, rested ADC sample
      // passes the normal safety checks. Never energise on a stale sample.
      o_.charge = 0;
      chargePulseSampleMs_ = lastSampleMs_;
      chargeQuietSinceMs_ = now;
      chargeTotalMosOnMs_ = 0;
      chargePulseCount_ = 0;
      chargeStartMs_ = now;
      chargeStartPackMv_ = m_.packMv();
      for (uint8_t i = 0; i < CELL_COUNT; i++) chargeStartCellMv_[i] = m_.cellMv[i];
      chargeResponseOk_ = chargeStartPackMv_ >= cfg::CHARGE_RESPONSE_BELOW_MV;
      queueEvent(PSTR("CHARGE_START"), 0, 1, 1, PSTR("HOST"));
    } else if (powerDir_ == DIR_DISCHARGE) {
      // Discharging also has an ESR voltage sag: do not infer stored charge
      // from an on-load ADC sample. Use the same 120/80ms quiet-pulse policy.
      o_.discharge = 0;
      chargePulseSampleMs_ = lastSampleMs_;
      chargeQuietSinceMs_ = now;
      chargeTotalMosOnMs_ = 0;
      chargePulseCount_ = 0;
      for (uint8_t i = 0; i < CELL_COUNT; i++) dischargeStartCellMv_[i] = m_.cellMv[i];
      dischargeStartMs_ = now;
      queueEvent(PSTR("DRAIN_START"), 0, 1, 1, PSTR("HOST"));
    }
    applyOutputs();
  } else if (powerPhase_ == PP_OPENING && now - powerPhaseMs_ >= cfg::RELAY_SETTLE_MS) {
    powerPhase_ = PP_IDLE;
    o_.relay = 0;
    queueEvent(PSTR("RELAY_OFF"), 0, 0, 0, PSTR("SEQUENCER"));
    applyOutputs();
  }

  if (powerDir_ == DIR_CHARGE && powerPhase_ == PP_ON &&
      now - chargeStartMs_ >= cfg::CHARGE_MAX_MS) stopPower(PSTR("TIMEOUT"));
  if (powerDir_ == DIR_DISCHARGE && powerPhase_ == PP_ON &&
      now - dischargeStartMs_ >= cfg::DISCHARGE_MAX_MS) stopPower(PSTR("TIMEOUT"));
  // Charge and drain both require independent bounded MOS pulses with a new
  // rested ADC sample between pulses; no continuous-on discharge mode.
  const bool activeCharge = powerDir_ == DIR_CHARGE &&
      now - chargeStartMs_ < cfg::CHARGE_MAX_MS - cfg::FIRST_CHARGE_MAX_ON_MS &&
      bootMosOnMs_ < cfg::RAMP_BOOT_ON_BUDGET_MS;
  const bool activeDrain = powerDir_ == DIR_DISCHARGE &&
      now - dischargeStartMs_ < cfg::DISCHARGE_MAX_MS - cfg::FIRST_CHARGE_MAX_ON_MS &&
      bootDrainOnMs_ < cfg::DRAIN_BOOT_ON_BUDGET_MS;
  if (state_ != ST_TRIPPED && armed_ && (activeCharge || activeDrain) && powerPhase_ == PP_ON &&
      !loadTapVerifyPending_ && !o_.charge && !o_.discharge &&
      lastSampleMs_ != chargePulseSampleMs_ &&
      now - lastSampleMs_ <= 25u && now - chargeQuietSinceMs_ >= cfg::FIRST_CHARGE_QUIET_MS &&
      (activeCharge || activeDrain)) {
    chargePulseSampleMs_ = lastSampleMs_;
    chargeMosOnMs_ = now;
    chargeLastLoadedCheckMs_ = now;
    chargePulseCount_++;
    if (activeCharge) o_.charge = 1;
    else o_.discharge = 1;
    applyOutputs();
  }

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
  // READY permits read-only diagnostics and safe session renewal. Permission
  // bits and session budgets are checked on the actual start commands.
  if (!m_.voltageOk() ||
      m_.packMv() > cfg::STAGE_START_PACK_MAX_MV ||
      m_.packMv() < cfg::STAGE_START_PACK_MIN_MV) return ST_LOCKED;
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    if (m_.tempQ[i] != TQ_VALID ||
        m_.cellMv[i] < cfg::STAGE_START_CELL_MIN_MV ||
        m_.cellMv[i] > cfg::STAGE_START_CELL_MAX_MV) return ST_LOCKED;
  }
  return ST_READY;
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
  // Acknowledging a trip must not revive an earlier experiment session.
  session_ = 0;
  healthSelfTestFailed_ = true;
  queueEvent(PSTR("TRIP"), 0, 0, 0, tripName(code));
  if (healthSelfTestPending_) {
    healthSelfTestPending_ = false;
    healthSelfTestFailed_ = true;
    queueEvent(PSTR("SELF_TEST"), 0, HF_ADC_UNSTABLE, 0, PSTR("ABORT_TRIP"));
  }
  allOff(PSTR("TRIP"));
  if (armed_) {
    armed_ = false;
    queueEvent(PSTR("DISARM"), 0, 0, 0, PSTR("TRIP"));
  }
  trip_ = code;
  setState(ST_TRIPPED);

  // Capture the measurement that CAUSED the trip, rather than the next 1 Hz
  // telemetry measurement after the charge path has already switched off.
  // The MOSFET/relay have already been commanded safe by allOff() above:
  // UART output must NEVER delay that shutdown.
  // CGX: time_ms,trip_code,raw_A0..A3,tap_mV_A0..A3,bandgap_raw,vq
  fb_.start(PSTR("CGX"));
  fb_.addU(now_);
  fb_.addU(code);
  for (uint8_t i = 0; i < CELL_COUNT; i++) fb_.addU(m_.raw[CELLS[i].tapAdc]);
  for (uint8_t i = 0; i < CELL_COUNT; i++) fb_.addI(m_.tapMv[i]);
  fb_.addU(m_.bandgapRaw);
  fb_.addU(m_.vq);
  fb_.send(hal_);
}

// ---- Outputs -----------------------------------------------------------------------

void Controller::allOff(PStr reason) {
  if (!idle()) idleSinceMs_ = now_;
  if (powerDir_ != DIR_NONE) stopPower(reason);
  for (uint8_t i = 0; i < CELL_COUNT; i++)
    for (uint8_t k = 1; k <= 3; k++)
      if (featureOn(k, i)) stopFeature(k, i, reason);
  if (o_.benchChannel != BENCH_NONE) stopBench(reason);
  if (o_.relay) queueEvent(PSTR("RELAY_OFF"), 0, 0, 0, reason);
  clearOutputs(o_);
  powerPhase_ = PP_IDLE;
  powerDir_ = DIR_NONE;
  out_.forceSafe();
  loadedPending_ = false;
  if (probeKind_)
    queueEvent(PSTR("PROBE_STOP"), probeCell_, probeKind_, 0, reason);
  probeKind_ = 0;
}

void Controller::stopPower(PStr reason) {
  if (powerDir_ == DIR_NONE) return;
  loadTapVerifyPending_ = false;
  if (powerDir_ == DIR_CHARGE) {
    if (o_.charge) {
      uint32_t onMs = now_ - chargeMosOnMs_;
      chargeTotalMosOnMs_ += onMs;
      bootMosOnMs_ += onMs;
    }
    o_.charge = 0;
    queueEvent(PSTR("CHARGE_STOP"), 0, 1, 0, reason);
    queueEvent(PSTR("PULSE_TOTAL"), 0, chargePulseCount_,
               (int16_t)chargeTotalMosOnMs_, PSTR("ON_MS"));
  }
  if (powerDir_ == DIR_DISCHARGE) {
    if (o_.discharge) {
      uint32_t onMs = now_ - chargeMosOnMs_;
      chargeTotalMosOnMs_ += onMs;
      bootDrainOnMs_ += onMs;
    }
    o_.discharge = 0;
    queueEvent(PSTR("DRAIN_STOP"), 0, 1, 0, reason);
    queueEvent(PSTR("PULSE_TOTAL"), 0, chargePulseCount_,
               (int16_t)chargeTotalMosOnMs_, PSTR("DRAIN_ON_MS"));
  }
  lastPowerDir_ = powerDir_;
  lastPowerOffMs_ = now_;
  powerOffValid_ = true;
  powerDir_ = DIR_NONE;
  // Every completed stage disarms. A NEW ARM and explicit RAMP/DRAIN command
  // are mandatory; no automatic retry or automatic direction reversal.
  armed_ = false;
  hbValid_ = false;
  // Relay opens only after the MOSFET is off and the settle time elapsed.
  if (o_.relay) {
    powerPhase_ = PP_OPENING;
    powerPhaseMs_ = now_;
  } else {
    powerPhase_ = PP_IDLE;
  }
  applyOutputs();
}

void Controller::stopFeature(uint8_t kind, uint8_t idx, PStr reason) {
  uint8_t bit = (uint8_t)(1u << idx);
  int16_t was = 1;
  if (kind == 1) o_.esrMask &= (uint8_t)~bit;
  else if (kind == 2) o_.leakMask &= (uint8_t)~bit;
  else { was = o_.heat[idx]; o_.heat[idx] = 0; }
  queueEvent(kind == 1 ? PSTR("ESR_STOP") : kind == 2 ? PSTR("LEAK_STOP") : PSTR("HEAT_STOP"),
             (uint8_t)(idx + 1), was, 0, reason);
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
    case CMD_CAPS: sendCaps(c.seq); break;
    case CMD_FLAGS:
    case CMD_CONF:
    case CMD_SAVE:
    case CMD_DEFAULTS:
    case CMD_SESSION: sendRuntime(c.seq); break;
    case CMD_DIAG:
    case CMD_HLOG:
    case CMD_HMARK: sendCgh(c.seq); break;
    default: break;
  }
}

Controller::Result Controller::execute(const Command& c) {
  Result ok = {true, PSTR("NONE")};
  switch (c.type) {
    case CMD_SYNC:
      allOff(PSTR("SYNC"));
      if (healthSelfTestPending_) {
        healthSelfTestPending_ = false;
        healthSelfTestFailed_ = true;
        queueEvent(PSTR("SELF_TEST"), 0, HF_ADC_UNSTABLE, 0, PSTR("ABORT_SYNC"));
      }
      healthStage_ = 0;
      healthLogEnabled_ = false;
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
    case CMD_DIAG:
    case CMD_CAPS:
    case CMD_FLAGS:
      return ok;
    case CMD_CONF:
    case CMD_SAVE:
    case CMD_DEFAULTS:
    case CMD_SESSION: return cmdRuntime(c);
    case CMD_PTEST: return cmdProbe((uint8_t)c.arg[0], (uint8_t)c.arg[1]);
    case CMD_SELFTEST: return cmdHealthSelfTest();
    case CMD_HLOG: return cmdHealthLog(c.arg[0] != 0);
    case CMD_HMARK: return cmdHealthMark((uint8_t)c.arg[0]);
    case CMD_ARM: return cmdArm();
    case CMD_OFF: return cmdOff(PSTR("OFF"));
    case CMD_TRIP:
      tripNow(TRIP_HOST_TRIP);
      return ok;
    case CMD_RESET: return cmdReset();
    case CMD_CHARGE:
      if (c.arg[0]) return {false, PSTR("USE_RAMP")};
      return cmdPower(DIR_CHARGE, false);
    case CMD_DISCHARGE:
      if (c.arg[0]) return {false, PSTR("USE_DRAIN")};
      return cmdPower(DIR_DISCHARGE, false);
    case CMD_RAMP: return cmdRamp((uint16_t)c.arg[0]);
    case CMD_DRAIN: return cmdDrain((uint16_t)c.arg[0]);
    case CMD_ESR: return cmdFeature(1, (uint8_t)c.arg[0], (uint8_t)c.arg[1]);
    case CMD_LEAK: return cmdFeature(2, (uint8_t)c.arg[0], (uint8_t)c.arg[1]);
    case CMD_HEAT: return cmdFeature(3, (uint8_t)c.arg[0], (uint8_t)c.arg[1]);
    case CMD_BENCH: break;
    case CMD_NONE: break;
  }
  Result bad = {false, PSTR("UNKNOWN_CMD")};
  return bad;
}

Controller::Result Controller::checkActuationAllowed(bool gateOpen) const {
  Result r = {false, PSTR("NONE")};
  if (state_ == ST_TRIPPED) r.text = PSTR("TRIPPED");
  else if (!armed_) r.text = PSTR("NOT_ARMED");
  else if (!gateOpen) r.text = PSTR("FEATURE_DISABLED");
  else if (runtime_.stored != 1) r.text = PSTR("CONFIG_UNSAVED");
  else if (!m_.voltageOk()) r.text = PSTR("MEAS_INVALID");
  else if (tempSensorFault()) r.text = PSTR("TEMP_INVALID");
  else r.ok = true;
  return r;
}

Controller::Result Controller::cmdArm() {
  Result r = {false, PSTR("NONE")};
  if (state_ == ST_TRIPPED) { r.text = PSTR("TRIPPED"); return r; }
  if (healthSelfTestPending_) { r.text = PSTR("SELFTEST_BUSY"); return r; }
  if (healthSelfTestFailed_) { r.text = PSTR("SELFTEST_FAILED"); return r; }
  if (runtime_.stored != 1) { r.text = PSTR("CONFIG_UNSAVED"); return r; }
  if (!runtime_.value[RK_ENABLED]) { r.text = PSTR("FEATURE_DISABLED"); return r; }
  if (!session_) { r.text = PSTR("NO_SESSION"); return r; }
  if (armed_) { r.ok = true; r.text = PSTR("ALREADY"); return r; }
  if (!m_.voltageOk()) { r.text = PSTR("MEAS_INVALID"); return r; }
  if (powerDir_ != DIR_NONE || powerPhase_ != PP_IDLE || o_.relay) {
    r.text = PSTR("WAIT_RELAY"); return r;
  }
  if (state_ == ST_LOCKED) { r.text = PSTR("LIMIT"); return r; }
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
  if (healthSelfTestPending_) {
    healthSelfTestPending_ = false;
    healthSelfTestFailed_ = true;
    queueEvent(PSTR("SELF_TEST"), 0, HF_ADC_UNSTABLE, 0, PSTR("ABORT_OFF"));
  }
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
  resetAcknowledged_ = true;  // original MCUSR flags remain in telemetry
  queueEvent(PSTR("RESET"), 0, 1, 1, PSTR("HOST"));
  setState(desiredState());  // READY or LOCKED; RESET never re-arms
  return r;
}

Controller::Result Controller::cmdRamp(uint16_t cellTargetMv) {
  Result r = {false, PSTR("NONE")};
  if (cellTargetMv < cfg::RAMP_TARGET_MIN_MV || cellTargetMv > cfg::RAMP_TARGET_MAX_MV) {
    r.text = PSTR("BAD_ARGS"); return r;
  }
  if (powerDir_ != DIR_NONE || powerPhase_ != PP_IDLE || o_.relay) {
    r.text = PSTR("CONFLICT"); return r;
  }
  if (!armed_) { r.text = PSTR("NOT_ARMED"); return r; }
  if (m_.packMv() >= (int16_t)(4 * cellTargetMv)) {
    r.text = PSTR("LIMIT"); return r;
  }
  int16_t low = m_.cellMv[0];
  int16_t high = low;
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    if (m_.cellMv[i] >= (int16_t)cellTargetMv) { r.text = PSTR("LIMIT"); return r; }
    if (m_.cellMv[i] < low) low = m_.cellMv[i];
    if (m_.cellMv[i] > high) high = m_.cellMv[i];
  }
  if (high - low > cfg::RAMP_MAX_SPREAD_MV) {
    r.text = PSTR("IMBALANCE"); return r;
  }
  rampTargetMv_ = (int16_t)cellTargetMv;
  rampNextCheckpointMv_ =
      (int16_t)(((low / cfg::RAMP_CHECKPOINT_STEP_MV) + 1) * cfg::RAMP_CHECKPOINT_STEP_MV);
  r = cmdPower(DIR_CHARGE, true);
  if (r.ok) queueEvent(PSTR("RAMP_TARGET"), 0, (int16_t)cellTargetMv, 0, PSTR("MV_PER_CELL"));
  else rampTargetMv_ = 0;
  return r;
}

Controller::Result Controller::cmdDrain(uint16_t cellTargetMv) {
  Result r = {false, PSTR("NONE")};
  if (cellTargetMv < cfg::DRAIN_TARGET_MIN_MV || cellTargetMv > cfg::DRAIN_TARGET_MAX_MV) {
    r.text = PSTR("BAD_ARGS"); return r;
  }
  if (powerDir_ != DIR_NONE || powerPhase_ != PP_IDLE || o_.relay) {
    r.text = PSTR("CONFLICT"); return r;
  }
  if (!armed_) { r.text = PSTR("NOT_ARMED"); return r; }
  int16_t low = m_.cellMv[0];
  int16_t high = low;
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    if (m_.cellMv[i] <= (int16_t)cellTargetMv) { r.text = PSTR("LIMIT"); return r; }
    if (m_.cellMv[i] < low) low = m_.cellMv[i];
    if (m_.cellMv[i] > high) high = m_.cellMv[i];
  }
  if (high - low > cfg::RAMP_MAX_SPREAD_MV) {
    r.text = PSTR("IMBALANCE"); return r;
  }
  drainTargetMv_ = (int16_t)cellTargetMv;
  r = cmdPower(DIR_DISCHARGE, true);
  if (r.ok) queueEvent(PSTR("DRAIN_TARGET_SET"), 0, (int16_t)cellTargetMv, 0, PSTR("MV_PER_CELL"));
  else drainTargetMv_ = 0;
  return r;
}

Controller::Result Controller::cmdPower(uint8_t dir, bool on) {
  Result r = {true, PSTR("NONE")};
  if (!on) {
    if (powerDir_ == dir) stopPower(PSTR("HOST"));
    else r.text = PSTR("ALREADY");
    return r;
  }
  // DRAIN may load the pack under ESR/LEAK/HEAT (a PTEST probe: ESR only);
  // RAMP never runs with any of them.
  if ((probeKind_ && probeKind_ != 1) ||
      ((probeKind_ || o_.esrMask || o_.leakMask || featureCount(3)) && dir != DIR_DISCHARGE))
    return {false, PSTR("CONFLICT")};
  if (o_.esrMask && now_ - esrStartMs_ < 200u)
    return {false, PSTR("DEADTIME")};
  if ((dir != DIR_CHARGE && dir != DIR_DISCHARGE) ||
      (dir == DIR_CHARGE && (rampTargetMv_ == 0 ||
                            bootMosOnMs_ >= cfg::RAMP_BOOT_ON_BUDGET_MS)) ||
      (dir == DIR_DISCHARGE && (drainTargetMv_ == 0 ||
                               bootDrainOnMs_ >= cfg::DRAIN_BOOT_ON_BUDGET_MS))) {
    r.ok = false;
    r.text = PSTR("BUDGET");
    return r;
  }
  // Only explicitly targeted, pulse-controlled RAMP and DRAIN are permitted.
  // The runtime POWER permission never disables any electrical protection.
  r = checkActuationAllowed((runtime_.value[RK_ENABLED] & 1u) != 0);
  if (r.ok) {
    if (m_.packMv() > cfg::STAGE_START_PACK_MAX_MV ||
        m_.packMv() < cfg::STAGE_START_PACK_MIN_MV) {
      r.ok = false;
      r.text = PSTR("LIMIT");
    }
    for (uint8_t i = 0; i < CELL_COUNT; i++) {
      if (m_.tempQ[i] != TQ_VALID ||
          m_.cellMv[i] < cfg::STAGE_START_CELL_MIN_MV ||
          m_.cellMv[i] > cfg::STAGE_START_CELL_MAX_MV) {
        r.ok = false;
        r.text = PSTR("MEAS_INVALID");
        break;
      }
    }
  }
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
    if (m_.packMv() <= cfg::PACK_DISCHARGE_STOP_MV) {
      r.text = PSTR("LIMIT"); return r;
    }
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
  lockMask = (uint8_t)(~runtime_.value[RK_ENABLED] & 15u);
  if (!m_.voltageOk()) lockMask |= 1u << 4;
  if (!synced_) lockMask |= 1u << 5;
  if (tempSensorFault()) lockMask |= 1u << 6;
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
  fb_.addU((runtime_.value[RK_ENABLED] << 10) |
           (runtime_.value[RK_DECLARED] << 1) | (gates_.hostSimBuild ? 512u : 0));
  fb_.send(hal_);
}

void Controller::sendCgh(int32_t replySeq) {
  // A saved quiet-interval ADC snapshot, not a loaded waveform.  Avoid an
  // additional serial burst while either commissioning power MOSFET is ON.
  if (o_.charge || o_.discharge) return;
  // CGH v1: seq(-1=periodic),ms,stage,raw_A0..A7,tap_1..4_mV,
  // bandgap,vq,tempQ,trip,state,relay,charge,drain,esrMask,leakMask,
  // heatMask,selftestPending,selftestFailed.  CGT supplies cell mV and temp C.
  uint8_t heatMask = 0;
  for (uint8_t i = 0; i < CELL_COUNT; i++)
    if (o_.heat[i]) heatMask |= 1u << i;
  fb_.start(PSTR("CGH"));
  fb_.addI(replySeq);
  fb_.addU(now_);
  fb_.addU(healthStage_);
  for (uint8_t i = 0; i < adc::CHANNELS; i++) fb_.addU(m_.raw[i]);
  for (uint8_t i = 0; i < CELL_COUNT; i++) fb_.addI(m_.tapMv[i]);
  fb_.addU(m_.bandgapRaw);
  fb_.addU(m_.present ? m_.vq : (uint8_t)VQ_STALE);
  fb_.addU(m_.tempQualityMask());
  fb_.addU(trip_);
  fb_.addU(state_);
  fb_.addU(o_.relay ? 1 : 0);
  fb_.addU(o_.charge ? 1 : 0);
  fb_.addU(o_.discharge ? 1 : 0);
  fb_.addU(o_.esrMask);
  fb_.addU(o_.leakMask);
  fb_.addU(heatMask);
  fb_.addU(healthSelfTestPending_ ? 1 : 0);
  fb_.addU(healthSelfTestFailed_ ? 1 : 0);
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
