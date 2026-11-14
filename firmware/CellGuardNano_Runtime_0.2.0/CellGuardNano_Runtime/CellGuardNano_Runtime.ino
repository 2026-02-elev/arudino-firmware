// CellGuard 0.1.9: runtime permissions, profiles and recorded checks in EEPROM.
// All starts remain explicit. Every boot forces all outputs OFF and requires a
// fresh self-test and SESSION before ARM. Power remains pulse-controlled.
#include "cg_config.h"
#include "cg_controller.h"
#include "cg_hal_avr.h"
#include "cg_measure.h"

static cg::AvrHal hal;
static cg::Gates gates;
static cg::Calibration calibration;
static cg::Controller* controller = nullptr;

void setup() {
  hal.begin();
  cg::compiledGates(gates);
  cg::activeCalibration(calibration);
  static cg::Controller instance(hal, gates, calibration);
  controller = &instance;
  controller->begin(hal.resetFlags());
  hal.watchdogStart();
}

void loop() { controller->poll(); }
