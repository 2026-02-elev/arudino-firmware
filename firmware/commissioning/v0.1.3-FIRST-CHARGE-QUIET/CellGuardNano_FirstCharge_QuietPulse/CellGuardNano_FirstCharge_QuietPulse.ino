// Isolated, one-shot, QUIET-PULSE low-voltage commissioning firmware for CellGuard.
// Do not use for the final application; see README_FIRST_CHARGE.md.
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
