// Command-targeted, quiet-pulse RAMP commissioning firmware for CellGuard.
// Load ONCE and control multiple bounded stages from the Pi. Not for
// unattended or full-rated-voltage charging; see README_RUNTIME_RAMP.md.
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
