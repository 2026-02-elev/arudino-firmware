// CellGuard 4-cell supercapacitor fault-emulation rig - Arduino Nano firmware
// Author / implementer: Yongho Ahn <nanhosoft@gmail.com>
//
// Target: Arduino Nano (ATmega328P, 16 MHz). See README.md for build commands.
//
// What this firmware does
//   * 5 Hz measurement of A0..A7 against the external 2.5 V REF3025, cell
//     voltages from cumulative taps, NTC quality flags, AREF sanity check.
//   * Local, Pi-independent protection: voltage/temperature limits, heartbeat
//     timeout, watchdog, fail-closed state machine (cg_controller.*).
//   * UART protocol v1.0 (docs/uart_protocol.md) at 115200 8N1.
//
// What it does NOT do
//   * It does not measure pack current (that is the Pi's external INA219).
//   * It does not prove that any relay contact, MOSFET or heater actually
//     switched - every reported output is a COMMANDED state.
//   * It is not an approval for unattended charging, fault injection or heater
//     operation. All actuators stay locked until hardware_verification.h is
//     filled in by a person after the bench checks.
#include "cg_config.h"
#include "cg_controller.h"
#include "cg_hal_avr.h"
#include "cg_measure.h"

static cg::AvrHal hal;
static cg::Gates gates;
static cg::Calibration calibration;
static cg::Controller* controller = nullptr;

void setup() {
  // Pins were already forced safe in .init3 (cg_hal_avr.cpp).
  hal.begin();
  cg::compiledGates(gates);
  cg::activeCalibration(calibration);
  static cg::Controller instance(hal, gates, calibration);
  controller = &instance;
  controller->begin(hal.resetFlags());
  hal.watchdogStart();
}

void loop() { controller->poll(); }
