// Host-only fault-injection tests for 0.1.4 STAGE-2-QUIET-RAMP.
// NOT equivalent to compiling the AVR sketch or validation on real hardware.
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <string>

#include "../CellGuardNano_Stage2_QuietRamp/cg_controller.h"
#include "../CellGuardNano_Stage2_QuietRamp/cg_crc16.h"
#include "../CellGuardNano_Stage2_QuietRamp/calibration.h"
#include "../CellGuardNano_Stage2_QuietRamp/pinmap.h"

class FakeHal : public cg::Hal {
 public:
  uint32_t now = 0;
  bool relay = false;
  bool charging = false;
  bool discharge = false;
  bool relayOpenedWhileCharging = false;
  bool ntcWhileCharging = false;
  bool currentFlows = true;
  uint16_t bandgap = 275;
  uint16_t ntcRaw = 624;
  double storedMv[4] = {67, 75, 76, 75};  // actual post-0.1.3 readings
  bool cellCharges[4] = {true, true, true, true};
  // Recreate the 0.1.2 faulty trip: large apparent on-load cell #3 voltage,
  // but only a few millivolts held across the supercapacitor after power OFF.
  double loadedExtraMv[4] = {42, 100, 319, 100};
  uint32_t lastChargeOnMs = 0;
  uint32_t largestOnMs = 0;
  uint32_t totalOnMs = 0;
  uint16_t pulseCount = 0;
  uint16_t loadedReads = 0;
  std::string tx;
  std::string rx;

  uint32_t millis() override { return now; }
  void pinWrite(uint8_t pin, uint8_t level) override {
    if (pin == cg::pin::CHARGE_PMOS) {
      bool next = level == 0;
      if (next && !charging) {
        assert(relay);
        lastChargeOnMs = now;
        pulseCount++;
      }
      if (!next && charging) {
        uint32_t width = now - lastChargeOnMs;
        if (width > largestOnMs) largestOnMs = width;
        totalOnMs += width;
      }
      charging = next;
    }
    if (pin == cg::pin::PACK_RELAY) {
      if (level == 0 && charging) relayOpenedWhileCharging = true;
      relay = level != 0;
    }
    if (pin == cg::pin::DISCHARGE_NMOS) discharge = level != 0;
  }
  void pwmWrite(uint8_t, uint8_t) override {}
  uint16_t adcConvert(uint8_t channel) override {
    if (channel == cg::adc::BANDGAP) return bandgap;
    if (channel < 4) {
      double mv = 0;
      for (uint8_t i = 0; i <= channel; ++i) {
        mv += storedMv[i] + (charging ? loadedExtraMv[i] : 0);
      }
      if (charging) loadedReads++;
      double raw = mv * 43000.0 / 90000.0 * 1023.0 / 4096.0;
      if (raw < 0) raw = 0;
      if (raw > 1023) raw = 1023;
      return (uint16_t)lround(raw);
    }
    if (channel < 8) {
      if (charging) ntcWhileCharging = true;  // full measurement must be OFF
      return ntcRaw;
    }
    return 0;
  }
  int rxRead() override {
    if (rx.empty()) return -1;
    int c = (unsigned char)rx.front();
    rx.erase(0, 1);
    return c;
  }
  void txWrite(const char* data, size_t len) override { tx.append(data, len); }
  void watchdogKick() override {}
  uint16_t freeRam() override { return 700; }

  void step(cg::Controller& c, uint16_t ms = 5) {
    if (charging && relay && currentFlows) {
      double pack = storedMv[0] + storedMv[1] + storedMv[2] + storedMv[3];
      double currentMa = (5260.0 - pack) / 22.0;
      if (currentMa < 0) currentMa = 0;
      for (uint8_t i = 0; i < 4; ++i)
        if (cellCharges[i]) storedMv[i] += currentMa * ms / 5000.0;
    }
    now += ms;
    c.poll();
  }
  void run(cg::Controller& c, uint16_t durationMs, uint16_t stepMs = 5) {
    for (uint16_t i = 0; i < durationMs / stepMs; ++i) step(c, stepMs);
  }
  void send(cg::Controller& c, uint16_t seq, const char* command) {
    char payload[65];
    snprintf(payload, sizeof(payload), "CGC,%u,%s", seq, command);
    uint16_t crc = cg::crc16(payload, strlen(payload));
    char frame[90];
    snprintf(frame, sizeof(frame), "$%s*%04X\n", payload, crc);
    rx.append(frame);
    c.poll();
  }
};

static void bootAndCharge(cg::Controller& c, FakeHal& h) {
  c.begin(cg::RESET_POWER_ON);
  h.run(c, 450);
  assert(c.state() == cg::ST_READY);
  h.send(c, 1, "SYNC");
  h.send(c, 2, "ARM");
  assert(c.armed());
  h.send(c, 3, "CHARGE,1");
  assert(h.relay && !h.charging);
  assert(c.state() == cg::ST_ACTIVE);
}

static void safeOff(const cg::Controller& c, const FakeHal& h) {
  assert(!h.charging && !h.discharge && !h.relay);
  assert(!h.relayOpenedWhileCharging);
  assert(!c.armed());
}

int main() {
  cg::Calibration cal;
  cg::activeCalibration(cal);
  cg::Gates gates;
  cg::compiledGates(gates);
  assert(cg::cfg::CHARGE_MAX_MS == 4500);
  assert(cg::cfg::CHARGE_MAX_MS + cg::cfg::RELAY_SETTLE_MS < cg::cfg::HEARTBEAT_TIMEOUT_MS);
  assert(cg::cfg::CELL_CHARGE_STOP_MV == 200);
  assert(cg::cfg::CELL_TRIP_MV == 280);
  assert(cg::cfg::PACK_TRIP_MV == 900);
  assert(!gates.powerUnlocked());  // normal sketch's verification gate untouched

  {
    FakeHal h;
    cg::Controller c(h, gates, cal);
    bootAndCharge(c, h);
    h.run(c, 5600);
    assert(c.trip() == cg::TRIP_NONE);
    assert(c.state() == cg::ST_LOCKED);
    safeOff(c, h);
    assert(h.pulseCount >= 12 && h.pulseCount <= 23);
    assert(h.loadedReads > 0 && !h.ntcWhileCharging);
    assert(h.largestOnMs <= cg::cfg::FIRST_CHARGE_MAX_ON_MS + 5);
    for (uint8_t i = 0; i < 4; ++i) {
      assert(h.storedMv[i] >= 100 && h.storedMv[i] <= 210);
    }
    assert(h.tx.find("PULSE_TOTAL") != std::string::npos);
    h.send(c, 4, "ARM");
    h.send(c, 5, "CHARGE,1");
    safeOff(c, h);
    assert(c.state() == cg::ST_LOCKED);
  }
  {
    // Commands for unverified outputs stay locked, exactly as in 0.1.2.
    FakeHal h;
    cg::Controller c(h, gates, cal);
    c.begin(cg::RESET_POWER_ON);
    h.run(c, 450);
    h.send(c, 1, "SYNC");
    h.send(c, 2, "ARM");
    h.send(c, 3, "DISCHARGE,1");
    h.send(c, 4, "HEAT,1,20");
    h.send(c, 5, "ESR,1,1");
    assert(h.tx.find("HARDWARE_LOCKED") != std::string::npos);
    assert(!h.relay && !h.charging && !h.discharge);
    h.send(c, 6, "OFF");
    safeOff(c, h);
  }
  {
    // Rested 280 mV trip must remain fully effective during quiet gaps.
    FakeHal h;
    cg::Controller c(h, gates, cal);
    bootAndCharge(c, h);
    h.run(c, 700);
    h.storedMv[2] = 325;
    h.run(c, 300);
    assert(c.trip() == cg::TRIP_CELL_OV);
    safeOff(c, h);
  }
  {
    // An explicit OFF always wins, including in the middle of an ON pulse.
    FakeHal h;
    cg::Controller c(h, gates, cal);
    bootAndCharge(c, h);
    while (!h.charging) h.step(c);
    h.send(c, 4, "OFF");
    h.run(c, 100);
    safeOff(c, h);
    assert(c.state() == cg::ST_LOCKED);
  }
  {
    // Rested 200 mV is a graceful terminal stop, not a TRIP.
    FakeHal h;
    cg::Controller c(h, gates, cal);
    bootAndCharge(c, h);
    h.run(c, 700);
    h.storedMv[1] = 230;
    h.run(c, 350);
    assert(c.trip() == cg::TRIP_NONE && c.state() == cg::ST_LOCKED);
    safeOff(c, h);
  }
  {
    // All cells below 200 mV but the pack above 740 mV => PACK_LIMIT.
    FakeHal h;
    cg::Controller c(h, gates, cal);
    bootAndCharge(c, h);
    h.run(c, 700);
    for (uint8_t i = 0; i < 4; ++i) h.storedMv[i] = 190;
    h.run(c, 350);
    assert(c.trip() == cg::TRIP_NONE && c.state() == cg::ST_LOCKED);
    assert(h.tx.find("PACK_LIMIT") != std::string::npos);
    safeOff(c, h);
  }
  {
    // PACK_OV is independent of individual 280 mV cell trip threshold.
    FakeHal h;
    cg::Controller c(h, gates, cal);
    bootAndCharge(c, h);
    h.run(c, 700);
    for (uint8_t i = 0; i < 4; ++i) h.storedMv[i] = 232;
    h.run(c, 350);
    assert(c.trip() == cg::TRIP_PACK_OV);
    safeOff(c, h);
  }
  {
    // Large on-load spike is caught by the independent >1 V guard.
    FakeHal h;
    h.loadedExtraMv[2] = 1350;
    cg::Controller c(h, gates, cal);
    bootAndCharge(c, h);
    h.run(c, 500);
    assert(c.trip() == cg::TRIP_CELL_OV);
    assert(h.tx.find("LIVE_GUARD") != std::string::npos);
    safeOff(c, h);
  }
  {
    // Loaded pack exceeds the independent 1800mV limit while each cell is
    // individually below the 1000mV on-load emergency limit.
    FakeHal h;
    for (uint8_t i = 0; i < 4; ++i) h.loadedExtraMv[i] = 460;
    cg::Controller c(h, gates, cal);
    bootAndCharge(c, h);
    h.run(c, 500);
    assert(c.trip() == cg::TRIP_PACK_OV);
    safeOff(c, h);
  }
  {
    // A reference failure during a MOS pulse must shut down promptly.
    FakeHal h;
    cg::Controller c(h, gates, cal);
    bootAndCharge(c, h);
    while (!h.charging) h.step(c);
    h.bandgap = 450;
    h.run(c, 80);
    assert(c.trip() == cg::TRIP_AREF_INVALID);
    safeOff(c, h);
  }
  {
    // An NTC fault discovered in a rested measurement remains a hard trip.
    FakeHal h;
    cg::Controller c(h, gates, cal);
    bootAndCharge(c, h);
    while (!h.charging) h.step(c);
    h.ntcRaw = 2;
    h.run(c, 400);
    assert(c.trip() == cg::TRIP_TEMP_SENSOR_FAULT);
    safeOff(c, h);
  }
  {
    // Current-path open: large apparent loaded ESR alone is not proof of
    // stored charge; the rested response check must trip.
    FakeHal h;
    h.currentFlows = false;
    cg::Controller c(h, gates, cal);
    bootAndCharge(c, h);
    h.run(c, 1700);
    assert(c.trip() == cg::TRIP_CHARGE_NO_RESPONSE);
    safeOff(c, h);
  }
  {
    // Pack can rise while one cell does not. The stage-2 check MUST compare
    // each cell with its initial value; absolute >25 mV proves nothing here.
    FakeHal h;
    h.cellCharges[2] = false;
    cg::Controller c(h, gates, cal);
    bootAndCharge(c, h);
    h.run(c, 2800);
    assert(c.trip() == cg::TRIP_CHARGE_NO_RESPONSE);
    safeOff(c, h);
  }
  {
    // Main loop stalls during MOS ON; first action on recovery is OFF+trip.
    FakeHal h;
    cg::Controller c(h, gates, cal);
    bootAndCharge(c, h);
    while (!h.charging) h.step(c);
    h.step(c, 210);
    assert(c.trip() == cg::TRIP_INTERNAL);
    safeOff(c, h);
  }
  {
    // A pack already beyond the permitted Stage-2 starting point is LOCKED.
    FakeHal h;
    h.storedMv[0] = h.storedMv[1] = h.storedMv[2] = h.storedMv[3] = 140;
    cg::Controller c(h, gates, cal);
    c.begin(cg::RESET_POWER_ON);
    h.run(c, 450);
    assert(c.state() == cg::ST_LOCKED);
    h.send(c, 1, "SYNC");
    h.send(c, 2, "ARM");
    assert(!c.armed() && !h.relay);
  }
  {
    // Even below 400 mV pack, an individual cell >150 mV blocks Stage 2.
    FakeHal h;
    h.storedMv[0] = 180;
    h.storedMv[1] = h.storedMv[2] = h.storedMv[3] = 45;
    cg::Controller c(h, gates, cal);
    c.begin(cg::RESET_POWER_ON);
    h.run(c, 450);
    assert(c.state() == cg::ST_LOCKED);
    h.send(c, 1, "SYNC");
    h.send(c, 2, "ARM");
    assert(!c.armed() && !h.relay);
  }
  {
    // Unverified NTC and external ADC reference must block ARM entirely.
    FakeHal h;
    h.ntcRaw = 2;
    cg::Controller c(h, gates, cal);
    c.begin(cg::RESET_POWER_ON);
    h.run(c, 450);
    assert(c.state() == cg::ST_LOCKED);
    h.send(c, 1, "SYNC");
    h.send(c, 2, "ARM");
    assert(!c.armed() && !h.relay);
  }
  {
    FakeHal h;
    h.bandgap = 450;
    cg::Controller c(h, gates, cal);
    c.begin(cg::RESET_POWER_ON);
    h.run(c, 450);
    assert(c.state() == cg::ST_LOCKED);
    h.send(c, 1, "SYNC");
    h.send(c, 2, "ARM");
    assert(!c.armed() && !h.relay);
  }
  puts("PASS: stage-2 0.07->~0.18V/cell, ESR spike, 200mV stop, 280mV trip, per-cell rise, live guard, NTC/AREF, blocked high start, no response, loop stall, one-shot");
}
