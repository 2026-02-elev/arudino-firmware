// Host-only fault injection for 0.1.6 loaded-tap confirm-before-stop firmware.
// A passing host test is NOT an AVR build or an on-board hardware validation.
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <string>

#include "../CellGuardNano_LoadVerify/cg_controller.h"
#include "../CellGuardNano_LoadVerify/cg_crc16.h"
#include "../CellGuardNano_LoadVerify/calibration.h"
#include "../CellGuardNano_LoadVerify/pinmap.h"

class FakeHal : public cg::Hal {
 public:
  uint32_t now = 0;
  bool relay = false;
  bool charge = false;
  bool drain = false;
  bool relayOpenWhilePowered = false;
  bool bothPowered = false;
  bool ntcReadWhilePowered = false;
  bool chargeCurrent = true;
  bool drainCurrent = true;
  bool injectLoadedTapInversion = false;
  bool keepTapInvertedAtRest = false;
  bool injectedLiveInversion = false;
  bool injectLoadedCellOverVoltage = false;
  bool suspectFrameWhilePowered = false;
  uint16_t bandgap = 275;
  uint16_t ntcRaw = 624;
  double storedMv[4] = {126, 134, 134, 142}; // confirmed post-0.1.4 readings
  bool cellCharges[4] = {true, true, true, true};
  bool cellDrains[4] = {true, true, true, true};
  double chargeLoadedExtra[4] = {42, 100, 319, 100};
  uint32_t startedPowerAt = 0;
  uint32_t biggestPulse = 0;
  uint32_t cumulativeChargeOn = 0;
  uint32_t cumulativeDrainOn = 0;
  uint16_t chargePulses = 0;
  uint16_t drainPulses = 0;
  std::string tx;
  std::string rx;

  uint32_t millis() override { return now; }
  void pinWrite(uint8_t pin, uint8_t high) override {
    if (pin == cg::pin::CHARGE_PMOS) {
      bool next = (high == 0);
      if (next && !charge) { assert(relay && !drain); chargePulses++; startedPowerAt = now; }
      if (!next && charge) {
        uint32_t n = now - startedPowerAt;
        if (n > biggestPulse) biggestPulse = n;
        cumulativeChargeOn += n;
      }
      charge = next;
    }
    if (pin == cg::pin::DISCHARGE_NMOS) {
      bool next = high != 0;
      if (next && !drain) { assert(relay && !charge); drainPulses++; startedPowerAt = now; }
      if (!next && drain) {
        uint32_t n = now - startedPowerAt;
        if (n > biggestPulse) biggestPulse = n;
        cumulativeDrainOn += n;
      }
      drain = next;
    }
    if (pin == cg::pin::PACK_RELAY) {
      if (!high && (charge || drain)) relayOpenWhilePowered = true;
      relay = high != 0;
    }
    if (charge && drain) bothPowered = true;
  }
  void pwmWrite(uint8_t, uint8_t) override {}
  uint16_t adcConvert(uint8_t ch) override {
    if (ch == cg::adc::BANDGAP) return bandgap;
    if (ch < 4) {
      double mv = 0;
      double pack = storedMv[0] + storedMv[1] + storedMv[2] + storedMv[3];
      double cRatio = (5260.0 - pack) / 5260.0;
      if (cRatio < 0) cRatio = 0;
      for (uint8_t i = 0; i <= ch; ++i) {
        mv += storedMv[i] + (charge ? chargeLoadedExtra[i] * cRatio : 0)
                        - (drain ? 8 : 0);
      }
      if (drain && injectLoadedTapInversion && ch == 2) {
        // Reproduce 2026-10-25 CGX: cumulative tap #3 fell below tap #2
        // by >50mV while the MOSFET was ON, yet all cells were positive
        // again after it was OFF. This must stop the MOS immediately.
        mv = 612.0;
        injectedLiveInversion = true;
      }
      if (!(charge || drain) && keepTapInvertedAtRest && injectedLiveInversion && ch == 2)
        mv = 620.0;
      if (charge && injectLoadedCellOverVoltage && ch == 0) mv = 1900.0;
      double raw = mv * 43000.0 / 90000.0 * 1023.0 / 4096.0;
      if (raw < 0) raw = 0;
      if (raw > 1023) raw = 1023;
      return (uint16_t)lround(raw);
    }
    if (ch < 8) {
      if (charge || drain) ntcReadWhilePowered = true;
      return ntcRaw;
    }
    return 0;
  }
  int rxRead() override {
    if (rx.empty()) return -1;
    int c = (unsigned char)rx[0];
    rx.erase(0, 1);
    return c;
  }
  void txWrite(const char* data, size_t n) override {
    if ((charge || drain) && std::string(data, n).find("CGY") != std::string::npos)
      suspectFrameWhilePowered = true;
    tx.append(data, n);
  }
  void watchdogKick() override {}
  uint16_t freeRam() override { return 700; }
  void step(cg::Controller& c, uint16_t delta = 5) {
    double pack = storedMv[0] + storedMv[1] + storedMv[2] + storedMv[3];
    if (charge && relay && chargeCurrent) {
      double currentMa = (5260.0 - pack) / 22.0;
      if (currentMa < 0) currentMa = 0;
      for (uint8_t i = 0; i < 4; ++i)
        if (cellCharges[i]) storedMv[i] += currentMa * delta / 5000.0;
    }
    if (drain && relay && drainCurrent) {
      double currentMa = pack / 10.0; // R21, 10 ohm 10W, nominal
      for (uint8_t i = 0; i < 4; ++i)
        if (cellDrains[i]) storedMv[i] -= currentMa * delta / 5000.0;
    }
    now += delta;
    c.poll();
  }
  void run(cg::Controller& c, uint32_t ms, uint16_t stepMs = 5) {
    for (uint32_t i = 0; i < ms / stepMs; ++i) step(c, stepMs);
  }
  void send(cg::Controller& c, uint16_t seq, const char* command) {
    char payload[80];
    snprintf(payload, sizeof(payload), "CGC,%u,%s", seq, command);
    char frame[100];
    snprintf(frame, sizeof(frame), "$%s*%04X\n", payload, cg::crc16(payload, strlen(payload)));
    rx.append(frame);
    c.poll();
  }
};

static cg::Calibration getCal() {
  cg::Calibration c;
  cg::activeCalibration(c);
  return c;
}
static cg::Gates getGates() {
  cg::Gates g;
  cg::compiledGates(g);
  return g;
}
static void boot(cg::Controller& c, FakeHal& h) {
  c.begin(cg::RESET_POWER_ON);
  h.run(c, 450);
  assert(c.state() == cg::ST_READY);
  h.send(c, 1, "SYNC");
  assert(h.tx.find("0.1.6-LOAD-VERIFY") != std::string::npos);
}
static void expectSafe(const cg::Controller& c, const FakeHal& h, bool forcedStall = false) {
  assert(!h.charge && !h.drain && !h.relay);
  assert(!h.relayOpenWhilePowered && !h.bothPowered && !h.ntcReadWhilePowered);
  assert(!c.armed());
  if (!forcedStall) assert(h.biggestPulse <= cg::cfg::FIRST_CHARGE_MAX_ON_MS + 5);
}
static void runToStop(cg::Controller& c, FakeHal& h, uint16_t& seq,
                      const char* expectedStop, uint32_t ms = 28000) {
  size_t before = h.tx.size();
  uint32_t nextPing = h.now + 800;
  bool found = false;
  for (uint32_t elapsed = 0; elapsed < ms; elapsed += 5) {
    h.step(c);
    if (h.now >= nextPing && c.armed()) {
      h.send(c, ++seq, "PING");
      nextPing += 800;
    }
    if (h.tx.find(expectedStop, before) != std::string::npos) { found = true; break; }
    if (c.state() == cg::ST_TRIPPED) break;
  }
  assert(found);
  h.run(c, 600);
  expectSafe(c, h);
  assert(c.trip() == cg::TRIP_NONE);
  assert(c.state() == cg::ST_READY);
}

int main() {
  cg::Calibration cal = getCal();
  cg::Gates gates = getGates();
  assert(!gates.powerUnlocked()); // normal firmware gates are still locked
  assert(cg::cfg::RAMP_TARGET_MAX_MV == 1000);
  assert(cg::cfg::DRAIN_TARGET_MIN_MV == 100);

  {
    // The SAME firmware, boot and serial session can charge 200->300->400,
    // then discharge 400->200 mV/cell. Never energise both MOSFETs together.
    FakeHal h;
    cg::Controller c(h, gates, cal);
    boot(c, h);
    uint16_t seq = 1;
    for (uint16_t target = 200; target <= 400; target += 100) {
      h.send(c, ++seq, "ARM");
      char command[32];
      snprintf(command, sizeof(command), "RAMP,%u", target);
      h.send(c, ++seq, command);
      assert(h.relay && c.armed());
      runToStop(c, h, seq, ",CHARGE_STOP,0,1,0,TARGET");
      for (uint8_t i = 0; i < 4; ++i) {
        assert(h.storedMv[i] >= target - 37 && h.storedMv[i] <= target + 28);
      }
    }
    assert(h.chargePulses > 20);
    assert(h.tx.find("CHECKPOINT") != std::string::npos);
    h.send(c, ++seq, "ARM");
    h.send(c, ++seq, "DRAIN,200");
    assert(h.relay && c.armed());
    runToStop(c, h, seq, ",DRAIN_STOP,0,1,0,DRAIN_TARGET", 30000);
    assert(h.drainPulses > 10);
    for (uint8_t i = 0; i < 4; ++i) {
      assert(h.storedMv[i] >= 200 - 30 && h.storedMv[i] <= 200 + 38);
    }
    assert(h.tx.find("DRAIN_ON_MS") != std::string::npos);
  }
  {
    // After the charge MOS turns off, the relay must complete its 50 ms
    // opening sequence before another ARM or RAMP can begin.
    FakeHal h;
    cg::Controller c(h, gates, cal);
    boot(c, h);
    h.send(c, 2, "ARM");
    h.send(c, 3, "RAMP,200");
    uint16_t seq = 3;
    uint32_t next = h.now + 800;
    while (h.tx.find(",CHARGE_STOP,0,1,0,TARGET") == std::string::npos &&
           c.state() != cg::ST_TRIPPED) {
      h.step(c);
      if (h.now >= next && c.armed()) { h.send(c, ++seq, "PING"); next += 800; }
      assert(h.now < 24000);
    }
    assert(h.relay);
    h.send(c, ++seq, "ARM");
    assert(h.tx.find("WAIT_RELAY") != std::string::npos);
    h.run(c, 300);
    expectSafe(c, h);
    h.send(c, ++seq, "ARM");
    assert(c.armed());
    h.send(c, ++seq, "OFF");
    expectSafe(c, h);
  }
  {
    // Fixed hard absolute cell overvoltage wins over any runtime target.
    FakeHal h;
    cg::Controller c(h, gates, cal);
    boot(c, h);
    h.send(c, 2, "ARM");
    h.send(c, 3, "RAMP,500");
    h.run(c, 400);
    h.storedMv[2] = 1250;
    h.run(c, 400);
    assert(c.trip() == cg::TRIP_CELL_OV);
    expectSafe(c, h);
  }
  {
    // Independent hard pack ceiling, even with each cell below 1200mV.
    FakeHal h;
    cg::Controller c(h, gates, cal);
    boot(c, h);
    h.send(c, 2, "ARM");
    h.send(c, 3, "RAMP,500");
    h.run(c, 400);
    for (int i = 0; i < 4; i++) h.storedMv[i] = 1170;
    h.run(c, 400);
    assert(c.trip() == cg::TRIP_PACK_OV);
    expectSafe(c, h);
  }
  {
    // Starting from ~850mV/cell requires a real observed increase and should
    // not be rejected solely because the fixed upper safety bound is higher.
    FakeHal h;
    for (int i = 0; i < 4; i++) h.storedMv[i] = 850;
    cg::Controller c(h, gates, cal);
    boot(c, h);
    h.send(c, 2, "ARM");
    h.send(c, 3, "RAMP,900");
    uint16_t seq = 3;
    runToStop(c, h, seq, ",CHARGE_STOP,0,1,0,TARGET");
    assert(h.storedMv[0] > 885 && h.storedMv[0] < 920);
  }
  {
    // No target => old unconditional power-on protocol is locked.
    FakeHal h;
    cg::Controller c(h, gates, cal);
    boot(c, h);
    h.send(c, 2, "ARM");
    h.send(c, 3, "CHARGE,1");
    h.send(c, 4, "DISCHARGE,1");
    h.send(c, 5, "RAMP,1200");
    h.send(c, 6, "DRAIN,30");
    h.send(c, 7, "ESR,1,1");
    h.send(c, 8, "HEAT,1,20");
    assert(h.tx.find("USE_RAMP") != std::string::npos);
    assert(h.tx.find("USE_DRAIN") != std::string::npos);
    assert(h.tx.find("BAD_ARGS") != std::string::npos);
    assert(h.tx.find("HARDWARE_LOCKED") != std::string::npos);
    assert(!h.relay && !h.charge && !h.drain);
    h.send(c, 9, "OFF");
    expectSafe(c, h);
  }
  {
    // No Pi heartbeat for >5 seconds is a latched hardware trip, not an auto-retry.
    FakeHal h;
    cg::Controller c(h, gates, cal);
    boot(c, h);
    h.send(c, 2, "ARM");
    h.send(c, 3, "RAMP,500");
    h.run(c, 5800);
    assert(c.trip() == cg::TRIP_HEARTBEAT_TIMEOUT);
    expectSafe(c, h);
  }
  {
    // No actual charge current: the pack response guard catches an open path.
    FakeHal h;
    h.chargeCurrent = false;
    cg::Controller c(h, gates, cal);
    boot(c, h);
    h.send(c, 2, "ARM");
    h.send(c, 3, "RAMP,300");
    h.run(c, 2800);
    assert(c.trip() == cg::TRIP_CHARGE_NO_RESPONSE);
    expectSafe(c, h);
  }
  {
    // A discharge MOS path that does not actually drain any charge is detected.
    FakeHal h;
    h.drainCurrent = false;
    for (int i = 0; i < 4; i++) h.storedMv[i] = 400;
    cg::Controller c(h, gates, cal);
    boot(c, h);
    h.send(c, 2, "ARM");
    h.send(c, 3, "DRAIN,200");
    uint16_t seq = 3;
    uint32_t next = h.now + 800;
    for (int i = 0; i < 1200 && c.state() != cg::ST_TRIPPED; i++) {
      h.step(c);
      if (h.now >= next && c.armed()) { h.send(c, ++seq, "PING"); next += 800; }
    }
    assert(c.trip() == cg::TRIP_DISCHARGE_NO_RESPONSE);
    expectSafe(c, h);
  }
  {
    // Excess spread terminates rather than charging an already-high cell.
    FakeHal h;
    cg::Controller c(h, gates, cal);
    boot(c, h);
    h.send(c, 2, "ARM");
    h.send(c, 3, "RAMP,300");
    h.run(c, 450);
    h.storedMv[2] = 320;
    h.run(c, 400);
    assert(c.trip() == cg::TRIP_CELL_IMBALANCE);
    expectSafe(c, h);
  }
  {
    // One OFF always wins, even if the discharge MOSFET is actively on.
    FakeHal h;
    for (int i = 0; i < 4; i++) h.storedMv[i] = 300;
    cg::Controller c(h, gates, cal);
    boot(c, h);
    h.send(c, 2, "ARM");
    h.send(c, 3, "DRAIN,150");
    while (!h.drain) h.step(c);
    h.send(c, 4, "OFF");
    h.run(c, 100);
    expectSafe(c, h);
  }
  {
    // A missed 120ms MOS deadline forces both MOSFETs OFF and latches a trip.
    FakeHal h;
    cg::Controller c(h, gates, cal);
    boot(c, h);
    h.send(c, 2, "ARM");
    h.send(c, 3, "RAMP,300");
    while (!h.charge) h.step(c);
    h.step(c, 210);
    assert(c.trip() == cg::TRIP_INTERNAL);
    expectSafe(c, h, true);
  }
  {
    // ADC/NTC failures while operating still trip with MOS/relay safely OFF.
    FakeHal h;
    cg::Controller c(h, gates, cal);
    boot(c, h);
    h.send(c, 2, "ARM");
    h.send(c, 3, "RAMP,300");
    while (!h.charge) h.step(c);
    h.bandgap = 450;
    h.run(c, 80);
    assert(c.trip() == cg::TRIP_AREF_INVALID);
    expectSafe(c, h);
  }
  {
    // Observed 400mV DRAIN failure: loaded tap #3 spuriously goes below #2.
    // The MOS must shut off BEFORE any CGY UART diagnostic is transmitted;
    // after >=80ms quiet, the valid stored voltages still force stage ABORT,
    // never another discharge pulse or an automatic retry.
    FakeHal h;
    for (int i = 0; i < 4; i++) h.storedMv[i] = 400;
    h.injectLoadedTapInversion = true;
    cg::Controller c(h, gates, cal);
    boot(c, h);
    h.send(c, 2, "ARM");
    h.send(c, 3, "DRAIN,300");
    uint16_t seq = 3;
    runToStop(c, h, seq, ",DRAIN_STOP,0,1,0,LOAD_TAP_UNSTABLE", 1500);
    assert(h.tx.find("$CGY,") != std::string::npos);
    assert(h.tx.find(",LOAD_TAP_SUSPECT,0,1,0,INVERSION_ONLOAD") != std::string::npos);
    assert(h.tx.find(",LOAD_TAP_VERIFY,0,1,0,REST_OK") != std::string::npos);
    assert(!h.suspectFrameWhilePowered);
    assert(h.drainPulses <= 2);
    assert(c.trip() == cg::TRIP_NONE);
    assert(c.state() == cg::ST_READY);
    uint16_t pulses = h.drainPulses;
    h.run(c, 1000);
    assert(h.drainPulses == pulses); // no automatic restart after quiet OK
  }
  {
    // Loaded anomaly followed by true *rested* inversion stays a latched TRIP.
    FakeHal h;
    for (int i = 0; i < 4; i++) h.storedMv[i] = 400;
    h.injectLoadedTapInversion = true;
    h.keepTapInvertedAtRest = true;
    cg::Controller c(h, gates, cal);
    boot(c, h);
    h.send(c, 2, "ARM");
    h.send(c, 3, "DRAIN,300");
    h.run(c, 1000);
    assert(c.trip() == cg::TRIP_TAP_INVERSION);
    assert(h.tx.find(",LOAD_TAP_VERIFY,0,1,0,REST_INVERTED") != std::string::npos);
    expectSafe(c, h);
  }
  {
    // A host OFF arriving while the quiet confirmation is pending must win
    // immediately and must not result in a pulse after the manual stop.
    FakeHal h;
    for (int i = 0; i < 4; i++) h.storedMv[i] = 400;
    h.injectLoadedTapInversion = true;
    cg::Controller c(h, gates, cal);
    boot(c, h);
    h.send(c, 2, "ARM");
    h.send(c, 3, "DRAIN,300");
    for (uint16_t i = 0; i < 300 &&
         h.tx.find(",LOAD_TAP_SUSPECT") == std::string::npos; ++i) h.step(c);
    assert(h.tx.find(",LOAD_TAP_SUSPECT") != std::string::npos);
    assert(!h.drain);
    h.send(c, 4, "OFF");
    h.run(c, 500);
    expectSafe(c, h);
    assert(c.trip() == cg::TRIP_NONE);
    assert(h.tx.find(",LOAD_TAP_VERIFY") == std::string::npos);
  }
  {
    // A true absolute loaded high-voltage condition is still an immediate
    // hard TRIP, not a deferred quiet check.
    FakeHal h;
    h.injectLoadedCellOverVoltage = true;
    cg::Controller c(h, gates, cal);
    boot(c, h);
    h.send(c, 2, "ARM");
    h.send(c, 3, "RAMP,500");
    h.run(c, 600);
    assert(c.trip() == cg::TRIP_CELL_OV);
    assert(h.tx.find("$CGY,") == std::string::npos);
    expectSafe(c, h);
  }
  puts("PASS: 0.1.6 RAMP/DRAIN; loaded inversion cuts MOS, quiet verifies and aborts; persistent inversion/OV trip");
}
