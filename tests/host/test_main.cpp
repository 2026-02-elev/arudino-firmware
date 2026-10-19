// CellGuard host unit tests - firmware logic compiled for the PC
// Author: Yongho Ahn <nanhosoft@gmail.com>
//
// Build and run: make -C tests/host test
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

#include "cg_controller.h"
#include "cg_crc16.h"
#include "cg_measure.h"
#include "cg_outputs.h"
#include "cg_protocol.h"
#include "pinmap.h"
#include "rig.h"

using namespace cghost;

// ---- Minimal test framework ------------------------------------------------------
static int g_failures = 0;
static int g_checks = 0;
static const char* g_current = "";
struct TestCase {
  const char* name;
  std::function<void()> fn;
};
static std::vector<TestCase>& registry() {
  static std::vector<TestCase> r;
  return r;
}
struct Registrar {
  Registrar(const char* n, std::function<void()> f) { registry().push_back({n, f}); }
};
#define TEST(name)                                       \
  static void name();                                    \
  static Registrar reg_##name(#name, name);              \
  static void name()
#define CHECK(cond)                                                                       \
  do {                                                                                    \
    g_checks++;                                                                           \
    if (!(cond)) {                                                                        \
      g_failures++;                                                                       \
      std::printf("  FAIL %s:%d [%s] %s\n", __FILE__, __LINE__, g_current, #cond);         \
    }                                                                                     \
  } while (0)
#define CHECK_EQ(a, b)                                                                     \
  do {                                                                                     \
    g_checks++;                                                                            \
    auto va = (a);                                                                         \
    auto vb = (b);                                                                         \
    if (!(va == vb)) {                                                                     \
      g_failures++;                                                                        \
      std::printf("  FAIL %s:%d [%s] %s == %s -> '%s' vs '%s'\n", __FILE__, __LINE__,      \
                  g_current, #a, #b, toStr(va).c_str(), toStr(vb).c_str());                \
    }                                                                                      \
  } while (0)
static std::string toStr(const std::string& s) { return s; }
static std::string toStr(const char* s) { return s; }
template <typename T>
static std::string toStr(T v) {
  return std::to_string((long long)v);
}

static std::string fieldOf(const std::string& payload, size_t i) {
  std::vector<std::string> f = splitFields(payload);
  return i < f.size() ? f[i] : "<missing>";
}

// ---- CRC / framing -------------------------------------------------------------------

TEST(crc_known_vector) {
  CHECK_EQ(cg::crc16("123456789", 9), 0x29B1);
  CHECK_EQ(cg::crc16("", 0), 0xFFFF);
}

TEST(frame_builder_renders_crc_and_numbers) {
  cg::FrameBuilder fb;
  fb.start("CGC");
  fb.addU(1);
  fb.addP("PING");
  char out[200];
  uint8_t n = fb.render(out);
  CHECK_EQ(std::string(out, n), frameFor("CGC,1,PING"));
  fb.start("X");
  fb.addI(-32768);
  fb.addI(0);
  fb.addI(INT32_MIN);
  fb.addU(4294967295UL);
  CHECK_EQ(std::string(fb.payload()), "X,-32768,0,-2147483648,4294967295");
}

TEST(frame_builder_overflow_is_not_sent) {
  cg::FrameBuilder fb;
  fb.start("CGT");
  for (int i = 0; i < 40; i++) fb.addU(4294967295UL);
  CHECK(fb.overflow());
  FakeHal hal;
  CHECK(!fb.send(hal));
  CHECK(hal.tx.empty());
}

static cg::RxResult feedAll(cg::RxAssembler& rx, const std::string& s) {
  cg::RxResult last = cg::RX_NONE;
  for (char c : s) {
    cg::RxResult r = rx.feed(c);
    if (r != cg::RX_NONE) last = r;
  }
  return last;
}

TEST(rx_assembler_accepts_valid_and_crlf) {
  cg::RxAssembler rx;
  CHECK_EQ(feedAll(rx, "noise" + frameFor("CGC,7,PING")), cg::RX_FRAME_OK);
  CHECK_EQ(std::string(rx.payload()), "CGC,7,PING");
  std::string f = frameFor("CGC,8,STATUS");
  f.insert(f.size() - 1, "\r");
  CHECK_EQ(feedAll(rx, f), cg::RX_FRAME_OK);
  CHECK_EQ(std::string(rx.payload()), "CGC,8,STATUS");
}

TEST(rx_assembler_rejects_bad_frames) {
  cg::RxAssembler rx;
  std::string good = frameFor("CGC,1,PING");
  std::string badCrc = good;
  badCrc[badCrc.size() - 2] = badCrc[badCrc.size() - 2] == '0' ? '1' : '0';
  CHECK_EQ(feedAll(rx, badCrc), cg::RX_CRC_ERROR);
  std::string lower = "$CGC,1,PING*";
  char crc[8];
  std::snprintf(crc, sizeof(crc), "%04x", cg::crc16("CGC,1,PING", 10));
  CHECK_EQ(feedAll(rx, lower + crc + "\n"), (std::string(crc) == std::string(good.substr(good.size() - 5, 4)) ? cg::RX_FRAME_OK : cg::RX_FORMAT_ERROR));
  CHECK_EQ(feedAll(rx, "$CGC,1,PING\n"), cg::RX_FORMAT_ERROR);
  CHECK_EQ(feedAll(rx, "$CGC,1,PI\x01NG*0000\n"), cg::RX_FORMAT_ERROR);
  CHECK_EQ(feedAll(rx, "$CGC,1,P*ING*0000\n"), cg::RX_FORMAT_ERROR);
  // '$' in the middle: first part reported as format error, second frame still OK
  cg::RxResult first = cg::RX_NONE;
  std::string two = "$CGC,1" + frameFor("CGC,2,PING");
  bool sawFormat = false;
  for (char c : two) {
    cg::RxResult r = rx.feed(c);
    if (r == cg::RX_FORMAT_ERROR) sawFormat = true;
    if (r != cg::RX_NONE) first = r;
  }
  CHECK(sawFormat);
  CHECK_EQ(first, cg::RX_FRAME_OK);
}

TEST(rx_assembler_length_limit_192) {
  cg::RxAssembler rx;
  // Payload of exactly 184 bytes -> '$'+184+'*'+4+'\r'+'\n' = 192 bytes: accepted.
  std::string p = "CGC,1,PING,";
  p += std::string(184 - p.size(), '9');
  std::string f = frameFor(p);
  f.insert(f.size() - 1, "\r");
  CHECK_EQ(f.size(), 192u);
  CHECK_EQ(feedAll(rx, f), cg::RX_FRAME_OK);
  // One byte more -> overflow, and the next frame is still accepted.
  std::string p2 = p + "9";
  std::string f2 = frameFor(p2);
  f2.insert(f2.size() - 1, "\r");
  CHECK_EQ(f2.size(), 193u);
  CHECK_EQ(feedAll(rx, f2), cg::RX_OVERFLOW);
  CHECK_EQ(feedAll(rx, std::string(1000, 'A') + "\n"), cg::RX_NONE);  // noise outside a frame
  CHECK_EQ(feedAll(rx, "$" + std::string(500, 'A') + "\n"), cg::RX_OVERFLOW);
  CHECK_EQ(feedAll(rx, frameFor("CGC,3,PING")), cg::RX_FRAME_OK);
}

static cg::ParseResult parse(const std::string& s, cg::Command& c, bool bench = false) {
  std::vector<char> buf(s.begin(), s.end());
  buf.push_back(0);
  return cg::parseCommand(buf.data(), c, bench);
}

TEST(parser_commands_and_ranges) {
  cg::Command c;
  CHECK_EQ(parse("CGC,0,SYNC", c), cg::PARSE_OK);
  CHECK_EQ(c.type, cg::CMD_SYNC);
  CHECK_EQ(parse("CGC,65535,PING", c), cg::PARSE_OK);
  CHECK_EQ(c.seq, 65535);
  CHECK_EQ(parse("CGC,65536,PING", c), cg::PARSE_BAD_FORMAT);
  CHECK_EQ(c.seq, -1);
  CHECK_EQ(parse("CGC,+1,PING", c), cg::PARSE_BAD_FORMAT);
  CHECK_EQ(parse("CGC,,PING", c), cg::PARSE_BAD_FORMAT);
  CHECK_EQ(parse("CGC,1,PING,", c), cg::PARSE_BAD_FORMAT);
  CHECK_EQ(parse("CGX,1,PING", c), cg::PARSE_BAD_FORMAT);
  CHECK_EQ(parse("CGC,1,FLY", c), cg::PARSE_UNKNOWN_CMD);
  CHECK_EQ(c.seq, 1);
  CHECK_EQ(parse("CGC,2,CHARGE,1", c), cg::PARSE_OK);
  CHECK_EQ(c.arg[0], 1);
  CHECK_EQ(parse("CGC,2,CHARGE,2", c), cg::PARSE_BAD_ARGS);
  CHECK_EQ(parse("CGC,2,CHARGE", c), cg::PARSE_BAD_FORMAT);
  CHECK_EQ(parse("CGC,3,ESR,0,1", c), cg::PARSE_BAD_ARGS);
  CHECK_EQ(parse("CGC,3,ESR,5,1", c), cg::PARSE_BAD_ARGS);
  CHECK_EQ(parse("CGC,3,ESR,4,1", c), cg::PARSE_OK);
  CHECK_EQ(parse("CGC,3,LEAK,1,2", c), cg::PARSE_BAD_ARGS);
  CHECK_EQ(parse("CGC,3,HEAT,1,255", c), cg::PARSE_OK);
  CHECK_EQ(c.arg[1], 255);
  CHECK_EQ(parse("CGC,3,HEAT,1,256", c), cg::PARSE_BAD_ARGS);
  CHECK_EQ(parse("CGC,3,HEAT,1,-1", c), cg::PARSE_BAD_FORMAT);
  CHECK_EQ(parse("CGC,3,HEAT,1,1,1", c), cg::PARSE_BAD_FORMAT);
  CHECK_EQ(parse("CGC,4,BENCH,3,1", c, false), cg::PARSE_UNKNOWN_CMD);
  CHECK_EQ(parse("CGC,4,BENCH,3,1", c, true), cg::PARSE_OK);
  CHECK_EQ(parse("CGC,4,BENCH,15,1", c, true), cg::PARSE_BAD_ARGS);
}

// ---- Measurement -------------------------------------------------------------------

TEST(adc_tap_divider_and_reference) {
  cg::Calibration cal;
  cg::nominalCalibration(cal);
  // 5.0 V tap -> 5.0 * 43/90 = 2.389 V at the pin -> raw ~977.5
  CHECK_EQ(rawFromTapMv(5000), 978);
  int16_t mv = cg::tapMvFromRaw(978, cal, 3);
  CHECK(mv >= 5000 && mv <= 5006);
  int16_t sat = cg::tapMvFromRaw(1023, cal, 0);  // ideal saturation ~5.23 V
  CHECK(sat >= 5230 && sat <= 5235);
  CHECK_EQ(cg::tapMvFromRaw(0, cal, 0), 0);
  // One LSB is about 5.11 mV of tap voltage.
  CHECK_EQ(cg::tapMvFromRaw(1, cal, 0), 5);
  // Gain/offset calibration is applied per channel.
  cal.gainPpm[2] = 1010000;
  cal.offsetMv[2] = -7;
  const double ideal = 978.0 * 2500.0 / 1023.0 * 90.0 / 43.0;
  CHECK_EQ(cg::tapMvFromRaw(978, cal, 2), (int16_t)std::lround(ideal * 1.01 - 7));
}

static cg::Measurement measure(double t1, double t2, double t3, double t4, uint16_t bandgap = 450) {
  cg::Calibration cal;
  cg::nominalCalibration(cal);
  cg::Measurement m;
  cg::clearMeasurement(m);
  m.present = true;
  m.raw[0] = rawFromTapMv(t1);
  m.raw[1] = rawFromTapMv(t2);
  m.raw[2] = rawFromTapMv(t3);
  m.raw[3] = rawFromTapMv(t4);
  for (int i = 4; i < 8; i++) m.raw[i] = rawFromNtcC(40.0);
  m.bandgapRaw = bandgap;
  cg::evaluateMeasurement(m, cal);
  return m;
}

TEST(adc_cumulative_taps_to_cells) {
  cg::Measurement m = measure(1200, 2400, 3600, 4800);
  CHECK(m.voltageOk());
  for (int i = 0; i < 4; i++) CHECK(m.cellMv[i] >= 1190 && m.cellMv[i] <= 1210);
  CHECK(m.packMv() >= 4795 && m.packMv() <= 4805);
  CHECK_EQ(m.vq, 0);
}

TEST(adc_tap_inversion_keeps_negative_value) {
  cg::Measurement m = measure(1200, 1000, 3600, 4800);
  CHECK(m.vq & cg::VQ_TAP_INVERSION);
  CHECK(m.cellMv[1] < 0);  // not clamped to 0
  CHECK(!m.voltageOk());
  // Within the 50 mV tolerance: no inversion flag.
  cg::Measurement m2 = measure(1200, 1180, 3600, 4800);
  CHECK(!(m2.vq & cg::VQ_TAP_INVERSION));
}

TEST(adc_saturation_invalidates_dependent_cells) {
  cg::Measurement m = measure(1300, 2600, 3900, 5300);
  CHECK(m.vq & cg::VQ_ADC_SATURATED);
  CHECK(m.cellMv[0] != cg::cfg::INVALID_I16);
  CHECK(m.cellMv[2] != cg::cfg::INVALID_I16);
  CHECK_EQ(m.cellMv[3], cg::cfg::INVALID_I16);
}

TEST(adc_aref_invalid_and_near_zero) {
  cg::Measurement m = measure(1200, 2400, 3600, 4800, 1023);  // AREF missing -> bandgap saturates
  CHECK(m.vq & cg::VQ_AREF_INVALID);
  for (int i = 0; i < 4; i++) {
    CHECK_EQ(m.cellMv[i], cg::cfg::INVALID_I16);
    CHECK_EQ(m.tempQ[i], cg::TQ_ADC_INVALID);
  }
  cg::Measurement z = measure(0, 0, 0, 0);
  CHECK(z.vq & cg::VQ_PACK_NEAR_ZERO);
  CHECK(z.voltageOk());  // warning only: empty and disconnected look the same
}

TEST(ntc_saturation_and_open_are_indistinguishable) {
  cg::Calibration cal;
  cg::nominalCalibration(cal);
  int16_t cc;
  // 25 C -> TEMP_OUT = 2.5 V = AREF -> saturated, never reported as 25.00 C
  CHECK_EQ(rawFromNtcC(25.0), 1023);
  CHECK_EQ(cg::ntcFromRaw(rawFromNtcC(25.0), cal, true, cc), cg::TQ_SATURATED_OR_OPEN);
  CHECK_EQ(cc, cg::cfg::INVALID_I16);
  CHECK_EQ(cg::ntcFromRaw(rawFromNtcC(10.0), cal, true, cc), cg::TQ_SATURATED_OR_OPEN);
  // Open NTC: pull-up drives TEMP_OUT to ~5 V -> the same raw 1023.
  CHECK_EQ(cg::ntcFromRaw(1023, cal, true, cc), cg::TQ_SATURATED_OR_OPEN);
  // Warm, valid readings.
  CHECK_EQ(cg::ntcFromRaw(rawFromNtcC(40.0), cal, true, cc), cg::TQ_VALID);
  CHECK(cc >= 3990 && cc <= 4010);
  CHECK_EQ(cg::ntcFromRaw(rawFromNtcC(60.0), cal, true, cc), cg::TQ_VALID);
  CHECK(cc >= 5985 && cc <= 6015);
  // Short to GND / abnormal low.
  CHECK_EQ(cg::ntcFromRaw(0, cal, true, cc), cg::TQ_SHORT_OR_LOW);
  CHECK_EQ(cg::ntcFromRaw(3, cal, true, cc), cg::TQ_SHORT_OR_LOW);
  // AREF problem -> ADC_INVALID.
  CHECK_EQ(cg::ntcFromRaw(700, cal, false, cc), cg::TQ_ADC_INVALID);
  // Out of plausible range (very hot) -> ADC_INVALID rather than a number.
  CHECK_EQ(cg::ntcFromRaw(6, cal, true, cc), cg::TQ_ADC_INVALID);
}

// ---- Pin map / 74HC595 -----------------------------------------------------------

TEST(pinmap_logical_cells_to_595_bits) {
  CHECK_EQ(cg::srByteFromLogical(0x1, 0), 1 << 3);  // cell1 ESR -> Q3 -> H_1.3
  CHECK_EQ(cg::srByteFromLogical(0x2, 0), 1 << 2);  // cell2 ESR -> Q2 -> H8_1.3
  CHECK_EQ(cg::srByteFromLogical(0x4, 0), 1 << 1);  // cell3 ESR -> Q1 -> H7_1.3
  CHECK_EQ(cg::srByteFromLogical(0x8, 0), 1 << 0);  // cell4 ESR -> Q0 -> H1_1.3
  CHECK_EQ(cg::srByteFromLogical(0, 0x1), 1 << 7);  // cell1 LEAK -> Q7 -> H_1.4
  CHECK_EQ(cg::srByteFromLogical(0, 0x8), 1 << 4);  // cell4 LEAK -> Q4 -> H1_1.4
  CHECK_EQ(cg::srByteFromLogical(0xF, 0xF), 0xFF);
  CHECK_EQ(cg::CELLS[0].heaterPin, 5);
  CHECK_EQ(cg::CELLS[1].heaterPin, 11);
  CHECK_EQ(cg::CELLS[2].heaterPin, 6);
  CHECK_EQ(cg::CELLS[3].heaterPin, 3);
  for (int i = 0; i < 4; i++) {
    CHECK_EQ(cg::CELLS[i].tapAdc, i);
    CHECK_EQ(cg::CELLS[i].ntcAdc, 4 + i);
  }
}

TEST(shift_register_bit_order_every_bit) {
  FakeHal hal;
  cg::OutputDriver out(hal);
  out.forceSafe();
  cg::OutputState o;
  for (int bit = 0; bit < 8; bit++) {
    cg::clearOutputs(o);
    o.benchChannel = (uint8_t)bit;  // bench channel n == physical bit n
    out.apply(o);
    for (int q = 0; q < 8; q++) CHECK_EQ(hal.sr.q(q), q == bit ? 1 : 0);
  }
  cg::clearOutputs(o);
  o.esrMask = 0x2;  // cell2
  out.apply(o);
  CHECK_EQ(hal.sr.q(2), 1);
  CHECK_EQ(hal.sr.storage, 1 << 2);
}

TEST(boot_outputs_safe_and_oe_after_clear) {
  FakeHal hal;
  // Before begin(): the 595 holds random contents but /OE is high (Hi-Z).
  CHECK(hal.sr.storage != 0);
  cg::Calibration cal;
  cg::nominalCalibration(cal);
  cg::Controller ctl(hal, lockedGates(), cal);
  ctl.begin(cg::RESET_POWER_ON);
  CHECK_EQ(hal.level[cg::pin::CHARGE_PMOS], 1);
  CHECK_EQ(hal.level[cg::pin::DISCHARGE_NMOS], 0);
  CHECK_EQ(hal.level[cg::pin::PACK_RELAY], 0);
  for (int i = 0; i < 4; i++) CHECK_EQ(hal.pwm[cg::CELLS[i].heaterPin], 0);
  CHECK_EQ(hal.sr.storage, 0);
  CHECK_EQ(hal.sr.oeN, 0);  // enabled only after zeros were latched
  CHECK_EQ(ctl.state(), cg::ST_SELF_TEST);
  std::vector<std::string> lines = hal.takeLines();
  CHECK(!lines.empty());
  CHECK_EQ(checkedPayload(lines[0]), "CGV,0.2.0,1.0,PCB2-20260918-R2,0");
}

// ---- State machine -------------------------------------------------------------------

TEST(default_gates_lock_every_actuator) {
  Rig r(lockedGates());
  r.advance(1000);
  CHECK_EQ(r.ctl->state(), cg::ST_LOCKED);
  CHECK_EQ(r.cmd("CGC,1,SYNC"), "CGA,1,OK,NONE");
  CHECK_EQ(r.cmd("CGC,2,ARM"), "CGA,2,ERR,HARDWARE_LOCKED");
  CHECK_EQ(r.cmd("CGC,3,CHARGE,1"), "CGA,3,ERR,NOT_ARMED");
  CHECK_EQ(r.cmd("CGC,4,ESR,1,1"), "CGA,4,ERR,NOT_ARMED");
  CHECK_EQ(r.cmd("CGC,5,HEAT,1,10"), "CGA,5,ERR,NOT_ARMED");
  CHECK_EQ(r.cmd("CGC,6,CHARGE,0"), "CGA,6,OK,ALREADY");  // stopping is always accepted
  CHECK_EQ(r.cmd("CGC,7,OFF"), "CGA,7,OK,NONE");
  // Telemetry keeps flowing while locked.
  CHECK(!r.lastOf("CGT,").empty());
  CHECK_EQ(fieldOf(r.lastOf("CGS,"), 3), "LOCKED");
  CHECK_EQ(fieldOf(r.lastOf("CGS,"), 6), "47");  // power/esr/leak/heat locked + NOSYNC
}

TEST(per_actuator_gates_when_armed) {
  cg::Gates g = lockedGates();
  g.mapVerified = true;  // unlocks LEAK only
  Rig r(g);
  r.advance(500);
  CHECK_EQ(r.ctl->state(), cg::ST_READY);
  r.syncArm(1);
  CHECK_EQ(r.ctl->state(), cg::ST_ARMED);
  CHECK_EQ(r.cmd("CGC,3,CHARGE,1"), "CGA,3,ERR,HARDWARE_LOCKED");
  CHECK_EQ(r.cmd("CGC,4,DISCHARGE,1"), "CGA,4,ERR,HARDWARE_LOCKED");
  CHECK_EQ(r.cmd("CGC,5,ESR,2,1"), "CGA,5,ERR,HARDWARE_LOCKED");
  CHECK_EQ(r.cmd("CGC,6,HEAT,2,10"), "CGA,6,ERR,HARDWARE_LOCKED");
  CHECK_EQ(r.cmd("CGC,7,LEAK,2,1"), "CGA,7,OK,NONE");
  CHECK_EQ(r.hal.sr.q(6), 1);  // cell2 leak -> Q6 -> H8_1.4
  CHECK_EQ(r.ctl->state(), cg::ST_ACTIVE);
}

TEST(nosync_rules) {
  Rig r(unlockedGates());
  r.advance(500);
  CHECK_EQ(r.cmd("CGC,10,ARM"), "CGA,10,ERR,NOSYNC");
  CHECK_EQ(r.cmd("CGC,11,PING"), "CGA,11,OK,NONE");
  size_t m = r.mark();
  CHECK_EQ(r.cmd("CGC,12,RAW"), "CGA,12,OK,NONE");
  CHECK_EQ(r.since(m, "CGD,").size(), 1u);
  CHECK_EQ(splitFields(r.since(m, "CGD,")[0]).size(), 10u);
  m = r.mark();
  CHECK_EQ(r.cmd("CGC,13,CAL"), "CGA,13,OK,NONE");
  std::vector<std::string> k = r.since(m, "CGK,");
  CHECK_EQ(k.size(), 1u);
  CHECK_EQ(splitFields(k[0]).size(), 16u);
  CHECK_EQ(fieldOf(k[0], 2), "NOMINAL");
  CHECK_EQ(r.cmd("CGC,14,OFF"), "CGA,14,OK,NONE");
}

TEST(charge_sequence_and_normal_stop) {
  Rig r(unlockedGates());
  r.advance(500);
  CHECK_EQ(r.ctl->state(), cg::ST_READY);
  r.setCells(300, 300, 300, 300);
  r.advance(400);
  int s = r.syncArm(1);
  r.hal.pinLog.clear();
  size_t m = r.mark();
  CHECK_EQ(r.cmd("CGC," + std::to_string(s) + ",CHARGE,1"), "CGA,3,OK,PENDING");
  CHECK(r.relayOn());
  CHECK(!r.chargeOn());  // MOSFET waits for the relay to settle
  r.advance(60);
  CHECK(r.chargeOn());
  CHECK(r.hasEvent(m, "RELAY_ON"));
  CHECK(r.hasEvent(m, "CHARGE_START", "HOST"));
  CHECK_EQ(r.ctl->state(), cg::ST_ACTIVE);
  // relay closes before the MOSFET turns on
  CHECK(!r.hal.pinLog.empty());
  CHECK_EQ(r.hal.pinLog.front(), "D9=1");
  bool relayBeforeMos = false;
  for (size_t i = 0; i < r.hal.pinLog.size(); i++) {
    if (r.hal.pinLog[i] == "D8=1") {
      for (size_t j = i; j < r.hal.pinLog.size(); j++)
        if (r.hal.pinLog[j] == "D9=0") relayBeforeMos = true;
      break;
    }
  }
  CHECK(relayBeforeMos);
  // CGT reports commanded charge = 1
  r.advance(1000);
  CHECK_EQ(fieldOf(r.lastOf("CGT,"), 11), "1");
  // Reach the normal pack limit.
  m = r.mark();
  r.setCells(1205, 1205, 1205, 1205);
  r.advance(200);
  CHECK(!r.chargeOn());
  CHECK(r.hasEvent(m, "CHARGE_STOP", "PACK_LIMIT"));
  r.advance(100);
  CHECK(!r.relayOn());
  CHECK(r.hasEvent(m, "RELAY_OFF", "SEQUENCER"));
  CHECK_EQ(r.ctl->state(), cg::ST_ARMED);  // no automatic restart
  CHECK_EQ(r.cmd("CGC,4,CHARGE,1"), "CGA,4,ERR,LIMIT");
}

TEST(charge_cell_limit) {
  Rig r(unlockedGates());
  r.setCells(1000, 1000, 1000, 1000);
  r.advance(500);
  r.syncArm(1);
  r.cmd("CGC,3,CHARGE,1");
  r.advance(100);
  CHECK(r.chargeOn());
  size_t m = r.mark();
  r.setCells(1000, 1610, 1000, 1000);  // pack 4.61 V, one cell 1.61 V
  r.advance(200);
  CHECK(!r.chargeOn());
  CHECK(r.hasEvent(m, "CHARGE_STOP", "CELL_LIMIT"));
  CHECK_EQ(r.ctl->trip(), 0);
}

TEST(pack_overvoltage_trips_and_latches) {
  Rig r(unlockedGates());
  r.advance(500);
  r.syncArm(1);
  r.cmd("CGC,3,CHARGE,1");
  r.advance(100);
  size_t m = r.mark();
  r.setTaps(1260, 2520, 3780, 5060);
  r.advance(200);
  CHECK_EQ(r.ctl->state(), cg::ST_TRIPPED);
  CHECK_EQ(r.ctl->trip(), cg::TRIP_PACK_OV);
  CHECK(!r.chargeOn());
  CHECK(!r.relayOn());
  CHECK(r.hasEvent(m, "TRIP", "PACK_OV"));
  CHECK(r.hasEvent(m, "CHARGE_STOP", "TRIP"));
  CHECK_EQ(r.cmd("CGC,4,ARM"), "CGA,4,ERR,TRIPPED");
  CHECK_EQ(r.cmd("CGC,5,RESET"), "CGA,5,ERR,RESET_BLOCKED");
  r.setCells(1100, 1100, 1100, 1100);
  r.advance(1200);
  CHECK_EQ(r.ctl->state(), cg::ST_TRIPPED);  // latched until RESET
  CHECK_EQ(fieldOf(r.lastOf("CGT,"), 20), "1");
  CHECK_EQ(r.cmd("CGC,6,RESET"), "CGA,6,OK,NONE");
  CHECK_EQ(r.ctl->state(), cg::ST_READY);  // RESET is not ARM
  CHECK(!r.ctl->armed());
  CHECK_EQ(r.cmd("CGC,7,RESET"), "CGA,7,OK,NOT_TRIPPED");
}

TEST(cell_overvoltage_trips_even_when_idle) {
  Rig r(unlockedGates());
  r.advance(500);
  r.setCells(1000, 1000, 1710, 1000);
  r.advance(200);
  CHECK_EQ(r.ctl->trip(), cg::TRIP_CELL_OV);
}

TEST(saturated_tap_trips) {
  Rig r(unlockedGates());
  r.advance(500);
  r.setTaps(1300, 2600, 3900, 5400);
  r.advance(200);
  CHECK_EQ(r.ctl->trip(), cg::TRIP_ADC_SATURATED);
}

TEST(discharge_undervoltage_stop) {
  Rig r(unlockedGates());
  r.advance(500);
  r.syncArm(1);
  CHECK_EQ(r.cmd("CGC,3,DISCHARGE,1"), "CGA,3,OK,PENDING");
  r.advance(100);
  CHECK(r.dischargeOn());
  size_t m = r.mark();
  r.setCells(800, 340, 800, 800);
  r.advance(200);
  CHECK(!r.dischargeOn());
  CHECK(r.hasEvent(m, "DISCHARGE_STOP", "CELL_UNDERVOLTAGE"));
  CHECK_EQ(r.cmd("CGC,4,DISCHARGE,1"), "CGA,4,ERR,LIMIT");
}

TEST(charge_discharge_mutual_exclusion_and_deadtime) {
  Rig r(unlockedGates());
  r.setCells(1000, 1000, 1000, 1000);
  r.advance(500);
  r.syncArm(1);
  r.cmd("CGC,3,CHARGE,1");
  r.advance(100);
  CHECK_EQ(r.cmd("CGC,4,DISCHARGE,1"), "CGA,4,ERR,CONFLICT");
  CHECK(r.chargeOn());
  CHECK(!r.dischargeOn());
  CHECK_EQ(r.cmd("CGC,5,CHARGE,0"), "CGA,5,OK,NONE");
  CHECK(!r.chargeOn());
  CHECK_EQ(r.cmd("CGC,6,DISCHARGE,1"), "CGA,6,ERR,DEADTIME");
  r.advance(250);
  CHECK_EQ(r.cmd("CGC,7,DISCHARGE,1"), "CGA,7,OK,PENDING");
  r.advance(100);
  CHECK(r.dischargeOn());
  CHECK(!r.chargeOn());
}

TEST(heartbeat_timeout_and_refresh_rules) {
  Rig r(unlockedGates());
  r.advance(500);
  int s = r.syncArm(1);
  for (int i = 0; i < 8; i++) {  // PING every second keeps it alive
    r.advance(1000);
    CHECK_EQ(r.cmd("CGC," + std::to_string(s++) + ",PING"), "CGA," + std::to_string(s - 1) + ",OK,NONE");
  }
  CHECK_EQ(r.ctl->state(), cg::ST_ARMED);
  // Rejected commands and duplicates do not refresh the heartbeat.
  const int lastOk = s - 1;
  r.advance(2000);
  CHECK_EQ(r.cmd("CGC," + std::to_string(s) + ",ESR,9,1"), "CGA," + std::to_string(s) + ",ERR,BAD_ARGS");
  CHECK_EQ(r.cmd("CGC," + std::to_string(s + 1) + ",FLY"), "CGA," + std::to_string(s + 1) + ",ERR,UNKNOWN_CMD");
  r.advance(2000);
  // Duplicate of the last executed PING: the cached reply is re-sent, no refresh.
  CHECK_EQ(r.cmd("CGC," + std::to_string(lastOk) + ",PING"), "CGA," + std::to_string(lastOk) + ",OK,NONE");
  size_t m = r.mark();
  r.advance(1100);
  CHECK_EQ(r.ctl->state(), cg::ST_TRIPPED);
  CHECK_EQ(r.ctl->trip(), cg::TRIP_HEARTBEAT_TIMEOUT);
  CHECK(r.hasEvent(m, "TRIP", "HEARTBEAT_TIMEOUT"));
}

TEST(sync_turns_everything_off) {
  Rig r(unlockedGates());
  for (int c = 1; c <= 4; c++) r.setNtcC(c, 35.0);
  r.advance(500);
  r.syncArm(1);
  r.cmd("CGC,3,DISCHARGE,1");
  r.cmd("CGC,4,ESR,1,1");
  r.cmd("CGC,5,LEAK,4,1");
  r.cmd("CGC,6,HEAT,3,50");
  r.advance(100);
  CHECK(r.dischargeOn());
  CHECK_EQ(r.hal.pwm[cg::CELLS[2].heaterPin], 50);
  size_t m = r.mark();
  CHECK_EQ(r.cmd("CGC,100,SYNC"), "CGA,100,OK,NONE");
  CHECK(!r.dischargeOn());
  CHECK(!r.relayOn());
  CHECK_EQ(r.hal.sr.storage, 0);
  CHECK_EQ(r.hal.pwm[cg::CELLS[2].heaterPin], 0);
  CHECK(!r.ctl->armed());
  CHECK_EQ(r.ctl->state(), cg::ST_READY);
  CHECK(r.hasEvent(m, "DISARM", "SYNC"));
  CHECK(r.hasEvent(m, "ESR_STOP", "SYNC"));
  CHECK(!r.since(m, "CGV,").empty());
  // ACK precedes the events it caused.
  std::vector<std::string> after = r.since(m);
  CHECK(after[0].rfind("CGA,100", 0) == 0);
}

TEST(sequence_duplicate_old_and_wrap) {
  Rig r(unlockedGates());
  r.advance(500);
  CHECK_EQ(r.cmd("CGC,65533,SYNC"), "CGA,65533,OK,NONE");
  CHECK_EQ(r.cmd("CGC,65534,ARM"), "CGA,65534,OK,NONE");
  size_t m = r.mark();
  CHECK_EQ(r.cmd("CGC,65534,ARM"), "CGA,65534,OK,NONE");  // duplicate: same reply
  CHECK(!r.hasEvent(m, "ARM"));                            // ...not executed again
  CHECK_EQ(r.cmd("CGC,65535,ESR,1,1"), "CGA,65535,OK,NONE");
  CHECK_EQ(r.cmd("CGC,0,ESR,2,1"), "CGA,0,OK,NONE");  // wrap 65535 -> 0
  CHECK_EQ(r.cmd("CGC,65535,ESR,1,0"), "CGA,65535,ERR,OLDSEQ");  // older than 0 after the wrap
  CHECK_EQ(r.ctl->outputs().esrMask, 0x3);                       // ...not executed
  CHECK_EQ(r.cmd("CGC,65000,PING"), "CGA,65000,ERR,OLDSEQ");
  CHECK_EQ(r.cmd("CGC,65001,OFF"), "CGA,65001,OK,OLDSEQ");  // safety stop always acts
  CHECK_EQ(r.ctl->outputs().esrMask, 0);
  CHECK(!r.ctl->armed());
  CHECK_EQ(r.cmd("CGC,5,PING"), "CGA,5,OK,NONE");  // gap is allowed
}

TEST(duplicate_reply_is_byte_identical) {
  Rig r(unlockedGates());
  r.advance(500);
  r.cmd("CGC,1,SYNC");
  std::string a = r.cmd("CGC,2,CHARGE,1");  // NOT_ARMED
  std::string b = r.cmd("CGC,2,CHARGE,1");
  CHECK_EQ(a, "CGA,2,ERR,NOT_ARMED");
  CHECK_EQ(a, b);
}

TEST(crc_errors_get_no_reply) {
  Rig r(unlockedGates());
  r.advance(500);
  std::string f = frameFor("CGC,1,SYNC");
  f[3] = 'X';
  size_t m = r.mark();
  r.sendRaw(f);
  CHECK(r.since(m, "CGA,").empty());
  CHECK(!r.ctl->synced());
  r.advance(1000);
  CHECK_EQ(fieldOf(r.lastOf("CGS,"), 10), "1");  // rxCrcErr
  r.sendRaw("$" + std::string(300, 'Z') + "\n");
  r.advance(1000);
  CHECK_EQ(fieldOf(r.lastOf("CGS,"), 12), "1");  // rxOverflow
  CHECK_EQ(r.cmd("CGC,1,SYNC"), "CGA,1,OK,NONE");
  CHECK_EQ(r.cmd("CGX"), "CGA,-1,ERR,BAD_FORMAT");
  CHECK_EQ(r.cmd("CGC,x,PING"), "CGA,-1,ERR,BAD_FORMAT");
}

TEST(fault_injection_esr_leak_heat) {
  Rig r(unlockedGates());
  r.advance(500);
  r.syncArm(1);
  CHECK_EQ(r.cmd("CGC,3,ESR,2,1"), "CGA,3,OK,NONE");
  CHECK_EQ(r.hal.sr.q(2), 1);  // cell2 ESR -> Q2 -> ULN 3/16 -> H8_1.3
  CHECK_EQ(r.cmd("CGC,4,LEAK,1,1"), "CGA,4,OK,NONE");
  CHECK_EQ(r.cmd("CGC,5,LEAK,3,1"), "CGA,5,OK,NONE");
  CHECK_EQ(r.cmd("CGC,6,LEAK,4,1"), "CGA,6,ERR,CONCURRENCY");
  CHECK_EQ(r.hal.sr.storage, (1 << 2) | (1 << 7) | (1 << 5));
  r.advance(1000);
  std::string t = r.lastOf("CGT,");
  CHECK_EQ(fieldOf(t, 14), "2");  // logical esrMask (cell2)
  CHECK_EQ(fieldOf(t, 15), "5");  // logical leakMask (cell1 + cell3)
  // Room temperature: NTC saturated -> heating refused.
  CHECK_EQ(r.cmd("CGC,7,HEAT,1,40"), "CGA,7,ERR,TEMP_INVALID");
  r.setNtcC(1, 30.0);
  r.advance(200);
  CHECK_EQ(r.cmd("CGC,8,HEAT,1,200"), "CGA,8,ERR,CONCURRENCY");  // > MAX_HEAT_PWM
  CHECK_EQ(r.cmd("CGC,9,HEAT,1,40"), "CGA,9,OK,NONE");
  CHECK_EQ(r.hal.pwm[5], 40);  // cell1 heater = D5
  r.setNtcC(2, 30.0);
  r.advance(200);
  CHECK_EQ(r.cmd("CGC,10,HEAT,2,40"), "CGA,10,ERR,CONCURRENCY");  // one heater at a time
  // Heater soft limit.
  size_t m = r.mark();
  r.setNtcC(1, 52.5);
  r.advance(200);
  CHECK_EQ(r.hal.pwm[5], 0);
  CHECK(r.hasEvent(m, "HEAT_STOP", "TEMP_SOFT_LIMIT"));
  CHECK_EQ(r.ctl->trip(), 0);
}

TEST(heater_stops_when_ntc_becomes_unreadable) {
  Rig r(unlockedGates());
  r.setNtcC(4, 33.0);
  r.advance(500);
  r.syncArm(1);
  CHECK_EQ(r.cmd("CGC,3,HEAT,4,64"), "CGA,3,OK,NONE");
  CHECK_EQ(r.hal.pwm[3], 64);  // cell4 heater = D3
  size_t m = r.mark();
  r.setNtcRaw(4, 1023);  // open circuit (or cold): cannot be told apart
  r.advance(200);
  CHECK_EQ(r.hal.pwm[3], 0);
  CHECK(r.hasEvent(m, "HEAT_STOP", "TEMP_INVALID"));
}

TEST(over_temperature_trip_only_for_valid_readings) {
  Rig r(unlockedGates());
  r.advance(500);
  r.setNtcRaw(2, 1023);
  r.advance(400);
  CHECK_EQ(r.ctl->trip(), 0);  // saturated is not "hot"
  r.setNtcC(2, 61.0);
  r.advance(200);
  CHECK_EQ(r.ctl->trip(), cg::TRIP_OVER_TEMP);
  r.setNtcC(2, 46.0);
  r.advance(200);
  r.cmd("CGC,0,SYNC");
  CHECK_EQ(r.cmd("CGC,1,RESET"), "CGA,1,ERR,RESET_BLOCKED");  // re-arm only below 45 C
  r.setNtcC(2, 40.0);
  r.advance(200);
  CHECK_EQ(r.cmd("CGC,2,RESET"), "CGA,2,OK,NONE");
}

TEST(fault_timers_expire) {
  Rig r(unlockedGates());
  r.advance(500);
  int s = r.syncArm(1);
  r.cmd("CGC," + std::to_string(s++) + ",ESR,3,1");
  size_t m = r.mark();
  for (uint32_t t = 0; t < cg::cfg::ESR_MAX_MS + 2000; t += 1000) {
    r.advance(1000);
    r.cmd("CGC," + std::to_string(s++) + ",PING");
  }
  CHECK(r.hasEvent(m, "ESR_STOP", "TIMEOUT"));
  CHECK_EQ(r.ctl->outputs().esrMask, 0);
  CHECK_EQ(r.ctl->state(), cg::ST_ARMED);
}

TEST(aref_failure_locks_or_trips) {
  Rig r(unlockedGates());
  r.advance(500);
  r.hal.adc[cg::adc::BANDGAP] = 1023;
  r.advance(200);
  CHECK_EQ(r.ctl->state(), cg::ST_LOCKED);
  CHECK_EQ(r.ctl->trip(), 0);
  r.cmd("CGC,1,SYNC");
  CHECK_EQ(r.cmd("CGC,2,ARM"), "CGA,2,ERR,MEAS_INVALID");
  r.hal.adc[cg::adc::BANDGAP] = 450;
  r.advance(200);
  CHECK_EQ(r.cmd("CGC,3,ARM"), "CGA,3,OK,NONE");
  r.hal.adc[cg::adc::BANDGAP] = 200;
  r.advance(200);
  CHECK_EQ(r.ctl->trip(), cg::TRIP_AREF_INVALID);
  CHECK_EQ(fieldOf(r.lastOf("CGE,"), 3), "STATE");
}

TEST(tap_inversion_while_armed_trips) {
  Rig r(unlockedGates());
  r.advance(500);
  r.syncArm(1);
  r.setTaps(1200, 1000, 2000, 3000);  // cell2 = -0.2 V, no cell above limits
  r.advance(200);
  CHECK_EQ(r.ctl->trip(), cg::TRIP_TAP_INVERSION);
}

TEST(watchdog_reset_boots_tripped) {
  Rig r(unlockedGates(), cg::RESET_WATCHDOG);
  r.advance(600);
  CHECK_EQ(r.ctl->state(), cg::ST_TRIPPED);
  CHECK_EQ(r.ctl->trip(), cg::TRIP_WATCHDOG_RESET);
  CHECK(r.hasEvent(0, "BOOT", "WATCHDOG"));
  r.cmd("CGC,1,SYNC");
  CHECK_EQ(r.cmd("CGC,2,ARM"), "CGA,2,ERR,TRIPPED");
  CHECK_EQ(r.cmd("CGC,3,RESET"), "CGA,3,OK,NONE");
  CHECK_EQ(r.ctl->state(), cg::ST_READY);  // the reset cause is reported, it does not lock
  CHECK_EQ(r.ctl->selfTestFail(), 0);
}

TEST(stalled_loop_trips_when_armed) {
  Rig r(unlockedGates());
  r.advance(500);
  r.syncArm(1);
  r.hal.now += 900;  // loop did not run for 900 ms
  r.advance(0);
  CHECK_EQ(r.ctl->trip(), cg::TRIP_STALE_SAMPLE);
}

TEST(telemetry_rate_and_field_counts) {
  Rig r(lockedGates());
  size_t m = r.mark();
  r.advance(10000);
  std::vector<std::string> cgt = r.since(m, "CGT,");
  CHECK(cgt.size() >= 9 && cgt.size() <= 11);  // 1 Hz
  for (const std::string& t : cgt) CHECK_EQ(splitFields(t).size(), 23u);
  for (const std::string& s : r.since(m, "CGS,")) CHECK_EQ(splitFields(s).size(), 17u);
  for (const std::string& e : r.since(0, "CGE,")) CHECK_EQ(splitFields(e).size(), 8u);
  for (const std::string& v : r.since(0, "CGV,")) CHECK_EQ(splitFields(v).size(), 5u);
  // Consecutive telemetry seq numbers.
  for (size_t i = 1; i < cgt.size(); i++)
    CHECK_EQ(std::stoi(fieldOf(cgt[i], 1)), std::stoi(fieldOf(cgt[i - 1], 1)) + 1);
  // Room temperature NTC -> sentinel + SATURATED_OR_OPEN (code 1) for every cell.
  std::string t = cgt.back();
  for (int i = 7; i <= 10; i++) CHECK_EQ(fieldOf(t, i), "-32768");
  CHECK_EQ(fieldOf(t, 22), "85");  // 0b01010101
  CHECK_EQ(r.badFrames, 0);
}

TEST(worst_case_frame_lengths_fit_192) {
  cg::FrameBuilder fb;
  char out[256];
  fb.start("CGT");
  fb.addU(65535);
  fb.addU(4294967295UL);
  for (int i = 0; i < 8; i++) fb.addI(-32768);
  for (int i = 0; i < 3; i++) fb.addU(1);
  fb.addU(15);
  fb.addU(15);
  for (int i = 0; i < 4; i++) fb.addU(255);
  fb.addU(255);
  fb.addU(255);
  fb.addU(255);
  CHECK(!fb.overflow());
  CHECK(fb.render(out) <= 192);
  fb.start("CGS");
  fb.addU(65535);
  fb.addU(4294967295UL);
  fb.addP("SELF_TEST");
  fb.addU(255);
  fb.addU(1);
  fb.addU(255);
  fb.addU(999999);
  fb.addI(65535);
  for (int i = 0; i < 4; i++) fb.addU(65535);
  fb.addU(255);
  fb.addU(65535);
  fb.addU(65535);
  fb.addU(1023);
  CHECK(fb.render(out) <= 192);
  fb.start("CGE");
  fb.addU(65535);
  fb.addU(4294967295UL);
  fb.addP("DISCHARGE_START");
  fb.addU(4);
  fb.addI(-32768);
  fb.addI(-32768);
  fb.addP("HEARTBEAT_TIMEOUT");
  CHECK(fb.render(out) <= 192);
  fb.start("CGK");
  fb.addI(65535);
  fb.addP("MEASURED");
  fb.addP("SET_ME_BOARD_DATE_OPERATOR_PADDING_32");
  fb.addU(65535);
  fb.addU(65535);
  for (int i = 0; i < 4; i++) fb.addI(-2147483647L);
  for (int i = 0; i < 4; i++) fb.addI(-32768);
  fb.addU(65535);
  fb.addU(65535);
  CHECK(fb.render(out) <= 192);
}

TEST(bench_build_single_channel_pulse) {
  cg::Gates g = lockedGates();
  g.benchBuild = true;
  Rig r(g);
  r.setCells(0, 0, 0, 0);  // cells disconnected during bench tests
  r.advance(500);
  CHECK_EQ(r.ctl->state(), cg::ST_READY);
  r.syncArm(1);
  CHECK_EQ(r.cmd("CGC,3,CHARGE,1"), "CGA,3,ERR,HARDWARE_LOCKED");
  CHECK_EQ(r.cmd("CGC,4,BENCH,5,1"), "CGA,4,OK,NONE");
  CHECK_EQ(r.hal.sr.q(5), 1);
  CHECK_EQ(r.cmd("CGC,5,BENCH,6,1"), "CGA,5,ERR,CONCURRENCY");
  size_t m = r.mark();
  for (int i = 0; i < 6; i++) {
    r.advance(1000);
    r.cmd("CGC," + std::to_string(6 + i) + ",PING");
  }
  CHECK(r.hasEvent(m, "BENCH_OFF", "TIMEOUT"));
  CHECK_EQ(r.hal.sr.storage, 0);
  CHECK_EQ(r.cmd("CGC,20,BENCH,9,1"), "CGA,20,OK,NONE");
  CHECK(r.chargeOn());
  CHECK_EQ(r.cmd("CGC,21,TRIP"), "CGA,21,OK,NONE");
  CHECK(!r.chargeOn());
  CHECK(r.lastOf("CGV,").find(",256") != std::string::npos);
}

// ---- Measurement-path plausibility (harness) / temperature sensor faults --------------

TEST(charge_requires_harness_map_verification) {
  cg::Gates g = unlockedGates();
  g.mapVerified = false;  // relay, MOS and R17 verified, harness pairing not
  CHECK(!g.powerUnlocked());
  Rig r(g);
  r.setCells(300, 300, 300, 300);
  r.advance(500);
  // Every actuator class now depends on the harness map -> nothing is unlocked.
  CHECK_EQ(r.ctl->state(), cg::ST_LOCKED);
  r.cmd("CGC,1,SYNC");
  CHECK_EQ(r.cmd("CGC,2,ARM"), "CGA,2,ERR,HARDWARE_LOCKED");
  CHECK_EQ(r.cmd("CGC,3,CHARGE,1"), "CGA,3,ERR,NOT_ARMED");
  CHECK(!r.relayOn());
  CHECK_EQ(fieldOf(r.cmd("CGC,4,STATUS").empty() ? "" : r.lastOf("CGS,"), 6), "15");
}

TEST(charge_with_disconnected_harness_trips_no_response) {
  Rig r(unlockedGates());
  r.setTaps(0, 0, 0, 0);  // every 8-pin harness unplugged: 43k pull-downs read 0 V
  r.advance(500);
  r.syncArm(1);
  CHECK_EQ(r.cmd("CGC,3,CHARGE,1"), "CGA,3,OK,PENDING");  // an empty pack looks the same
  r.advance(100);
  CHECK(r.chargeOn());
  size_t m = r.mark();
  for (int i = 0; i < 3; i++) {
    r.advance(1000);
    r.cmd("CGC," + std::to_string(4 + i) + ",PING");
  }
  CHECK_EQ(r.ctl->trip(), cg::TRIP_CHARGE_NO_RESPONSE);
  CHECK(r.hasEvent(m, "TRIP", "CHARGE_NO_RESPONSE"));
  CHECK(!r.chargeOn());
  CHECK(!r.relayOn());
}

TEST(empty_pack_that_responds_keeps_charging) {
  Rig r(unlockedGates());
  r.setTaps(0, 0, 0, 0);
  r.advance(500);
  r.syncArm(1);
  r.cmd("CGC,3,CHARGE,1");
  r.advance(100);
  r.advance(1000);
  r.cmd("CGC,4,PING");
  r.setCells(60, 60, 60, 60);  // +240 mV pack within the window
  r.advance(1000);
  r.cmd("CGC,5,PING");
  r.advance(2000);
  r.cmd("CGC,6,PING");
  CHECK(r.chargeOn());
  CHECK_EQ(r.ctl->trip(), 0);
}

TEST(top_harness_unplugged_refuses_charge) {
  Rig r(unlockedGates());
  r.setTaps(600, 1200, 1800, 0);  // H1_1 (top tap) disconnected -> tap inversion
  r.advance(500);
  CHECK_EQ(r.ctl->state(), cg::ST_LOCKED);
  r.cmd("CGC,1,SYNC");
  CHECK_EQ(r.cmd("CGC,2,ARM"), "CGA,2,ERR,MEAS_INVALID");
}

TEST(harness_lost_while_charging_trips) {
  Rig r(unlockedGates());
  r.setCells(800, 800, 800, 800);
  r.advance(500);
  r.syncArm(1);
  r.cmd("CGC,3,CHARGE,1");
  r.advance(300);
  CHECK(r.chargeOn());
  size_t m = r.mark();
  r.setTaps(0, 0, 0, 0);  // all harnesses fall out at once: no inversion, only a step
  r.advance(200);
  CHECK_EQ(r.ctl->trip(), cg::TRIP_TAP_STEP);
  CHECK(r.hasEvent(m, "CHARGE_STOP", "TRIP"));
  CHECK(!r.chargeOn());
}

TEST(normal_charge_ramp_is_not_a_step) {
  Rig r(unlockedGates());
  r.setCells(800, 800, 800, 800);
  r.advance(500);
  int s = r.syncArm(1);
  r.cmd("CGC," + std::to_string(s++) + ",CHARGE,1");
  for (int k = 0; k < 20; k++) {  // rising pack, ESR insertion/removal steps of ~0.1 V
    double c = 800 + 20 * k - ((k % 5 == 0) ? 25 : 0);
    r.setCells(c, c, c, c);
    r.advance(200);
    if (k % 4 == 0) r.cmd("CGC," + std::to_string(s++) + ",PING");
  }
  CHECK(r.chargeOn());
  CHECK_EQ(r.ctl->trip(), 0);
}

TEST(ntc_short_blocks_and_trips_actuators) {
  Rig r(unlockedGates());
  r.setCells(800, 800, 800, 800);
  r.advance(500);
  r.syncArm(1);
  r.setNtcRaw(3, 0);  // cell3 NTC shorted after the self test: clearly a sensor fault
  r.advance(200);
  CHECK_EQ(r.cmd("CGC,3,CHARGE,1"), "CGA,3,ERR,TEMP_INVALID");
  CHECK_EQ(r.cmd("CGC,4,ESR,1,1"), "CGA,4,ERR,TEMP_INVALID");
  r.advance(1000);
  CHECK_EQ(fieldOf(r.lastOf("CGS,"), 6), "64");  // lockMask bit6 TEMP_SENSOR_FAULT
  r.setNtcC(3, 22.0);
  r.advance(200);
  CHECK_EQ(r.cmd("CGC,5,CHARGE,1"), "CGA,5,OK,PENDING");
  r.advance(100);
  CHECK(r.chargeOn());
  // A saturated reading (cold OR open) does not stop charging: indistinguishable.
  r.setNtcRaw(1, 1023);
  r.advance(200);
  CHECK(r.chargeOn());
  // A short during charging does.
  size_t m = r.mark();
  r.setNtcRaw(2, 2);
  r.advance(200);
  CHECK_EQ(r.ctl->trip(), cg::TRIP_TEMP_SENSOR_FAULT);
  CHECK(r.hasEvent(m, "TRIP", "TEMP_SENSOR_FAULT"));
  CHECK(!r.chargeOn());
}

TEST(ntc_out_of_range_during_discharge_trips) {
  Rig r(unlockedGates());
  r.advance(500);
  r.syncArm(1);
  r.cmd("CGC,3,DISCHARGE,1");
  r.advance(100);
  CHECK(r.dischargeOn());
  r.setNtcRaw(4, 6);  // converts to > 150 C: ADC_INVALID
  r.advance(200);
  CHECK_EQ(r.ctl->trip(), cg::TRIP_TEMP_SENSOR_FAULT);
  CHECK(!r.dischargeOn());
}

// ---- Power-on self test (POST) ----------------------------------------------------------

// fields of the CGE SELF_TEST event: requested = fail mask, commanded = warn mask
static std::vector<std::string> selfTestEvent(const Rig& r, size_t m = 0) {
  std::vector<std::string> found;
  for (const std::string& e : r.since(m, "CGE,"))
    if (splitFields(e)[3] == "SELF_TEST") found = splitFields(e);
  return found;
}

TEST(post_reports_pass_or_warnings_at_boot) {
  {
    Rig r(lockedGates());  // shipped default: all gates locked, NTC saturated at room temperature
    r.advance(500);
    std::vector<std::string> e = selfTestEvent(r);
    CHECK_EQ(e.size(), 8u);
    CHECK_EQ(e[5], "0");
    CHECK_EQ(e[6], std::to_string(cg::STW_NTC_SATURATED | cg::STW_CAL_NOMINAL | cg::STW_HW_LOCKED));
    CHECK_EQ(e[7], "WARN");
    CHECK_EQ(r.ctl->state(), cg::ST_LOCKED);
    // order: BOOT, STATE SELF_TEST, SELF_TEST, STATE LOCKED
    std::vector<std::string> ev = r.since(0, "CGE,");
    CHECK_EQ(splitFields(ev[2])[3], "SELF_TEST");
    CHECK_EQ(splitFields(ev[3])[7], "LOCKED");
    CHECK_EQ(splitFields(ev[2])[2], "400");  // 3 samples at 0 / 200 / 400 ms
  }
  {
    Rig r(unlockedGates());
    for (int c = 1; c <= 4; c++) r.setNtcC(c, 30.0);  // readable NTCs
    r.advance(500);
    std::vector<std::string> e = selfTestEvent(r);
    CHECK_EQ(e[5], "0");
    CHECK_EQ(e[6], std::to_string(cg::STW_CAL_NOMINAL));
    CHECK_EQ(r.ctl->state(), cg::ST_READY);
  }
}

TEST(post_fail_locks_until_selftest_passes) {
  Rig r(unlockedGates());
  r.setNtcRaw(3, 0);  // NTC shorted at power-on
  r.advance(500);
  std::vector<std::string> e = selfTestEvent(r);
  CHECK_EQ(e[5], std::to_string(cg::STF_NTC_FAULT));
  CHECK_EQ(e[7], "FAIL");
  CHECK_EQ(r.ctl->state(), cg::ST_LOCKED);
  CHECK_EQ(r.cmd("CGC,1,SYNC"), "CGA,1,OK,NONE");
  CHECK_EQ(r.cmd("CGC,2,ARM"), "CGA,2,ERR,SELF_TEST_FAILED");
  r.advance(1000);
  CHECK_EQ(std::stoi(fieldOf(r.lastOf("CGS,"), 6)) & 0x80, 0x80);  // lockMask bit7 SELF_TEST_FAILED
  // repairing the sensor alone does not unlock: the check has to be repeated
  r.setNtcC(3, 22.0);
  r.advance(400);
  CHECK_EQ(r.ctl->state(), cg::ST_LOCKED);
  size_t m = r.mark();
  CHECK_EQ(r.cmd("CGC,3,SELFTEST"), "CGA,3,OK,PENDING");
  CHECK_EQ(r.ctl->state(), cg::ST_SELF_TEST);
  CHECK_EQ(r.cmd("CGC,4,ARM"), "CGA,4,ERR,SELF_TEST_FAILED");
  r.advance(700);
  e = selfTestEvent(r, m);
  CHECK_EQ(e[5], "0");
  CHECK_EQ(e[7], "WARN");  // NTC saturated + nominal calibration
  CHECK_EQ(r.ctl->state(), cg::ST_READY);
  r.cmd("CGC,5,STATUS");
  CHECK_EQ(std::stoi(fieldOf(r.lastOf("CGS,"), 6)) & 0x80, 0);
  CHECK_EQ(r.cmd("CGC,6,ARM"), "CGA,6,OK,NONE");
}

TEST(post_detects_reference_inversion_and_unstable_adc) {
  {
    Rig r(unlockedGates());
    r.hal.adc[cg::adc::BANDGAP] = 300;  // AREF wrong at power-on
    r.advance(500);
    CHECK_EQ(std::stoi(selfTestEvent(r)[5]) & cg::STF_AREF, cg::STF_AREF);
    CHECK_EQ(std::stoi(selfTestEvent(r)[5]) & cg::STF_NTC_FAULT, 0);  // not blamed on the NTCs
    r.hal.adc[cg::adc::BANDGAP] = 450;  // recovers, but the failed check stays latched
    r.advance(1000);
    CHECK_EQ(r.ctl->state(), cg::ST_LOCKED);
  }
  {
    Rig r(unlockedGates());
    r.setTaps(1200, 2400, 1000, 4800);  // tap 3 below tap 2: harness order / open tap
    r.advance(500);
    CHECK_EQ(std::stoi(selfTestEvent(r)[5]), cg::STF_TAP_INVERSION);
  }
  {
    Rig r(unlockedGates());
    r.advance(100);
    r.hal.adc[1] += 20;  // tap 2 jumps by ~100 mV between POST samples (loose contact)
    r.advance(400);
    CHECK_EQ(std::stoi(selfTestEvent(r)[5]), cg::STF_ADC_UNSTABLE);
  }
  {
    Rig r(unlockedGates());
    r.setCells(0, 0, 0, 0);  // empty pack or no harness: a warning, not a failure
    r.advance(500);
    CHECK_EQ(selfTestEvent(r)[5], "0");
    CHECK_EQ(std::stoi(selfTestEvent(r)[6]) & cg::STW_PACK_NEAR_ZERO, cg::STW_PACK_NEAR_ZERO);
  }
}

TEST(post_rejects_implausible_calibration) {
  FakeHal hal;
  for (int i = 0; i < 4; i++) hal.adc[i] = rawFromTapMv(600.0 * (i + 1));  // stays below the OV trip
  cg::Calibration cal;
  cg::nominalCalibration(cal);
  cal.arefMv = 3000;  // typo in calibration.h
  cg::Controller ctl(hal, unlockedGates(), cal);
  ctl.begin(cg::RESET_POWER_ON);
  for (int t = 0; t <= 500; t += 10) {
    ctl.poll();
    hal.now += 10;
  }
  CHECK_EQ(ctl.selfTestFail() & cg::STF_CALIBRATION, cg::STF_CALIBRATION);
  CHECK_EQ(ctl.state(), cg::ST_LOCKED);
}

TEST(selftest_command_rules) {
  Rig r(unlockedGates());
  CHECK_EQ(r.cmd("CGC,1,SELFTEST"), "CGA,1,ERR,NOSYNC");
  CHECK_EQ(r.cmd("CGC,1,SYNC"), "CGA,1,OK,NONE");
  CHECK_EQ(r.cmd("CGC,2,SELFTEST"), "CGA,2,OK,PENDING");  // boot POST still running: its result follows
  r.advance(500);
  CHECK_EQ(r.cmd("CGC,3,ARM"), "CGA,3,OK,NONE");
  CHECK_EQ(r.cmd("CGC,4,SELFTEST"), "CGA,4,ERR,BAD_STATE");  // never while armed
  CHECK_EQ(r.cmd("CGC,5,TRIP"), "CGA,5,OK,NONE");
  CHECK_EQ(r.cmd("CGC,6,SELFTEST"), "CGA,6,ERR,TRIPPED");  // a trip stays latched
  CHECK_EQ(r.cmd("CGC,7,RESET"), "CGA,7,OK,NONE");
  CHECK_EQ(r.cmd("CGC,8,SELFTEST"), "CGA,8,OK,PENDING");
  CHECK_EQ(r.cmd("CGC,9,CHARGE,1"), "CGA,9,ERR,NOT_ARMED");
  CHECK_EQ(r.cmd("CGC,10,ARM"), "CGA,10,ERR,BAD_STATE");  // not while the check runs
  r.advance(600);
  CHECK_EQ(r.ctl->state(), cg::ST_READY);
}

TEST(watchdog_boot_reports_reset_cause_in_post) {
  Rig r(unlockedGates(), cg::RESET_WATCHDOG);
  r.advance(500);
  std::vector<std::string> e = selfTestEvent(r);
  CHECK_EQ(std::stoi(e[5]) & cg::STF_RESET_CAUSE, cg::STF_RESET_CAUSE);
  CHECK_EQ(e[7], "FAIL");
  CHECK_EQ(r.ctl->state(), cg::ST_TRIPPED);
}

int main(int argc, char** argv) {
  const char* filter = argc > 1 ? argv[1] : nullptr;
  int run = 0;
  for (const TestCase& t : registry()) {
    if (filter && !std::strstr(t.name, filter)) continue;
    g_current = t.name;
    int before = g_failures;
    t.fn();
    run++;
    std::printf("%s %s\n", g_failures == before ? "PASS" : "FAIL", t.name);
  }
  std::printf("\n%d tests, %d checks, %d failures\n", run, g_checks, g_failures);
  return g_failures ? 1 : 0;
}
