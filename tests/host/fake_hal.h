// CellGuard host test support - fake hardware layer and 74HC595 model
// Author: Yongho Ahn <nanhosoft@gmail.com>
//
// Lets the unmodified firmware logic (firmware/CellGuardNano/*.cpp) run on a
// PC. ADC inputs are set directly; pin writes, PWM duties and the 74HC595
// shift/latch sequence are recorded so tests can check physical outputs.
#pragma once
#include <cmath>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

#include "cg_hal.h"
#include "pinmap.h"

namespace cghost {

// Behavioural model of the 74HC595 as wired on PCB2 (/MR tied high).
struct ShiftRegister595 {
  uint8_t shift = 0xA5;    // random power-up contents (no reset pin)
  uint8_t storage = 0x5A;  // ditto
  uint8_t ser = 0, shcp = 0, stcp = 0, oeN = 1;
  int latchCount = 0;

  void onPin(uint8_t pin, uint8_t level) {
    using namespace cg::pin;
    if (pin == SR_DATA) ser = level;
    if (pin == SR_CLOCK) {
      if (!shcp && level) shift = (uint8_t)((shift << 1) | (ser & 1));  // Q0 <- DS, Qn <- Qn-1
      shcp = level;
    }
    if (pin == SR_LATCH) {
      if (!stcp && level) {
        storage = shift;
        latchCount++;
      }
      stcp = level;
    }
    if (pin == SR_OE_N) oeN = level;
  }
  // Output Qn: -1 = high impedance (/OE high), else 0/1.
  int q(int n) const { return oeN ? -1 : (storage >> n) & 1; }
};

class FakeHal : public cg::Hal {
 public:
  uint32_t now = 0;
  uint8_t level[20];
  bool written[20];
  uint8_t pwm[20];
  uint16_t adc[16];
  std::deque<char> rx;
  std::string tx;
  ShiftRegister595 sr;
  int wdtKicks = 0;
  std::vector<std::string> pinLog;  // "D9=1" in write order (power pins only)

  FakeHal() {
    for (int i = 0; i < 20; i++) {
      level[i] = 0;
      written[i] = false;
      pwm[i] = 0;
    }
    for (int i = 0; i < 16; i++) adc[i] = 0;
    adc[cg::adc::BANDGAP] = 450;  // 1.1 V against 2.5 V
  }

  uint32_t millis() override { return now; }
  void pinWrite(uint8_t pin, uint8_t lvl) override {
    level[pin] = lvl ? 1 : 0;
    written[pin] = true;
    sr.onPin(pin, level[pin]);
    if (pin == cg::pin::PACK_RELAY || pin == cg::pin::CHARGE_PMOS || pin == cg::pin::DISCHARGE_NMOS)
      pinLog.push_back("D" + std::to_string(pin) + "=" + std::to_string(level[pin]));
  }
  void pwmWrite(uint8_t pin, uint8_t duty) override {
    pwm[pin] = duty;
    level[pin] = duty ? 1 : 0;
    written[pin] = true;
  }
  uint16_t adcConvert(uint8_t ch) override { return adc[ch & 15]; }
  int rxRead() override {
    if (rx.empty()) return -1;
    char c = rx.front();
    rx.pop_front();
    return (unsigned char)c;
  }
  void txWrite(const char* d, size_t n) override { tx.append(d, n); }
  void watchdogKick() override { wdtKicks++; }
  uint16_t freeRam() override { return 0; }

  // Splits captured TX into complete lines and clears them.
  std::vector<std::string> takeLines() {
    std::vector<std::string> out;
    size_t pos;
    while ((pos = tx.find('\n')) != std::string::npos) {
      out.push_back(tx.substr(0, pos));
      tx.erase(0, pos + 1);
    }
    return out;
  }
};

// ---- Signal helpers (nominal calibration) ------------------------------------

inline uint16_t rawFromTapMv(double mv, double arefMv = 2500.0) {
  double v = mv * 43.0 / 90.0 / arefMv * 1023.0;
  if (v < 0) v = 0;
  if (v > 1023) v = 1023;
  return (uint16_t)std::lround(v);
}

inline uint16_t rawFromNtcC(double c, double arefMv = 2500.0) {
  double t = c + 273.15;
  double r = 10000.0 * std::exp(3950.0 * (1.0 / t - 1.0 / 298.15));
  double v = 5000.0 * r / (10000.0 + r);
  double raw = v / arefMv * 1023.0;
  if (raw > 1023) raw = 1023;
  return (uint16_t)std::lround(raw);
}

}  // namespace cghost
