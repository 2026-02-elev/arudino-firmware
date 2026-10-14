// CellGuard host test support - controller + fake hardware in one object
// Author: Yongho Ahn <nanhosoft@gmail.com>
#pragma once
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "cg_controller.h"
#include "cg_crc16.h"
#include "fake_hal.h"

namespace cghost {

inline cg::Gates lockedGates() {
  cg::Gates g = {};
  return g;  // everything false = the shipped default
}

inline cg::Gates unlockedGates() {
  cg::Gates g = {};
  g.mapVerified = g.thermalProtectionVerified = g.packRelayVerified = true;
  g.esrRelayVerified = g.powerMosVerified = g.r17Verified = true;
  return g;
}

inline std::string frameFor(const std::string& payload) {
  char crc[8];
  std::snprintf(crc, sizeof(crc), "%04X", cg::crc16(payload.data(), payload.size()));
  return "$" + payload + "*" + crc + "\n";
}

// Returns the payload of "$PAYLOAD*CRC" after checking CRC; "" if invalid.
inline std::string checkedPayload(const std::string& line) {
  if (line.size() < 7 || line[0] != '$' || line[line.size() - 5] != '*') return "";
  std::string p = line.substr(1, line.size() - 6);
  char crc[8];
  std::snprintf(crc, sizeof(crc), "%04X", cg::crc16(p.data(), p.size()));
  if (line.substr(line.size() - 4) != crc) return "";
  return p;
}

inline std::vector<std::string> splitFields(const std::string& s) {
  std::vector<std::string> out;
  size_t start = 0, pos;
  while ((pos = s.find(',', start)) != std::string::npos) {
    out.push_back(s.substr(start, pos - start));
    start = pos + 1;
  }
  out.push_back(s.substr(start));
  return out;
}

class Rig {
 public:
  FakeHal hal;
  cg::Gates gates;
  cg::Calibration cal;
  cg::Controller* ctl;
  std::vector<std::string> log;  // every received payload (CRC-checked)
  int badFrames = 0;
  int maxFrameLen = 0;

  explicit Rig(const cg::Gates& g, uint8_t resetFlags = cg::RESET_POWER_ON, bool defaultSignals = true) : gates(g) {
    cg::nominalCalibration(cal);
    if (defaultSignals) {
      setCells(1200, 1200, 1200, 1200);
      for (int c = 1; c <= 4; c++) setNtcC(c, 22.0);  // room temperature: saturated
    }
    ctl = new cg::Controller(hal, gates, cal);
    ctl->begin(resetFlags);
    collect();
  }
  ~Rig() { delete ctl; }
  Rig(const Rig&) = delete;
  Rig& operator=(const Rig&) = delete;

  void setTaps(double t1, double t2, double t3, double t4) {
    hal.adc[0] = rawFromTapMv(t1);
    hal.adc[1] = rawFromTapMv(t2);
    hal.adc[2] = rawFromTapMv(t3);
    hal.adc[3] = rawFromTapMv(t4);
  }
  void setCells(double c1, double c2, double c3, double c4) { setTaps(c1, c1 + c2, c1 + c2 + c3, c1 + c2 + c3 + c4); }
  void setNtcC(int cell, double c) { hal.adc[3 + cell] = rawFromNtcC(c); }
  void setNtcRaw(int cell, uint16_t raw) { hal.adc[3 + cell] = raw; }

  void collect() {
    for (const std::string& line : hal.takeLines()) {
      if ((int)line.size() + 1 > maxFrameLen) maxFrameLen = (int)line.size() + 1;
      std::string p = checkedPayload(line);
      if (p.empty()) badFrames++;
      else log.push_back(p);
    }
  }

  // Advances simulated time in 10 ms steps, polling the controller.
  void advance(uint32_t ms) {
    uint32_t end = hal.now + ms;
    do {
      ctl->poll();
      collect();
      if (hal.now >= end) break;
      hal.now += 10;
    } while (true);
  }

  // Sends a command payload and returns the matching CGA payload ("" if none).
  std::string cmd(const std::string& payload) {
    size_t mark = log.size();
    for (char c : frameFor(payload)) hal.rx.push_back(c);
    pollUntilRxEmpty();
    for (size_t i = mark; i < log.size(); i++)
      if (log[i].rfind("CGA,", 0) == 0) return log[i];
    return "";
  }

  void sendRaw(const std::string& bytes) {
    for (char c : bytes) hal.rx.push_back(c);
    pollUntilRxEmpty();
  }

  void pollUntilRxEmpty() {
    do {  // the firmware reads at most 64 bytes per poll
      ctl->poll();
      collect();
    } while (!hal.rx.empty());
  }

  size_t mark() const { return log.size(); }
  std::vector<std::string> since(size_t m, const std::string& prefix = "") const {
    std::vector<std::string> out;
    for (size_t i = m; i < log.size(); i++)
      if (prefix.empty() || log[i].rfind(prefix, 0) == 0) out.push_back(log[i]);
    return out;
  }
  // Event with this code (and optional reason) logged after mark m?
  bool hasEvent(size_t m, const std::string& code, const std::string& reason = "") const {
    for (const std::string& e : since(m, "CGE,")) {
      std::vector<std::string> f = splitFields(e);
      if (f.size() == 8 && f[3] == code && (reason.empty() || f[7] == reason)) return true;
    }
    return false;
  }
  std::string lastOf(const std::string& prefix) const {
    for (size_t i = log.size(); i-- > 0;)
      if (log[i].rfind(prefix, 0) == 0) return log[i];
    return "";
  }

  // Sync + arm with the given seq start; returns next seq.
  int syncArm(int seq = 1) {
    cmd("CGC," + std::to_string(seq) + ",SYNC");
    cmd("CGC," + std::to_string(seq + 1) + ",ARM");
    return seq + 2;
  }

  bool chargeOn() const { return hal.level[cg::pin::CHARGE_PMOS] == 0; }
  bool dischargeOn() const { return hal.level[cg::pin::DISCHARGE_NMOS] == 1; }
  bool relayOn() const { return hal.level[cg::pin::PACK_RELAY] == 1; }
};

}  // namespace cghost
