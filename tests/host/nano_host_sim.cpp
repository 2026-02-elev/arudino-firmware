// CellGuard host simulator - runs the firmware logic behind a line protocol
// Author: Yongho Ahn <nanhosoft@gmail.com>
//
// SIMULATED DEVICE. Built with CG_HOST_SIM_BUILD=1, so CGV.flags bit 9 is set
// and nothing produced here may be labelled as measured data.
//
// stdin, one command per line:
//   ADV <ms>                  advance simulated time (10 ms poll steps)
//   CELLS <c1> <c2> <c3> <c4> individual cell voltages in mV (cumulative taps derived)
//   TAPS <t1> <t2> <t3> <t4>  cumulative tap voltages in mV
//   NTC <cell> <degC>         NTC temperature for cell 1..4
//   NTCRAW <cell> <raw>       NTC ADC raw value (1023 = saturated/open)
//   BANDGAP <raw>             AREF sanity channel raw value (~450 normal)
//   TX <payload>              send "$<payload>*<crc>\n" to the Nano
//   TXRAW <text>              send text + "\n" as-is (corrupt frames etc.)
//   QUIT
// stdout: every frame the Nano sends, then "#DONE" after each input line.
// Options: --gates locked|unlocked|bench   --reset por|wdt|ext
#include <cstdio>
#include <cstring>
#include <iostream>
#include <sstream>
#include <string>

#include "rig.h"

using namespace cghost;

int main(int argc, char** argv) {
  std::string gatesArg = "locked";
  std::string resetArg = "por";
  for (int i = 1; i + 1 < argc; i++) {
    if (!std::strcmp(argv[i], "--gates")) gatesArg = argv[++i];
    else if (!std::strcmp(argv[i], "--reset")) resetArg = argv[++i];
  }
  cg::Gates g = gatesArg == "unlocked" ? unlockedGates() : lockedGates();
  if (gatesArg == "bench") g.benchBuild = true;
  g.hostSimBuild = true;
  uint8_t reset = resetArg == "wdt" ? cg::RESET_WATCHDOG : resetArg == "ext" ? cg::RESET_EXTERNAL : cg::RESET_POWER_ON;

  cg::Calibration cal;
  cg::nominalCalibration(cal);
  FakeHal hal;
  // Defaults: 1.2 V per cell, room-temperature (saturated) NTCs.
  for (int i = 0; i < 4; i++) hal.adc[i] = rawFromTapMv(1200.0 * (i + 1));
  for (int i = 4; i < 8; i++) hal.adc[i] = rawFromNtcC(22.0);
  cg::Controller ctl(hal, g, cal);
  ctl.begin(reset);

  auto out = [&]() {
    for (const std::string& line : hal.takeLines()) std::cout << line << "\n";
  };
  out();
  std::cout << "#DONE" << std::endl;

  std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream in(line);
    std::string op;
    in >> op;
    if (op == "QUIT") break;
    if (op == "ADV") {
      long ms = 0;
      in >> ms;
      uint32_t end = hal.now + (uint32_t)ms;
      for (;;) {
        ctl.poll();
        out();
        if (hal.now >= end) break;
        hal.now += 10;
      }
    } else if (op == "CELLS" || op == "TAPS") {
      double v[4] = {0, 0, 0, 0};
      in >> v[0] >> v[1] >> v[2] >> v[3];
      double acc = 0;
      for (int i = 0; i < 4; i++) {
        acc = op == "CELLS" ? acc + v[i] : v[i];
        hal.adc[i] = rawFromTapMv(acc);
      }
    } else if (op == "NTC") {
      int cell = 0;
      double c = 0;
      in >> cell >> c;
      if (cell >= 1 && cell <= 4) hal.adc[3 + cell] = rawFromNtcC(c);
    } else if (op == "NTCRAW") {
      int cell = 0, raw = 0;
      in >> cell >> raw;
      if (cell >= 1 && cell <= 4) hal.adc[3 + cell] = (uint16_t)raw;
    } else if (op == "BANDGAP") {
      int raw = 0;
      in >> raw;
      hal.adc[cg::adc::BANDGAP] = (uint16_t)raw;
    } else if (op == "TX" || op == "TXRAW") {
      std::string rest = line.size() > op.size() + 1 ? line.substr(op.size() + 1) : "";
      std::string bytes = op == "TX" ? frameFor(rest) : rest + "\n";
      for (char c : bytes) hal.rx.push_back(c);
      do {  // the firmware reads at most 64 bytes per poll
        ctl.poll();
        out();
      } while (!hal.rx.empty());
    } else if (!op.empty()) {
      std::cout << "#ERROR unknown input: " << op << "\n";
    }
    std::cout << "#DONE" << std::endl;
  }
  return 0;
}
