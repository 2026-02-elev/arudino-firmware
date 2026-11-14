// Persistent runtime permissions and recorded test evidence. No output state is saved.
#pragma once
#include <stdint.h>
#include "cg_hal.h"

namespace cg {

enum RuntimeKey : uint8_t {
  RK_ENABLED = 0, RK_PASSED, RK_DECLARED, RK_PROFILE,
  RK_HEAT_PWM, RK_HEAT_SECONDS, RK_ESR_SECONDS, RK_LEAK_SECONDS,
  RK_COUNT
};

// enabled: POWER=1, ESR=2, LEAK=4, HEAT=8.
// passed: charge0/drain1/ESR cells2..5/LEAK6..9/HEAT10..13; host evidence only.
// declared: bit0 external thermal cutoff declaration; not an actuator permission.
// profile: 0=PTEST, 1=bounded operation with ESR/LEAK/HEAT commands.
class RuntimeSettings {
 public:
  RuntimeSettings();
  void load(Hal& hal);
  bool set(uint8_t key, uint16_t value);  // wire keys are 1..8
  void defaults();
  bool save(Hal& hal);
  uint16_t value[RK_COUNT];
  uint16_t generation;
  // 0=blank/default; 1=valid saved value; 2=unsaved RAM; 3=corrupt/nonblank.
  uint8_t stored;
 private:
  uint8_t slot_;
};

}  // namespace cg
