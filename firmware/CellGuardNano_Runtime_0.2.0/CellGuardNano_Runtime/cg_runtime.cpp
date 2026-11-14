#include "cg_runtime.h"
#include "cg_crc16.h"

namespace cg {
namespace {
const uint16_t MAXIMUM[RK_COUNT] PROGMEM = {15, 16383, 1, 1, 128, 300, 600, 1800};
const uint16_t DEFAULT[RK_COUNT] PROGMEM = {0, 0, 0, 0, 32, 5, 4, 75};
const uint16_t BASE = 768;
const uint8_t STRIDE = 32, SIZE = 24, COMMIT = 0xA5;

uint16_t word(const uint8_t* p) { return (uint16_t)p[0] | (uint16_t)p[1] << 8; }
void putWord(uint8_t* p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
uint16_t flashWord(const uint16_t* p) {
  const uint8_t* b = (const uint8_t*)p;
  return (uint16_t)pgm_read_byte(b) | (uint16_t)pgm_read_byte(b + 1) << 8;
}
bool permitted(uint8_t key, uint16_t v) {
  return key < RK_COUNT && v <= flashWord(MAXIMUM + key) && (key < RK_HEAT_PWM || v != 0);
}
bool valid(const uint8_t* b) {
  if (b[0] != COMMIT || b[1] != 0xC9 || b[2] != 1 || b[3] != 0x52 ||
      crc16((const char*)b + 1, 21) != word(b + 22)) return false;
  for (uint8_t i = 0; i < RK_COUNT; i++) if (!permitted(i, word(b + 6 + 2 * i))) return false;
  return true;
}
void read(Hal& hal, uint8_t slot, uint8_t* b) {
  for (uint8_t i = 0; i < SIZE; i++) b[i] = hal.nvRead(BASE + STRIDE * slot + i);
}
}

RuntimeSettings::RuntimeSettings() : generation(0), stored(0), slot_(255) {
  for (uint8_t i = 0; i < RK_COUNT; i++) value[i] = flashWord(DEFAULT + i);
}

void RuntimeSettings::load(Hal& hal) {
  uint8_t a[SIZE], b[SIZE];
  read(hal, 0, a); read(hal, 1, b);
  bool av = valid(a), bv = valid(b);
  if (!av && !bv) {
    defaults();
    generation = 0;
    slot_ = 255;
    stored = 0;
    for (uint8_t i = 0; i < SIZE; i++) if (a[i] != 255 || b[i] != 255) stored = 3;
    return;
  }
  slot_ = bv && (!av || (int16_t)(word(b + 4) - word(a + 4)) > 0) ? 1 : 0;
  const uint8_t* chosen = slot_ ? b : a;
  generation = word(chosen + 4);
  for (uint8_t i = 0; i < RK_COUNT; i++) value[i] = word(chosen + 6 + 2 * i);
  stored = 1;
}

bool RuntimeSettings::set(uint8_t key, uint16_t v) {
  if (stored == 3 || key < 1 || !permitted(key - 1, v)) return false;
  if (value[key - 1] != v) { value[key - 1] = v; stored = 2; }
  return true;
}

void RuntimeSettings::defaults() {
  for (uint8_t i = 0; i < RK_COUNT; i++) value[i] = flashWord(DEFAULT + i);
  stored = 2;
}

bool RuntimeSettings::save(Hal& hal) {
  if (stored == 1) return true;
  if (stored == 3) return false;  // explicit DEFAULTS or CONF is required first
  uint8_t b[SIZE];
  b[0] = COMMIT; b[1] = 0xC9; b[2] = 1; b[3] = 0x52;
  uint16_t next = generation + 1;
  putWord(b + 4, next);
  for (uint8_t i = 0; i < RK_COUNT; i++) putWord(b + 6 + 2 * i, value[i]);
  putWord(b + 22, crc16((const char*)b + 1, 21));
  uint8_t target = slot_ == 0 ? 1 : 0;
  uint16_t addr = BASE + STRIDE * target;
  if (!hal.nvUpdate(addr, 0)) return false;
  for (uint8_t i = 1; i < SIZE; i++) if (!hal.nvUpdate(addr + i, b[i])) return false;
  for (uint8_t i = 1; i < SIZE; i++) if (hal.nvRead(addr + i) != b[i]) return false;
  if (!hal.nvUpdate(addr, COMMIT)) return false;
  for (uint8_t i = 0; i < SIZE; i++) if (hal.nvRead(addr + i) != b[i]) return false;
  generation = next; slot_ = target; stored = 1;
  return true;
}

}  // namespace cg
