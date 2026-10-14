# CellGuard Pi-side INA219 reader (separate from the Nano UART client)
# Author: Yongho Ahn <nanhosoft@gmail.com>
"""INA219 pack-current reader for the Raspberry Pi (I2C on PCB2 H9_1).

Hardware preconditions (docs/known_limitations.md):
* The INA219 module is NOT in the purchase list - it must be sourced and wired.
* I2C alone is not enough: the shunt (VIN+/VIN-) must be inserted in series
  through PCB2 H4_1 (pin 1 = pack/relay side, pin 2 = charge/discharge side).
* The shunt value, the install direction and the sign must be measured before
  ``current_a`` is trusted. Until then use ``NoCurrentSensor`` and record null.

Sign contract of the data set: + = charging the pack, - = discharging. Set
``sign`` to -1 if the module is installed the other way round.
"""
from __future__ import annotations

import datetime as dt
from typing import Optional

from serial_client import CurrentReading, CurrentSource

REG_CONFIG = 0x00
REG_SHUNT_VOLTAGE = 0x01
REG_BUS_VOLTAGE = 0x02


class Ina219(CurrentSource):
    def __init__(self, bus: int = 1, address: int = 0x40, shunt_ohm: float = 0.1, sign: int = 1,
                 max_abs_a: float = 1.0):
        from smbus2 import SMBus  # lazy import: only on the Pi

        self._bus = SMBus(bus)
        self.address = address
        self.shunt_ohm = shunt_ohm  # MEASURE the module's shunt; 0.1 R is only the common default
        self.sign = 1 if sign >= 0 else -1
        self.max_abs_a = max_abs_a
        # 32 V range, /8 PGA (+-320 mV), 12-bit, continuous shunt+bus.
        self._write(REG_CONFIG, 0x399F)

    def _write(self, reg: int, value: int) -> None:
        self._bus.write_i2c_block_data(self.address, reg, [(value >> 8) & 0xFF, value & 0xFF])

    def _read_signed(self, reg: int) -> int:
        hi, lo = self._bus.read_i2c_block_data(self.address, reg, 2)
        v = (hi << 8) | lo
        return v - 0x10000 if v & 0x8000 else v

    def read(self, at_utc: Optional[dt.datetime] = None) -> CurrentReading:
        sampled = dt.datetime.now(dt.timezone.utc)
        try:
            shunt_v = self._read_signed(REG_SHUNT_VOLTAGE) * 10e-6  # 10 uV / LSB
        except OSError:
            return CurrentReading(None, "I2C_ERROR", sampled)
        current = self.sign * shunt_v / self.shunt_ohm
        if abs(current) > self.max_abs_a:
            return CurrentReading(None, "OUT_OF_RANGE", sampled)
        return CurrentReading(current, "VALID", sampled)
