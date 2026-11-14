// CellGuard runtime permissions replace the former CG_HW_* compile-time gates.
// Author: Yongho Ahn <nanhosoft@gmail.com>
#pragma once
// No feature-enabling #define exists here. Use FLAGS / CONF / SAVE over UART.
// RuntimeSettings separates user permission, host-recorded test evidence and
// external hardware declarations. An enable bit never asserts a physical check.
// All electrical, sensor, heartbeat, timing and output interlocks are permanent.
// Changing flags cannot bypass them. Configuration is journaled in EEPROM;
// outputs, ARM, session readiness and trip acknowledgement are never persisted.
