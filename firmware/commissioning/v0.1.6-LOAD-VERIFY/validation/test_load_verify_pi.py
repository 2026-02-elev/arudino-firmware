#!/usr/bin/env python3
"""No-device checks for the Pi serial orchestration module."""
import importlib.util
import pathlib

path = pathlib.Path(__file__).resolve().parents[1] / "CellGuardNano_LoadVerify" / "cellguard_cycle.py"
spec = importlib.util.spec_from_file_location("cellguard_cycle", path)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)

# Verbatim proven UART command and ACK from the physical-board capture.
assert mod.frame("SYNC", 1) == b"$CGC,1,SYNC*5FC9\n"
assert mod.parse_line(b"$CGA,1,OK,NONE*E9B3") == ["CGA", "1", "OK", "NONE"]
assert mod.parse_line(mod.frame("RAMP,400", 3).strip()) == ["CGC", "3", "RAMP", "400"]
assert mod.parse_line(mod.frame("DRAIN,150", 4).strip()) == ["CGC", "4", "DRAIN", "150"]
assert mod.parse_line(b"$CGA,1,OK,NONE*FFFF") is None
assert mod.parse_line(b"$CGA,1,OK,NONE*ffff") is None
assert mod.VERSION == "0.1.6-LOAD-VERIFY"

assert mod.checkpoints(142, 400, 100) == [200, 300, 400]
assert mod.checkpoints(301, 500, 100) == [400, 500]
assert mod.checkpoints(450, 500, 100) == [500]
assert mod.checkpoints(501, 500, 100) == []
assert mod.checkpoints(142, 250, 100) == [200, 250]

mod.verify_voltage("RAMP", 200, (126, 134, 134, 142), (192, 200, 200, 208))
mod.verify_voltage("DRAIN", 120, (192, 200, 200, 208), (112, 120, 128, 120))

for kind, target, before, after in (
    ("RAMP", 300, (200, 200, 200, 200), (301, 301, 301, 200)),
    ("DRAIN", 120, (200, 200, 200, 200), (100, 100, 100, 200)),
    ("DRAIN", 120, (200, 200, 200, 200), (192, 200, 200, 200)),
):
    try:
        mod.verify_voltage(kind, target, before, after)
        raise AssertionError(f"Should reject bad stage: {kind}, {after}")
    except mod.Aborted:
        pass

print("PASS: 0.1.6 Pi CRC/frame parsing, adaptive targets, bidirectional voltage acceptance")
