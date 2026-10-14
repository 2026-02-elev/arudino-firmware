# Minimal frame checker + simulator driver for the firmware's own tests
# Author: Yongho Ahn <nanhosoft@gmail.com>
"""Independent of the Pi collector (2026-02-elev/data-collector): the firmware
repository verifies its frames against docs/uart_protocol.md by itself."""
import subprocess
from typing import List

MAX_FRAME_BYTES = 192
FIELD_COUNTS = {"CGA": 4, "CGT": 23, "CGS": 17, "CGD": 10, "CGE": 8, "CGV": 5, "CGK": 16}
STATES = {"BOOT_SAFE", "SELF_TEST", "LOCKED", "READY", "ARMED", "ACTIVE", "TRIPPED"}


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def check_frame(line: str) -> str:
    """Returns the payload of a valid frame line; raises AssertionError otherwise."""
    assert len(line) + 1 <= MAX_FRAME_BYTES, f"frame too long: {line}"
    assert line.startswith("$") and len(line) >= 7 and line[-5] == "*", f"bad structure: {line}"
    payload, crc = line[1:-5], line[-4:]
    assert all(c in "0123456789ABCDEF" for c in crc), line
    assert all(0x20 <= ord(c) <= 0x7E and c not in "$*" for c in payload), line
    assert crc16_ccitt_false(payload.encode()) == int(crc, 16), f"CRC mismatch: {line}"
    fields = payload.split(",")
    assert fields[0] in FIELD_COUNTS, f"unknown frame type: {line}"
    assert len(fields) == FIELD_COUNTS[fields[0]], f"field count: {line}"
    if fields[0] == "CGA":
        assert fields[2] in ("OK", "ERR"), line
    if fields[0] == "CGS":
        assert fields[3] in STATES, line
    numeric = {"CGT": range(1, 23), "CGS": [1, 2] + list(range(4, 17)), "CGD": range(1, 10),
               "CGE": [1, 2, 4, 5, 6], "CGA": [1], "CGV": [4], "CGK": [1] + list(range(4, 16))}[fields[0]]
    for i in numeric:
        int(fields[i])
    return payload


class Sim:
    """Drives tests/host/build/nano_host_sim (one control line -> frames until #DONE)."""

    def __init__(self, path: str, gates: str = "locked", reset: str = "por"):
        self.p = subprocess.Popen([path, "--gates", gates, "--reset", reset], stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, text=True, bufsize=1)
        self.boot = self._until_done()

    def _until_done(self) -> List[str]:
        out = []
        for line in self.p.stdout:
            line = line.rstrip("\n")
            if line == "#DONE":
                return out
            assert not line.startswith("#ERROR"), line
            out.append(line)
        raise RuntimeError("simulator exited")

    def control(self, line: str) -> List[str]:
        self.p.stdin.write(line + "\n")
        self.p.stdin.flush()
        return self._until_done()

    def close(self) -> None:
        if self.p.poll() is None:
            self.p.stdin.write("QUIT\n")
            self.p.stdin.flush()
            self.p.wait(timeout=5)
