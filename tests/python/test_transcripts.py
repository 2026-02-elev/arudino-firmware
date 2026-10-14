# Golden UART transcripts: firmware host simulator <-> Pi-side parser
# Author: Yongho Ahn <nanhosoft@gmail.com>
"""Runs tests/fixtures/*.transcript against the host-compiled firmware.

Transcript lines:
  @gates locked|unlocked|bench   @reset por|wdt|ext   (header)
  ! <sim control>     e.g. "! ADV 1000", "! CELLS 1200 1200 1200 1200"
  > <payload>         command sent as a CRC-correct frame
  >raw <bytes>        bytes sent verbatim (+ newline)
  < <regex>           some later payload must fully match (cursor moves past it)
  <! <regex>          no payload after the cursor may match
Every frame the simulator emits must pass the Pi parser (CRC, length, field count).
"""
import re
from pathlib import Path

import pytest

from serial_client import SimTransport, decode_line, parse_message

FIXTURES = sorted((Path(__file__).resolve().parents[1] / "fixtures").glob("*.transcript"))


def run_transcript(path: Path, sim_path: str) -> None:
    lines = path.read_text().splitlines()
    header = {k: v for k, v in (l[1:].split(None, 1) for l in lines if l.startswith("@"))}
    sim = SimTransport(sim_path, gates=header.get("gates", "locked"), reset=header.get("reset", "por"))
    payloads = []

    def ingest(frames):
        for raw in frames:
            if not raw.startswith("$"):
                continue
            assert len(raw) + 1 <= 192, raw
            payload = decode_line(raw)
            parse_message(payload)  # strict field count / type check
            payloads.append(payload)

    try:
        ingest(sim.read_lines(0))  # boot output
        cursor = 0
        for n, line in enumerate(lines, 1):
            where = f"{path.name}:{n}: {line}"
            if not line.strip() or line.startswith("#") or line.startswith("@"):
                continue
            if line.startswith("! "):
                ingest(sim.control(line[2:]))
                sim._pending.clear()
            elif line.startswith(">raw "):
                ingest(sim.control("TXRAW " + line[5:]))
                sim._pending.clear()
            elif line.startswith("> "):
                ingest(sim.control("TX " + line[2:]))
                sim._pending.clear()
            elif line.startswith("<! "):
                pat = re.compile(line[3:])
                bad = [p for p in payloads[cursor:] if pat.fullmatch(p)]
                assert not bad, f"{where}\n unexpected: {bad}"
            elif line.startswith("< "):
                pat = re.compile(line[2:])
                for i in range(cursor, len(payloads)):
                    if pat.fullmatch(payloads[i]):
                        cursor = i + 1
                        break
                else:
                    tail = "\n  ".join(payloads[cursor:][-15:])
                    pytest.fail(f"{where}\n not found after cursor; recent:\n  {tail}")
            else:
                pytest.fail(f"{where}: bad transcript syntax")
    finally:
        sim.close()


@pytest.mark.parametrize("path", FIXTURES, ids=[p.stem for p in FIXTURES])
def test_transcript(path, sim_path):
    run_transcript(path, sim_path)


def test_fixture_set_is_complete():
    assert len(FIXTURES) >= 7
