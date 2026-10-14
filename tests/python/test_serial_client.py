# Pi-side client: framing, parsing, session sequencing, fusion
# Author: Yongho Ahn <nanhosoft@gmail.com>
import datetime as dt
import json
from pathlib import Path

import jsonschema
import pytest

import serial_client as sc

SCHEMA = json.loads((Path(__file__).resolve().parents[2] / "edge" / "schemas" / "normalized_sample_v1.schema.json").read_text())
UTC = dt.timezone.utc
T0 = dt.datetime(2026, 10, 14, 12, 0, 0, tzinfo=UTC)


def validate(record):
    jsonschema.validate(record, SCHEMA, format_checker=jsonschema.FormatChecker())


# ---- framing ----------------------------------------------------------------

def test_crc_known_vector():
    assert sc.crc16_ccitt_false(b"123456789") == 0x29B1


def test_encode_decode_roundtrip():
    frame = sc.encode_frame("CGC,1,PING")
    assert frame.startswith(b"$CGC,1,PING*") and frame.endswith(b"\n")
    assert sc.decode_line(frame) == "CGC,1,PING"
    assert sc.decode_line(frame[:-1] + b"\r\n") == "CGC,1,PING"


@pytest.mark.parametrize("bad", [
    "$CGC,1,PING*0000",           # CRC mismatch
    "CGC,1,PING*1234",            # no '$'
    "$CGC,1,PING",                # no CRC
    "$CGC,1*,PING*1234",          # delimiter inside payload
])
def test_decode_rejects(bad):
    with pytest.raises(sc.FrameError):
        sc.decode_line(bad)


def test_decode_rejects_lowercase_crc_and_long_frames():
    good = sc.encode_frame("CGC,1,STATUS").decode().strip()
    crc = good[-4:]
    if crc.lower() != crc:
        with pytest.raises(sc.FrameError):
            sc.decode_line(good[:-4] + crc.lower())
    long_payload = "CGT," + "9" * 190
    raw = sc.crc16_ccitt_false(long_payload.encode())
    with pytest.raises(sc.FrameError):
        sc.decode_line(f"${long_payload}*{raw:04X}")
    with pytest.raises(ValueError):
        sc.encode_frame("CGC,1," + "X" * 190)


def test_parse_field_counts_are_strict():
    with pytest.raises(sc.FrameError):
        sc.parse_message("CGA,1,OK")
    with pytest.raises(sc.FrameError):
        sc.parse_message("CGT,1,2,3")
    with pytest.raises(sc.FrameError):
        sc.parse_message("CGX,1")
    with pytest.raises(sc.FrameError):
        sc.parse_message("CGA,1,MAYBE,NONE")


CGT_SAMPLE = "CGT,7,7000,1201,1199,-32768,1203,-32768,4012,-32768,-32768,0,1,1,2,0,0,0,0,0,0,3,81"


def test_telemetry_decoding():
    t = sc.parse_message(CGT_SAMPLE)
    assert isinstance(t, sc.Telemetry)
    assert t.cell_mv == [1201, 1199, None, 1203]
    assert t.temp_cc == [None, 4012, None, None]
    assert t.temp_quality == ["SATURATED_OR_OPEN", "VALID", "SATURATED_OR_OPEN", "SATURATED_OR_OPEN"]
    assert t.discharge and not t.charge and t.armed
    assert t.esr_mask == 2
    assert t.voltage_quality_flags == ["ADC_SATURATED", "TAP_INVERSION"]
    assert t.voltage_quality_enum == "ADC_SATURATED"


def test_version_flags():
    v = sc.parse_message("CGV,0.1.0,1.0,PCB2-20260918-R2,512")
    assert v.flag("HOST_SIM_BUILD") and not v.flag("MAP_VERIFIED")


# ---- fusion -----------------------------------------------------------------

def _fuse(current, version="CGV,0.1.0,1.0,PCB2-20260918-R2,0", requested=None):
    tel = sc.parse_message(CGT_SAMPLE)
    status = sc.parse_message("CGS,7,7001,ACTIVE,0,1,0,300,12,20,0,0,0,1,0,850,451")
    req = requested or {"charge": False, "discharge": True, "esr": 2, "leak": 0, "heat": [0, 0, 0, 0]}
    return sc.fuse_sample(tel, T0, status, sc.parse_message(version), current, req, sc.FusionContext(run_id="r1"))


def test_missing_current_is_null_not_zero():
    rec = _fuse(sc.NoCurrentSensor().read(T0))
    assert rec["pack_current_a"] is None
    assert rec["current_quality"] == "INA219_UNAVAILABLE"
    validate(rec)


def test_current_time_alignment_never_uses_future_samples():
    future = sc.CurrentReading(-0.42, "VALID", T0 + dt.timedelta(milliseconds=50))
    assert _fuse(future)["pack_current_a"] is None
    assert _fuse(future)["current_quality"] == "MISSING"
    stale = sc.CurrentReading(-0.42, "VALID", T0 - dt.timedelta(seconds=5))
    assert _fuse(stale)["pack_current_a"] is None
    ok = sc.CurrentReading(-0.42, "VALID", T0 - dt.timedelta(milliseconds=120))
    rec = _fuse(ok)
    assert rec["pack_current_a"] == -0.42 and rec["current_quality"] == "VALID"
    validate(rec)


def test_measured_record_contents():
    rec = _fuse(sc.NoCurrentSensor().read(T0))
    assert rec["source"] == "measured_fault_injection"  # ESR mask set in CGT
    assert rec["physical_fault_verified"] is False
    assert rec["physical_harness_verified"] is False
    assert rec["cell_voltage_v"] == [1.201, 1.199, None, 1.203]
    assert rec["cumulative_tap_voltage_v"] == [1.201, 2.4, None, None]
    assert rec["cell_temperature_c"] == [None, 40.12, None, None]
    assert rec["pack_relay_commanded"] is True and rec["controller_state"] == "ACTIVE"
    assert rec["fault_requested"]["type"] == "ESR" and rec["fault_requested"]["cell_id"] == 2
    assert rec["fault_modeled_applied"] is None
    assert rec["voltage_quality"] == "ADC_SATURATED"


def test_host_sim_output_is_never_labelled_measured():
    rec = _fuse(sc.NoCurrentSensor().read(T0), version="CGV,0.1.0,1.0,PCB2-20260918-R2,513")
    assert rec["source"] == "synthetic"
    assert rec["physical_harness_verified"] is False  # even if the sim claims MAP_VERIFIED
    validate(rec)


# ---- session against the host-compiled firmware ------------------------------

class DroppingTransport(sc.Transport):
    """Loses the first N writes (simulated UART loss)."""

    def __init__(self, inner, drop=1, duplicate=False):
        self.inner, self.drop, self.duplicate = inner, drop, duplicate
        self.writes = 0

    def write(self, data):
        self.writes += 1
        if self.drop > 0:
            self.drop -= 1
            return
        self.inner.write(data)
        if self.duplicate:
            self.inner.write(data)

    def read_lines(self, timeout_s):
        return self.inner.read_lines(timeout_s)

    def now_utc(self):
        return self.inner.now_utc()

    def close(self):
        self.inner.close()


def test_session_retransmits_same_seq(sim_path):
    t = DroppingTransport(sc.SimTransport(sim_path), drop=1)
    s = sc.NanoSession(t)
    try:
        ack = s.command("SYNC")
        assert ack.ok and ack.seq == 1 and t.writes == 2
        ack = s.command("PING")
        assert ack.ok and ack.seq == 2
    finally:
        t.close()


def test_duplicate_delivery_is_not_executed_twice(sim_path):
    t = DroppingTransport(sc.SimTransport(sim_path, gates="unlocked"), drop=0, duplicate=True)
    s = sc.NanoSession(t)
    try:
        t.inner.control("ADV 600")
        assert s.command("SYNC").ok
        assert s.command("ARM").ok
        s.poll(0.05)
        arms = [m for _, m in s.messages(sc.Event) if m.code == "ARM"]
        acks = [m for _, m in s.messages(sc.Ack) if m.seq == 2]
        assert len(arms) == 1 and len(acks) == 2  # cached reply re-sent, command run once
    finally:
        t.close()


def test_collector_produces_schema_valid_records(sim_path):
    t = sc.SimTransport(sim_path)
    s = sc.NanoSession(t)
    c = sc.Collector(s, sc.NoCurrentSensor(), sc.FusionContext(run_id="sim-run"))
    try:
        assert s.command("SYNC").ok
        assert s.command("ARM").text == "BAD_STATE"  # still in SELF_TEST right after boot
        t.control("ADV 600")
        assert s.command("CAL").ok
        ack = s.command("ARM")
        assert not ack.ok and ack.text == "HARDWARE_LOCKED"  # default build
        for _ in range(5):
            s.command("PING")
            c.feed(s.poll(1.0))
        c.feed(s.poll(1.0))
        assert len(c.records) >= 4
        for rec in c.records:
            validate(rec)
            assert rec["source"] == "synthetic"  # host simulator, not hardware
            assert rec["cell_temperature_c"] == [None] * 4
            assert rec["temperature_quality"] == ["SATURATED_OR_OPEN"] * 4
            assert rec["pack_current_a"] is None
            assert rec["calibration_id"] == "NOMINAL_UNCALIBRATED"
            assert rec["controller_state"] == "LOCKED"
        assert s.crc_errors == 0
    finally:
        t.close()


def test_cli_refuses_actuation_without_supervision(sim_path, capsys):
    rc = sc.main(["--sim", sim_path, "send", "ARM"])
    assert rc == 2
    rc = sc.main(["--sim", sim_path, "send", "PING"])
    assert rc == 0
    assert "OK NONE" in capsys.readouterr().out


def test_cli_monitor_writes_jsonl(sim_path, tmp_path):
    out = tmp_path / "samples.jsonl"
    raw = tmp_path / "raw.log"
    assert sc.main(["--sim", sim_path, "monitor", "--seconds", "3", "--out", str(out), "--raw-log", str(raw)]) == 0
    rows = [json.loads(l) for l in out.read_text().splitlines()]
    assert len(rows) >= 2
    for r in rows:
        validate(r)
    assert all(l.split(" ", 1)[1].startswith("$") for l in raw.read_text().splitlines())
