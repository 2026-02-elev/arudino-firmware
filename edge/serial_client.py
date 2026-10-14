#!/usr/bin/env python3
# CellGuard Pi-side UART client for the Nano firmware (protocol v1.0)
# Author: Yongho Ahn <nanhosoft@gmail.com>
"""Raspberry Pi / PC client for the CellGuard Nano UART protocol v1.0.

* 115200 8N1, ``$<payload>*<CRC16>\\n`` frames, CRC-16/CCITT-FALSE.
* Command sequencing with same-seq retransmission and ACK matching.
* Strict parsers for CGA/CGT/CGS/CGD/CGE/CGV/CGK.
* Fusion of Nano telemetry with an *independent* INA219 reading into
  ``normalized_sample_v1`` records.

The INA219 is read by the Pi over I2C, never by the Nano. This module only
defines the interface (:class:`CurrentSource`); the real driver lives in
``ina219_driver.py`` and is never imported by the tests.

ACK ``OK`` means "accepted", not "the relay/MOSFET/heater physically switched".
Every output field from the Nano is a commanded state.
"""
from __future__ import annotations

import argparse
import dataclasses
import datetime as dt
import json
import subprocess
import sys
import time
from typing import Callable, Dict, Iterable, List, Optional, Sequence, Tuple, Union

PROTOCOL_VERSION = "1.0"
MAX_FRAME_BYTES = 192
INVALID_I16 = -32768

STATE_NAMES = ("BOOT_SAFE", "SELF_TEST", "LOCKED", "READY", "ARMED", "ACTIVE", "TRIPPED")
TRIP_NAMES = {
    0: "NONE", 1: "PACK_OV", 2: "CELL_OV", 3: "OVER_TEMP", 4: "HEARTBEAT_TIMEOUT",
    5: "ADC_SATURATED", 6: "TAP_INVERSION", 7: "AREF_INVALID", 8: "HOST_TRIP",
    9: "WATCHDOG_RESET", 10: "BROWNOUT_RESET", 11: "STALE_SAMPLE", 12: "INTERNAL",
}
TEMP_QUALITY = ("VALID", "SATURATED_OR_OPEN", "SHORT_OR_LOW", "ADC_INVALID")
VQ_BITS = {"ADC_SATURATED": 1, "TAP_INVERSION": 2, "AREF_INVALID": 4, "STALE": 8, "PACK_NEAR_ZERO": 16}
CGV_FLAG_BITS = {
    "MAP_VERIFIED": 0, "THERMAL_PROTECTION_VERIFIED": 1, "CURRENT_SENSOR_DECLARED": 2,
    "PACK_RELAY_VERIFIED": 3, "ESR_RELAY_VERIFIED": 4, "POWER_MOS_VERIFIED": 5, "R17_VERIFIED": 6,
    "NTC_HW_REVISED": 7, "BENCH_BUILD": 8, "HOST_SIM_BUILD": 9, "POWER_UNLOCKED": 10,
    "ESR_UNLOCKED": 11, "LEAK_UNLOCKED": 12, "HEAT_UNLOCKED": 13,
}
ACTUATION_COMMANDS = {"ARM", "RESET", "CHARGE", "DISCHARGE", "ESR", "LEAK", "HEAT", "BENCH"}


# ---------------------------------------------------------------------------
# CRC and framing
# ---------------------------------------------------------------------------

def crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, xorout 0."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def encode_frame(payload: str) -> bytes:
    raw = payload.encode("ascii")
    if b"$" in raw or b"*" in raw or b"\n" in raw:
        raise ValueError("payload must not contain '$', '*' or newline")
    frame = b"$" + raw + b"*" + f"{crc16_ccitt_false(raw):04X}".encode() + b"\n"
    if len(frame) > MAX_FRAME_BYTES:
        raise ValueError(f"frame is {len(frame)} bytes, limit {MAX_FRAME_BYTES}")
    return frame


class FrameError(ValueError):
    pass


def decode_line(line: Union[str, bytes]) -> str:
    """Validates one received line and returns its payload. Raises FrameError."""
    if isinstance(line, bytes):
        try:
            line = line.decode("ascii")
        except UnicodeDecodeError as exc:
            raise FrameError("non-ASCII bytes") from exc
    line = line.rstrip("\n")
    if line.endswith("\r"):
        line = line[:-1]
    if len(line) + 1 > MAX_FRAME_BYTES:
        raise FrameError("frame too long")
    if not line.startswith("$") or len(line) < 7 or line[-5] != "*":
        raise FrameError("bad frame structure")
    payload, crc_text = line[1:-5], line[-4:]
    if "*" in payload or "$" in payload:
        raise FrameError("delimiter inside payload")
    if any(c not in "0123456789ABCDEF" for c in crc_text):
        raise FrameError("CRC must be 4 uppercase hex digits")
    if any(not (0x20 <= ord(c) <= 0x7E) for c in payload):
        raise FrameError("non-printable payload")
    if crc16_ccitt_false(payload.encode("ascii")) != int(crc_text, 16):
        raise FrameError("CRC mismatch")
    return payload


# ---------------------------------------------------------------------------
# Message types
# ---------------------------------------------------------------------------

@dataclasses.dataclass
class Ack:
    seq: int
    ok: bool
    text: str  # detail for OK, reason for ERR


@dataclasses.dataclass
class Telemetry:
    seq: int
    millis: int
    cell_mv: List[Optional[int]]
    temp_cc: List[Optional[int]]
    charge: bool
    discharge: bool
    armed: bool
    esr_mask: int
    leak_mask: int
    heat: List[int]
    trip: int
    voltage_quality: int
    temp_quality_mask: int

    @property
    def temp_quality(self) -> List[str]:
        return [TEMP_QUALITY[(self.temp_quality_mask >> (2 * i)) & 3] for i in range(4)]

    @property
    def voltage_quality_flags(self) -> List[str]:
        return [name for name, bit in VQ_BITS.items() if self.voltage_quality & bit]

    @property
    def voltage_quality_enum(self) -> str:
        vq = self.voltage_quality
        if vq & VQ_BITS["AREF_INVALID"]:
            return "AREF_INVALID"
        if vq & VQ_BITS["ADC_SATURATED"]:
            return "ADC_SATURATED"
        if vq & VQ_BITS["TAP_INVERSION"]:
            return "TAP_INVERSION"
        if vq & VQ_BITS["STALE"]:
            return "MISSING"
        return "VALID"


@dataclasses.dataclass
class Status:
    seq: int
    millis: int
    state: str
    trip: int
    relay: bool
    lock_mask: int
    hb_age_ms: int
    last_cmd_seq: int
    rx_ok: int
    rx_crc_err: int
    rx_format_err: int
    rx_overflow: int
    reset_flags: int
    loop_overruns: int
    free_ram: int
    bandgap_raw: int


@dataclasses.dataclass
class RawAdc:
    seq: int
    raw: List[int]  # A0..A7


@dataclasses.dataclass
class Event:
    event_seq: int
    millis: int
    code: str
    cell_id: int
    requested: int
    commanded: int
    reason: str


@dataclasses.dataclass
class Version:
    firmware: str
    protocol: str
    map_version: str
    flags: int

    def flag(self, name: str) -> bool:
        return bool(self.flags >> CGV_FLAG_BITS[name] & 1)


@dataclasses.dataclass
class CalibrationInfo:
    seq: int
    source: str
    cal_id: str
    aref_mv: int
    v5_mv: int
    gain_ppm: List[int]
    offset_mv: List[int]
    ntc_b: int
    ntc_r25: int


Message = Union[Ack, Telemetry, Status, RawAdc, Event, Version, CalibrationInfo]
FIELD_COUNTS = {"CGA": 4, "CGT": 23, "CGS": 17, "CGD": 10, "CGE": 8, "CGV": 5, "CGK": 16}


def _int(text: str) -> int:
    if not text or not (text.isdigit() or (text[0] == "-" and text[1:].isdigit())):
        raise FrameError(f"not an integer: {text!r}")
    return int(text)


def _opt(value: int) -> Optional[int]:
    return None if value == INVALID_I16 else value


def parse_message(payload: str) -> Message:
    f = payload.split(",")
    kind = f[0]
    if kind not in FIELD_COUNTS:
        raise FrameError(f"unknown frame type {kind!r}")
    if len(f) != FIELD_COUNTS[kind]:
        raise FrameError(f"{kind} expects {FIELD_COUNTS[kind]} fields, got {len(f)}")
    if kind == "CGA":
        if f[2] not in ("OK", "ERR"):
            raise FrameError("CGA status must be OK or ERR")
        return Ack(_int(f[1]), f[2] == "OK", f[3])
    if kind == "CGT":
        n = [_int(x) for x in f[1:]]
        temps_q = n[21]
        temps = [_opt(n[6 + i]) if ((temps_q >> (2 * i)) & 3) == 0 else None for i in range(4)]
        return Telemetry(
            seq=n[0], millis=n[1], cell_mv=[_opt(v) for v in n[2:6]], temp_cc=temps,
            charge=bool(n[10]), discharge=bool(n[11]), armed=bool(n[12]), esr_mask=n[13], leak_mask=n[14],
            heat=n[15:19], trip=n[19], voltage_quality=n[20], temp_quality_mask=n[21])
    if kind == "CGS":
        n = [_int(x) for x in f[4:]]
        if f[3] not in STATE_NAMES:
            raise FrameError(f"unknown state {f[3]!r}")
        return Status(_int(f[1]), _int(f[2]), f[3], n[0], bool(n[1]), n[2], n[3], n[4], n[5], n[6], n[7], n[8],
                      n[9], n[10], n[11], n[12])
    if kind == "CGD":
        return RawAdc(_int(f[1]), [_int(x) for x in f[2:]])
    if kind == "CGE":
        return Event(_int(f[1]), _int(f[2]), f[3], _int(f[4]), _int(f[5]), _int(f[6]), f[7])
    if kind == "CGV":
        return Version(f[1], f[2], f[3], _int(f[4]))
    return CalibrationInfo(_int(f[1]), f[2], f[3], _int(f[4]), _int(f[5]), [_int(x) for x in f[6:10]],
                           [_int(x) for x in f[10:14]], _int(f[14]), _int(f[15]))


# ---------------------------------------------------------------------------
# Transports
# ---------------------------------------------------------------------------

class Transport:
    """Byte transport plus the clock used for receive timestamps."""

    def write(self, data: bytes) -> None:
        raise NotImplementedError

    def read_lines(self, timeout_s: float) -> List[str]:
        raise NotImplementedError

    def now_utc(self) -> dt.datetime:
        return dt.datetime.now(dt.timezone.utc)

    def close(self) -> None:
        pass


class SerialTransport(Transport):
    """Real UART (/dev/serial0, /dev/ttyUSB0 ...) via pyserial, 115200 8N1."""

    def __init__(self, port: str, baud: int = 115200):
        import serial  # imported lazily: tests never open a real port

        self._ser = serial.Serial(port, baud, bytesize=8, parity="N", stopbits=1, timeout=0.05)
        self._buf = b""

    def write(self, data: bytes) -> None:
        self._ser.write(data)
        self._ser.flush()

    def read_lines(self, timeout_s: float) -> List[str]:
        deadline = time.monotonic() + timeout_s
        lines: List[str] = []
        while True:
            self._buf += self._ser.read(256)
            while b"\n" in self._buf:
                line, self._buf = self._buf.split(b"\n", 1)
                lines.append(line.decode("ascii", "replace"))
            if lines or time.monotonic() >= deadline:
                return lines

    def close(self) -> None:
        self._ser.close()


class SimTransport(Transport):
    """Talks to tests/host/nano_host_sim (SIMULATED DEVICE, simulated clock).

    Waiting for ``timeout_s`` advances the simulator's clock by that amount.
    """

    EPOCH = dt.datetime(2026, 10, 14, 0, 0, 0, tzinfo=dt.timezone.utc)

    def __init__(self, sim_path: str, gates: str = "locked", reset: str = "por"):
        self._proc = subprocess.Popen([sim_path, "--gates", gates, "--reset", reset], stdin=subprocess.PIPE,
                                      stdout=subprocess.PIPE, text=True, bufsize=1)
        self.sim_ms = 0
        self._pending = self._until_done()

    def _until_done(self) -> List[str]:
        out = []
        assert self._proc.stdout is not None
        for line in self._proc.stdout:
            line = line.rstrip("\n")
            if line == "#DONE":
                return out
            if line.startswith("#ERROR"):
                raise RuntimeError(line)
            out.append(line)
        raise RuntimeError("simulator exited")

    def control(self, line: str) -> List[str]:
        """Sends a simulator control line (CELLS/NTC/...); returns frames it produced."""
        assert self._proc.stdin is not None
        self._proc.stdin.write(line + "\n")
        self._proc.stdin.flush()
        if line.startswith("ADV "):
            self.sim_ms += int(line.split()[1])
        out = self._until_done()
        self._pending.extend(out)
        return out

    def write(self, data: bytes) -> None:
        text = data.decode("ascii")
        for line in text.split("\n"):
            if line:
                self.control("TXRAW " + line)

    def read_lines(self, timeout_s: float) -> List[str]:
        if not self._pending:
            step = max(10, int(round(timeout_s * 1000)))
            self.control(f"ADV {step}")
        lines, self._pending = self._pending, []
        return lines

    def now_utc(self) -> dt.datetime:
        return self.EPOCH + dt.timedelta(milliseconds=self.sim_ms)

    def close(self) -> None:
        if self._proc.poll() is None:
            assert self._proc.stdin is not None
            self._proc.stdin.write("QUIT\n")
            self._proc.stdin.flush()
            self._proc.wait(timeout=5)


# ---------------------------------------------------------------------------
# Session: sequencing, retransmission, frame collection
# ---------------------------------------------------------------------------

@dataclasses.dataclass
class Received:
    utc: dt.datetime
    raw: str
    message: Optional[Message]
    error: Optional[str] = None


class CommandTimeout(RuntimeError):
    pass


class NanoSession:
    """Sends CGC commands with seq management and collects everything received."""

    def __init__(self, transport: Transport, ack_timeout_s: float = 0.3, retries: int = 3,
                 on_receive: Optional[Callable[[Received], None]] = None):
        self.t = transport
        self.ack_timeout_s = ack_timeout_s
        self.retries = retries
        self.on_receive = on_receive
        self.seq = 0
        self.received: List[Received] = []
        self.version: Optional[Version] = None
        self.calibration: Optional[CalibrationInfo] = None
        self.crc_errors = 0
        self.requested: Dict[str, object] = {"charge": False, "discharge": False, "esr": 0, "leak": 0,
                                             "heat": [0, 0, 0, 0]}

    # -- receive side --
    def _ingest(self, lines: Iterable[str]) -> List[Received]:
        out = []
        for line in lines:
            if not line.startswith("$"):
                continue  # simulator markers / boot noise
            utc = self.t.now_utc()
            try:
                msg: Optional[Message] = parse_message(decode_line(line))
                rec = Received(utc, line, msg)
            except FrameError as exc:
                self.crc_errors += 1
                rec = Received(utc, line, None, str(exc))
            if isinstance(rec.message, Version):
                self.version = rec.message
            if isinstance(rec.message, CalibrationInfo):
                self.calibration = rec.message
            self.received.append(rec)
            out.append(rec)
            if self.on_receive:
                self.on_receive(rec)
        return out

    def poll(self, timeout_s: float = 0.1) -> List[Received]:
        return self._ingest(self.t.read_lines(timeout_s))

    # -- command side --
    def command(self, name: str, *args: int) -> Ack:
        """Sends one command; retransmits the SAME seq on timeout (Nano de-duplicates)."""
        self.seq = (self.seq + 1) & 0xFFFF
        seq = self.seq
        payload = ",".join(["CGC", str(seq), name] + [str(int(a)) for a in args])
        frame = encode_frame(payload)
        for _attempt in range(self.retries + 1):
            self.t.write(frame)
            deadline = self.t.now_utc() + dt.timedelta(seconds=self.ack_timeout_s)
            while True:
                for rec in self.poll(0.05):
                    if isinstance(rec.message, Ack) and rec.message.seq == seq:
                        if rec.message.ok:
                            self._track_request(name, args)
                        return rec.message
                if self.t.now_utc() >= deadline:
                    break
        raise CommandTimeout(f"no ACK for {payload}")

    def _track_request(self, name: str, args: Sequence[int]) -> None:
        r = self.requested
        if name in ("SYNC", "OFF", "TRIP"):
            r.update(charge=False, discharge=False, esr=0, leak=0, heat=[0, 0, 0, 0])
        elif name == "CHARGE":
            r["charge"] = bool(args[0])
        elif name == "DISCHARGE":
            r["discharge"] = bool(args[0])
        elif name in ("ESR", "LEAK"):
            key = name.lower()
            bit = 1 << (args[0] - 1)
            r[key] = (int(r[key]) | bit) if args[1] else (int(r[key]) & ~bit)
        elif name == "HEAT":
            heat = list(r["heat"])  # type: ignore[arg-type]
            heat[args[0] - 1] = int(args[1])
            r["heat"] = heat

    def messages(self, kind: type) -> List[Tuple[dt.datetime, Message]]:
        return [(r.utc, r.message) for r in self.received if isinstance(r.message, kind)]


# ---------------------------------------------------------------------------
# Pack current: separate interface (INA219 on the Pi, H9 I2C + H4 shunt path)
# ---------------------------------------------------------------------------

@dataclasses.dataclass
class CurrentReading:
    current_a: Optional[float]  # + = charge, - = discharge (after install-direction correction)
    quality: str                # VALID | INA219_UNAVAILABLE | I2C_ERROR | MISSING | OUT_OF_RANGE
    sampled_utc: Optional[dt.datetime]


class CurrentSource:
    def read(self, at_utc: dt.datetime) -> CurrentReading:
        raise NotImplementedError


class NoCurrentSensor(CurrentSource):
    """Default: no INA219 installed. Never reports 0 A for an unmeasured current."""

    def read(self, at_utc: dt.datetime) -> CurrentReading:
        return CurrentReading(None, "INA219_UNAVAILABLE", None)


# ---------------------------------------------------------------------------
# Fusion -> normalized_sample_v1
# ---------------------------------------------------------------------------

def rfc3339(t: dt.datetime) -> str:
    return t.astimezone(dt.timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


@dataclasses.dataclass
class FusionContext:
    device_id: str = "cellguard-001"
    pack_id: str = "pack-01"
    run_id: str = "run-unset"
    scenario_id: str = "manual"
    hardware_revision: str = "PCB1-PCB2-2026-09-18"
    raw_log_ref: str = "raw-log-unset"
    current_max_age_s: float = 1.0


def fuse_sample(tel: Telemetry, received_utc: dt.datetime, status: Optional[Status], version: Optional[Version],
                current: CurrentReading, requested: Dict[str, object], ctx: FusionContext,
                calibration: Optional[CalibrationInfo] = None) -> Dict[str, object]:
    """Builds one normalized_sample_v1 record from a CRC-valid CGT frame.

    * Current is taken only if it was sampled at or before the telemetry was
      received and is not older than ``current_max_age_s`` (no future samples).
    * Saturated/open NTCs stay ``null`` with their quality code.
    """
    cells_v = [None if mv is None else mv / 1000.0 for mv in tel.cell_mv]
    taps: List[Optional[float]] = []
    acc: Optional[float] = 0.0
    for v in cells_v:
        acc = None if (acc is None or v is None) else acc + v
        taps.append(None if acc is None else round(acc, 4))
    temps = [None if cc is None else cc / 100.0 for cc in tel.temp_cc]

    current_a, current_q, current_utc = current.current_a, current.quality, current.sampled_utc
    if current_q == "VALID":
        age = None if current_utc is None else (received_utc - current_utc).total_seconds()
        if age is None or age < 0 or age > ctx.current_max_age_s:
            current_a, current_q = None, "MISSING"

    fault_active = bool(tel.esr_mask or tel.leak_mask or any(tel.heat))
    sim_build = version is not None and version.flag("HOST_SIM_BUILD")
    rec: Dict[str, object] = {
        "schema_version": "normalized_sample_v1",
        "device_id": ctx.device_id,
        "pack_id": ctx.pack_id,
        "run_id": ctx.run_id,
        "scenario_id": ctx.scenario_id,
        "timestamp_utc": rfc3339(received_utc),
        "pi_received_utc": rfc3339(received_utc),
        "nano_millis": tel.millis,
        "nano_telemetry_seq": tel.seq,
        "t_sim_s": tel.millis / 1000.0,  # relative time = Nano millis (not simulation time for measured data)
        "cell_voltage_v": cells_v,
        "cumulative_tap_voltage_v": taps,
        "cell_temperature_c": temps,
        "temperature_quality": tel.temp_quality,
        "pack_current_a": current_a,
        "current_quality": current_q,
        "ina219_sampled_utc": rfc3339(current_utc) if current_utc and current_a is not None else None,
        "charge_commanded": tel.charge,
        "discharge_commanded": tel.discharge,
        "pack_relay_commanded": bool(status.relay) if status is not None else False,
        "pack_relay_commanded_known": status is not None,
        "esr_command_mask": tel.esr_mask,
        "leak_command_mask": tel.leak_mask,
        "heater_pwm_command": list(tel.heat),
        "trip_reason": TRIP_NAMES.get(tel.trip, str(tel.trip)),
        "controller_state": status.state if status is not None else ("ARMED" if tel.armed else "UNKNOWN"),
        "voltage_quality": tel.voltage_quality_enum,
        "voltage_quality_flags": tel.voltage_quality_flags,
        "fault_requested": _fault_struct(requested),
        "fault_commanded": {"esr_mask": tel.esr_mask, "leak_mask": tel.leak_mask, "heat": list(tel.heat)},
        "fault_modeled_applied": None,  # measured data has no model; physical effect is unverified
        "physical_fault_verified": False,
        "physical_harness_verified": bool(version and version.flag("MAP_VERIFIED") and not sim_build),
        "calibration_id": calibration.cal_id if calibration is not None else None,
        "firmware_version": version.firmware if version else "unknown",
    }
    if sim_build:
        # Output of the PC host simulator is never measured data.
        rec.update(source="synthetic", generator_version=f"nano_host_sim/{rec['firmware_version']}", seed=0,
                   config_hash="nano-host-sim")
    else:
        rec.update(source="measured_fault_injection" if fault_active else "measured_normal",
                   hardware_revision=ctx.hardware_revision, raw_log_ref=ctx.raw_log_ref)
    return rec


def _fault_struct(requested: Dict[str, object]) -> Optional[Dict[str, object]]:
    faults = []
    for kind in ("esr", "leak"):
        mask = int(requested[kind])  # type: ignore[arg-type]
        faults += [{"type": kind.upper(), "cell_id": i + 1, "active": True} for i in range(4) if mask >> i & 1]
    heat = list(requested["heat"])  # type: ignore[arg-type]
    faults += [{"type": "HEAT", "cell_id": i + 1, "active": True, "pwm": p} for i, p in enumerate(heat) if p]
    if not faults:
        return None
    first = dict(faults[0])
    if len(faults) > 1:
        first["all"] = faults
    return first


class Collector:
    """Pairs each CGT with the CGS of the same seq and produces fused records."""

    def __init__(self, session: NanoSession, current: CurrentSource, ctx: FusionContext):
        self.s = session
        self.current = current
        self.ctx = ctx
        self._status: Dict[int, Status] = {}
        self._pending: List[Tuple[dt.datetime, Telemetry]] = []
        self.records: List[Dict[str, object]] = []

    def feed(self, recs: Iterable[Received]) -> List[Dict[str, object]]:
        out = []
        for rec in recs:
            if isinstance(rec.message, Telemetry):
                self._pending.append((rec.utc, rec.message))
            elif isinstance(rec.message, Status):
                self._status[rec.message.seq] = rec.message
        still = []
        for utc, tel in self._pending:
            st = self._status.get(tel.seq)
            if st is None and len(self._pending) < 3:
                still.append((utc, tel))
                continue
            sample = fuse_sample(tel, utc, st, self.s.version, self.current.read(utc), self.s.requested, self.ctx,
                                 self.s.calibration)
            self.records.append(sample)
            out.append(sample)
        self._pending = still
        return out


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def _open_transport(args: argparse.Namespace) -> Transport:
    if args.sim:
        return SimTransport(args.sim, gates=args.sim_gates)
    return SerialTransport(args.port, args.baud)


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="CellGuard Nano UART client (protocol v1.0)")
    p.add_argument("--port", default="/dev/serial0", help="serial device (default /dev/serial0)")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--sim", help="path to tests/host/build/nano_host_sim (SIMULATED DEVICE)")
    p.add_argument("--sim-gates", default="locked", choices=["locked", "unlocked", "bench"])
    sub = p.add_subparsers(dest="cmd", required=True)
    mon = sub.add_parser("monitor", help="SYNC, then log telemetry with 1 s PING heartbeats (no actuation)")
    mon.add_argument("--seconds", type=float, default=10.0)
    mon.add_argument("--out", help="normalized_sample_v1 JSONL output")
    mon.add_argument("--raw-log", help="raw received frames (one per line, with Pi UTC)")
    mon.add_argument("--run-id", default="run-unset")
    snd = sub.add_parser("send", help="send one command and print the reply")
    snd.add_argument("name")
    snd.add_argument("args", nargs="*", type=int)
    snd.add_argument("--i-am-supervising", action="store_true",
                     help="required for actuation commands: a person is watching the rig")
    a = p.parse_args(argv)

    t = _open_transport(a)
    session = NanoSession(t)
    try:
        if a.cmd == "send":
            name = a.name.upper()
            if name in ACTUATION_COMMANDS and not a.i_am_supervising:
                print("refused: actuation commands need --i-am-supervising (and a SYNC'd session)", file=sys.stderr)
                return 2
            ack = session.command(name, *a.args)
            print(f"{'OK' if ack.ok else 'ERR'} {ack.text}")
            for rec in session.poll(0.2):
                print(rec.raw)
            return 0 if ack.ok else 1

        ctx = FusionContext(run_id=a.run_id, raw_log_ref=a.raw_log or "raw-log-unset")
        collector = Collector(session, NoCurrentSensor(), ctx)
        raw_log = open(a.raw_log, "a", encoding="ascii") if a.raw_log else None
        out = open(a.out, "a", encoding="utf-8") if a.out else None
        session.on_receive = (lambda r: raw_log.write(f"{rfc3339(r.utc)} {r.raw}\n")) if raw_log else None
        session.command("SYNC")
        session.command("CAL")
        start = t.now_utc()
        while (t.now_utc() - start).total_seconds() < a.seconds:
            session.command("PING")
            deadline = t.now_utc() + dt.timedelta(seconds=1)
            while t.now_utc() < deadline:
                for rec in collector.feed(session.poll(0.2)):
                    line = json.dumps(rec, separators=(",", ":"))
                    print(line)
                    if out:
                        out.write(line + "\n")
        session.command("OFF")
        for f in (raw_log, out):
            if f:
                f.close()
        return 0
    finally:
        t.close()


if __name__ == "__main__":
    sys.exit(main())
