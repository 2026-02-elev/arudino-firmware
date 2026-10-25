#!/usr/bin/env python3
"""Exercises the actual Pi orchestrator over an emulated Linux serial TTY.

This checks framing, command order, ACKs, relay-off waiting, heartbeat and
settled voltage acceptance. It is NOT a real Nano or electrical test.
"""
import argparse
import binascii
import importlib.util
import os
import pathlib
import pty
import select
import tempfile
import threading
import time

path = pathlib.Path(__file__).resolve().parents[1] / "CellGuardNano_RuntimeRamp" / "cellguard_cycle.py"
spec = importlib.util.spec_from_file_location("cellguard_cycle", path)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


def make_outgoing(payload):
    crc = binascii.crc_hqx(payload.encode(), 0xFFFF)
    return f"${payload}*{crc:04X}\n".encode()


class NanoEmulator:
    def __init__(self, master):
        self.fd = master
        self.buf = b""
        self.state = "READY"
        self.relay = 0
        self.volts = [126, 134, 134, 142]
        self.outgoing_seq = 0
        self.current_task = None
        self.task_finish = 0
        self.alive = True
        self.seen_commands = []
        self.started = time.monotonic()

    def send(self, payload):
        os.write(self.fd, make_outgoing(payload))

    def event(self, name, reason="HOST"):
        self.outgoing_seq += 1
        self.send(f"CGE,{self.outgoing_seq},{int((time.monotonic()-self.started)*1000)},{name},0,1,0,{reason}")

    def telemetry(self):
        t = int((time.monotonic() - self.started) * 1000)
        cells = ",".join(str(x) for x in self.volts)
        self.send(f"CGT,{self.outgoing_seq},{t},{cells},2500,2500,2500,2500,0,0,0,0,0,0,0,0,0,0,16,0")
        self.send(f"CGS,{self.outgoing_seq},{t},{self.state},0,{self.relay},15,0,0,0,0,0,0,0,0,0,700,290")

    def command(self, fields):
        if len(fields) < 3 or fields[0] != "CGC":
            return
        seq, name = fields[1], fields[2]
        self.seen_commands.append(name)
        if name == "SYNC":
            self.send(f"CGA,{seq},OK,NONE")
            self.send("CGV,0.1.5-RUNTIME-RAMP,1.0,PCB2-20260918-R2,0")
        elif name == "ARM":
            self.state = "ARMED"
            self.send(f"CGA,{seq},OK,NONE")
        elif name in ("RAMP", "DRAIN"):
            self.send(f"CGA,{seq},OK,PENDING")
            self.state = "ACTIVE"
            self.relay = 1
            self.event("RELAY_ON")
            self.event("CHARGE_START" if name == "RAMP" else "DRAIN_START")
            self.current_task = (name, int(fields[3]))
            self.task_finish = time.monotonic() + 1.0
        elif name == "PING":
            self.send(f"CGA,{seq},OK,NONE")
        elif name == "OFF":
            self.state = "READY"
            self.relay = 0
            self.send(f"CGA,{seq},OK,NONE")

    def loop(self):
        last_telemetry = 0
        while self.alive:
            try:
                ready, _, _ = select.select([self.fd], [], [], 0.05)
                if ready:
                    self.buf += os.read(self.fd, 4096)
                    while b"\n" in self.buf:
                        raw, self.buf = self.buf.split(b"\n", 1)
                        fields = mod.parse_line(raw.rstrip(b"\r"))
                        if fields:
                            self.command(fields)
                if self.current_task and time.monotonic() >= self.task_finish:
                    name, target = self.current_task
                    self.current_task = None
                    self.volts = [target - 8, target, target, target + 8]
                    self.event("CHARGE_STOP" if name == "RAMP" else "DRAIN_STOP",
                               "TARGET" if name == "RAMP" else "DRAIN_TARGET")
                    self.event("RELAY_OFF", "SEQUENCER")
                    self.relay = 0
                    self.state = "READY"
                if time.monotonic() - last_telemetry >= 0.35:
                    self.telemetry()
                    last_telemetry = time.monotonic()
            except OSError:
                return


master, slave = pty.openpty()
port = os.ttyname(slave)
emulator = NanoEmulator(master)
thread = threading.Thread(target=emulator.loop, daemon=True)
thread.start()
try:
    with tempfile.TemporaryDirectory() as work:
        opts = argparse.Namespace(port=port, charge_to=200, discharge_to=120, step=100,
                                  log=str(pathlib.Path(work) / "cycle.log"))
        mod.run(opts)
        contents = pathlib.Path(opts.log).read_text()
        assert "RAMP,200" in contents and "DRAIN,120" in contents
        assert "PING" in emulator.seen_commands
        assert "ARM" in emulator.seen_commands
        assert emulator.state == "READY" and emulator.relay == 0
    print("PASS: Pi script completed full charge/discharge workflow through pseudo-TTY")
finally:
    emulator.alive = False
    thread.join(timeout=2)
    os.close(master)
    os.close(slave)
