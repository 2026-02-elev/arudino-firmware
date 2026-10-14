# Cross-check firmware/CellGuardNano/pinmap.h against the original netlists
# Author: Yongho Ahn <nanhosoft@gmail.com>
"""Every pin/net claim in pinmap.h is verified against the 2026-09-18 netlists.

This proves *netlist connectivity* only (evidence level N). It does not prove
footprint pin 1 orientation, part placement, cable pairing or relay contacts.
"""
import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
PINMAP = ROOT / "firmware" / "CellGuardNano" / "pinmap.h"
PCB1 = ROOT / "reference" / "netlists" / "Netlist_PCB1_2026-09-18_rev2.tel"
PCB2 = ROOT / "reference" / "netlists" / "Netlist_PCB2_2026-09-18_rev2.tel"


def logical_lines(text: str, section: str):
    body = text.split(section, 1)[1]
    body = re.split(r"^\$(?!" + section[1:] + r")\w+", body, maxsplit=1, flags=re.M)[0]
    out, cur = [], ""
    for raw in body.splitlines():
        line = raw.strip()
        if line.endswith(","):
            cur += " " + line[:-1]
            continue
        cur += " " + line
        if cur.strip():
            out.append(cur.strip())
        cur = ""
    return out


def load_netlist(path: Path):
    text = path.read_text(encoding="utf-8")
    nets = {}
    for line in logical_lines(text, "$NETS"):
        name, pins = line.split(";", 1)
        nets[name.strip().strip("'")] = set(pins.split())
    values = {}
    for line in logical_lines(text, "$PACKAGES"):
        head, refs = line.split(";", 1)
        value = head.split("!")[2].strip().strip("'")
        for ref in refs.split():
            values[ref] = value
    pin_net = {pin: name for name, pins in nets.items() for pin in pins}
    return nets, pin_net, values


NETS2, PIN2, VAL2 = load_netlist(PCB2)
NETS1, PIN1, VAL1 = load_netlist(PCB1)
PINMAP_TEXT = PINMAP.read_text()


def nano_pad(arduino: str) -> int:
    """Standard 30-pin Nano footprint: pad 1 = D1/TX, 2 = D0/RX, 5..16 = D2..D13, 18 = AREF, 19..26 = A0..A7."""
    if arduino == "AREF":
        return 18
    if arduino.startswith("A"):
        return 19 + int(arduino[1:])
    n = int(arduino[1:])
    return {0: 2, 1: 1}.get(n, n + 3)


def same_net(a: str, b: str) -> bool:
    return a in PIN2 and b in PIN2 and PIN2[a] == PIN2[b]


def test_netlist_parsed_sizes():
    assert len(NETS1) == 14 and len(NETS2) == 64  # matches the supplied audit report
    assert VAL2["R17_1"] == "10Ω"  # netlist says 10R; 22R is only the stated intent
    assert VAL2["R21_1"] == "10Ω"
    assert VAL1["U1"] == "4.7F"


PIN_DECLS = re.findall(r"^//@pin (\w+) (\w+) U4_1\.(\d+)$", PINMAP_TEXT, re.M)
NET_DECLS = re.findall(r"^//@net (\S+) (\S+)$", PINMAP_TEXT, re.M)


def test_pin_declarations_present():
    assert len(PIN_DECLS) >= 22
    assert len(NET_DECLS) >= 40


@pytest.mark.parametrize("name,arduino,pad", PIN_DECLS)
def test_pin_declaration(name, arduino, pad):
    assert nano_pad(arduino) == int(pad), f"{name}: {arduino} is not Nano pad {pad}"
    assert f"U4_1.{pad}" in PIN2, f"U4_1.{pad} is not on any net"
    if arduino != "AREF":
        m = re.search(rf"static const uint8_t {name} = (\d+);", PINMAP_TEXT)
        assert m, f"no constant for {name}"
        value = int(m.group(1))
        expect = int(arduino[1:])
        assert value == expect, f"{name} = {value}, declared {arduino}"


@pytest.mark.parametrize("a,b", NET_DECLS)
def test_net_declaration(a, b):
    assert same_net(a, b), f"{a} and {b} are not on the same net in PCB2"


def test_unused_nano_pads_have_no_function():
    for pad in (3, 4, 15, 17, 28, 30):  # RST, GND, D12, 3V3, RST, VIN: no net in this netlist
        assert f"U4_1.{pad}" not in PIN2
    assert PIN2["U4_1.27"] == "+5V_Cell"
    assert PIN2["U4_1.29"] == "GND"


CELLS = [tuple(m) for m in re.findall(r"^//@cell (\d) (\w+) (\w+) (A\d) (A\d) (D\d+) (\d) (\d)$", PINMAP_TEXT, re.M)]


def test_cell_table_complete():
    assert [c[0] for c in CELLS] == ["1", "2", "3", "4"]


def resistor_bridge(net_pin: str, far_pin: str):
    """Returns the resistor that connects the net of net_pin to the net of far_pin."""
    for pin in NETS2[PIN2[net_pin]]:
        ref, _, n = pin.partition(".")
        if ref.startswith("R"):
            other = f"{ref}.{'1' if n == '2' else '2'}"
            if same_net(other, far_pin):
                return ref
    return None


@pytest.mark.parametrize("cell", CELLS, ids=lambda c: f"cell{c[0]}")
def test_cell_channels_follow_netlist(cell):
    cid, port2, port8, tap, ntc, heater, esr_bit, leak_bit = cell
    esr_bit, leak_bit = int(esr_bit), int(leak_bit)
    # Cumulative tap: 47k from the 8-pin port pin 7 to the ADC pad, 43k from the pad to GND.
    tap_pad = f"U4_1.{nano_pad(tap)}"
    top = resistor_bridge(tap_pad, f"{port8}.7")
    assert top and VAL2[top] == "47kΩ", f"cell{cid}: no 47k between {port8}.7 and {tap}"
    bottoms = [p.split(".")[0] for p in NETS2[PIN2[tap_pad]] if p.startswith("R") and
               any(f"{p.split('.')[0]}.{k}" in NETS2["GND"] for k in "12")]
    assert len(bottoms) == 1 and VAL2[bottoms[0]] == "43kΩ"
    # NTC and heater go straight to the same 8-pin port.
    assert same_net(f"U4_1.{nano_pad(ntc)}", f"{port8}.6")
    assert same_net(f"U4_1.{nano_pad(heater)}", f"{port8}.5")
    # 595 bit -> HC595 Qn pin -> ULN2803 input n+1 -> output 18-n -> port pin 3 (ESR) / 4 (LEAK)
    for bit, port_pin in ((esr_bit, 3), (leak_bit, 4)):
        q_pin = 15 if bit == 0 else bit
        assert same_net(f"U8_1.{q_pin}", f"U9_1.{bit + 1}")
        assert same_net(f"U9_1.{18 - bit}", f"{port8}.{port_pin}")


def test_series_two_pin_order_and_no_pairing_evidence():
    order = [c[1] for c in CELLS]
    assert order == ["H5_1", "H6_1", "H3_1", "H2_1"]
    assert "H5_1.1" in NETS2["GND"]
    for lower, upper in zip(order, order[1:]):
        assert same_net(f"{lower}.2", f"{upper}.1")
    assert same_net("H2_1.2", "FH1_1.1")
    # The netlist has NO net joining a 2-pin cell port to an 8-pin port: the
    # per-cell pairing is an assumption (CG_HW_MAP_VERIFIED stays 0).
    two = {f"{p}.{n}" for p in order for n in (1, 2)}
    eight = {f"{c[2]}.{n}" for c in CELLS for n in range(1, 9)}
    for name, pins in NETS2.items():
        if name in ("GND", "+5V_Cell"):
            continue
        assert not (pins & two and pins & eight), f"net {name} links a 2-pin and an 8-pin port"
    # ...and pin 8 of every 8-pin port is unconnected on PCB2.
    for c in CELLS:
        assert f"{c[2]}.8" not in PIN2


def test_power_path_and_divider_values():
    assert same_net("Q3_1.2", "U6_1.7")  # charge P-MOS source on +5V_Cell
    assert same_net("Q3_1.3", "R17_1.2")
    assert same_net("R17_1.1", "H4_1.2") and same_net("R21_1.2", "H4_1.2")
    assert same_net("Q4_1.3", "R21_1.1") and "Q4_1.2" in NETS2["GND"]
    assert same_net("H4_1.1", "RLY2_1.2") and same_net("FH1_1.2", "RLY2_1.5")
    assert "RLY2_1.4" in NETS2["+5V_Cell"]
    for gate_pull, rail in (("R14_1", "GND"), ("R23_1", "GND"), ("R18_1", "+5V_Cell"), ("R20_1", "+5V_Cell")):
        assert any(f"{gate_pull}.{k}" in NETS2[rail] for k in "12"), gate_pull
        assert VAL2[gate_pull] == "10kΩ"
    assert VAL2["R15_1"] == "1kΩ" and VAL2["R16_1"] == "2kΩ"


def test_pcb1_cell_board_roles():
    assert NETS1[PIN1["U1.1"]] >= {"R1.2", "R2.2", "R3.2", "RLY1.3"}
    assert NETS1[PIN1["U1.2"]] >= {"H1.8", "H2.1", "R2.1", "U2.3"}
    assert VAL1["R1"] == "470mΩ" and VAL1["R2"] == "1kΩ" and VAL1["R3"] == "220Ω" and VAL1["R5"] == "47Ω"
    assert NETS1[PIN1["H1.6"]] >= {"R7.2", "U3.1", "C1.1"}  # NTC TEMP_OUT
    assert NETS1[PIN1["H1.1"]] >= {"R5.1", "R7.1", "RLY1.4"}  # heater + NTC pull-up on +5V
    assert NETS1[PIN1["H1.7"]] == {"H1.7", "H2.2", "RLY1.5"}
