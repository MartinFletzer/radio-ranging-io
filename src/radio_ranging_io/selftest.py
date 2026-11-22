"""`radio-ranging-io selftest`: check parsers and clock mapping without hardware."""
from __future__ import annotations

from .clock import ClockMapper
from .parsers.ble import BleParser
from .parsers.lora import V0Parser, parse_v1
from . import sim

# Real lines: LoRa recorded from a NUCLEO board (vehicle node 48 ranging to station 1),
# BLE taken from the BLE firmware interface examples.
LORA_V1 = [
    "$LRX,1,7625,629227337,1,603,0,2450,OK,-237,104,3306,*57",
    "$LRR,1,7635,629224027,1,603,OK,10,10,10,48979,-5.25,2.11,2.81,2.57,103.0,*76",
    "$LRY,1,7636,630144904,2766,1,S,1,0,0,0,96936.5,24.58,-45.0,12.5,-49,408,1,2135858970*29",
    "$LRB,1,7637,630219368,OK,96949.55,24.06,*49",
]
BLE = [
    "$CSR,ANC1_A,1.234,1.310,35*20",
    "$CSR,02:00:00:00:00:01,3.810,13.440,4,5.470,3.810,1,0*7A",
    "$CSR,02:00:00:00:00:01,3.810,,4,5.470,3.810,1,0*66",
    "$CSR,02:00:00:00:00:01,3.810,13.440,4,5.470,3.810,1,0,-62,,96,72,0,412839,1174,1,3*41",
]


def run() -> int:
    fails = 0

    def check(name, cond):
        nonlocal fails
        print(("ok  " if cond else "FAIL") + " " + name)
        fails += 0 if cond else 1

    for line in LORA_V1:
        p = parse_v1(line)
        check(f"LoRa v1 {p.typ}", p is not None and p.seq is not None)
    bp = BleParser()
    for line in BLE:
        p = bp.parse(line)
        check(f"BLE {line[:40]}", p is not None and p.typ == "CSR")
    v0 = V0Parser()
    p = v0.parse("[BARO] t=1000 press=96.950kPa temp=24.20C")
    check("LoRa v0 BARO", p is not None and abs(p.f["press_pa"] - 96950.0) < 1e-6)

    # Clock mapping: -576 ppm, log-thread delay as on the NUCLEO
    lines = sim.lora_v1(600)
    cm = ClockMapper(window_s=120, bin_s=10, threshold_us=5000)   # LoRa default
    for t_rx, line in lines:
        p = parse_v1(line)
        if p.clock_t_us is not None:
            cm.add_point(p.clock_t_us, int(t_rx * 1e9))
    st = cm.status()
    check(f"clock LoRa sim: drift {st.drift_ppm:+.1f} ppm (true -576), "
          f"residual {st.residual_us:.0f} us",
          abs(st.drift_ppm + 576) < 20)
    return 1 if fails else 0
