#!/usr/bin/env python3
"""
tx.py - gated transmit / bench-test engine.

This is the ONE place CANSentinel can transmit. It is deliberately separate from
the read-only analysis tools (find_events, find_continuous, find_gears,
checksum_counter), which never transmit. Transmitting is for exercising a
*suspect* control on YOUR OWN vehicle / a bench: send a frame (or a short burst,
spaced by milliseconds) and watch whether the car reacts.

Safety rails (do not remove):
  * Transmit is OFF until explicitly enabled (the app wires an enable gate into
    BusManager.transmit_guard); an emergency stop latches it off.
  * The canlink TX deny-list still applies at BusManager.send (diagnostic / UDS
    IDs can never be transmitted).
  * Rate/size limits below cap how fast and how much can go out.

"With the checksum": many body messages carry a rolling counter + checksum, so a
stale replayed frame is rejected. crack_id() reads a recorded capture of the
target ID, recovers the counter + checksum (via checksum_counter), and the
returned plan regenerates a FRESH, valid counter+checksum for each burst frame.

Run `python tx.py --selftest` to verify the checksum regeneration offline.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

import checksum_counter as cc
import find_events as fe

# ---- rate / size limits (shared floor, mirrors the device guard) ----
PERIOD_MS_FLOOR = 5          # fastest inter-frame spacing: 5 ms (<=200 Hz)
REPEAT_CEILING = 500         # most frames in one burst
DURATION_MS_CEILING = 30000  # a burst may not span more than 30 s


@dataclass
class ChecksumPlan:
    """Regenerates a valid counter + checksum for one CAN ID, per frame."""
    cid: int
    length: int = 8
    counter: tuple | None = None      # (byte, part, modulus)
    checksum: int | None = None       # checksum byte index
    algo: str = ""                    # 'sum8' | 'xor8' | a CRC-8 variant name
    k: int = 0                        # solved constant for sum8 / xor8
    spec: object | None = None        # CrcSpec for a CRC algo
    note: str = ""

    def describe(self) -> str:
        out = []
        if self.counter:
            out.append(f"counter: byte {self.counter[0]} {self.counter[1]} (0..{self.counter[2]-1})")
        if self.checksum is not None:
            out.append(f"checksum: byte {self.checksum} = {self.algo}")
        return "; ".join(out) if out else "no counter/checksum found"

    def apply(self, data: bytearray, i: int) -> bytearray:
        """Set a fresh counter (base + i) and recompute the checksum in place."""
        if self.counter is not None:
            b, part, mod = self.counter
            if part == "byte":
                data[b] = (data[b] + i) % mod
            elif part == "low-nibble":
                lo = ((data[b] & 0x0F) + i) % mod
                data[b] = (data[b] & 0xF0) | lo
            elif part == "high-nibble":
                hi = (((data[b] >> 4) & 0x0F) + i) % mod
                data[b] = (data[b] & 0x0F) | (hi << 4)
        if self.checksum is not None:
            c = self.checksum
            others = [data[j] for j in range(len(data)) if j != c]
            if self.algo == "sum8":
                val = (sum(others) + self.k) & 0xFF
            elif self.algo == "xor8":
                x = 0
                for o in others:
                    x ^= o
                val = (x ^ self.k) & 0xFF
            elif self.spec is not None:
                cols = [np.array([data[j]], dtype=np.int64)
                        for j in range(len(data)) if j != c]
                val = int(cc.crc8_vec(cols, self.spec)[0])
            else:
                val = data[c]
            data[c] = val & 0xFF
        return data


def crack_id(log_path: str, cid: int) -> tuple[ChecksumPlan | None, str]:
    """Recover the counter + checksum for `cid` from a recorded capture."""
    series = fe.build_series(fe.load_log(log_path))
    s = series.get(cid)
    if s is None:
        return None, f"0x{cid:X} is not in that capture."
    plan = ChecksumPlan(cid, length=s.length)
    counters = cc.detect_counters(s.payload)
    cset = {h.byte for h in counters}
    if counters:
        h = counters[0]
        plan.counter = (h.byte, h.part, h.modulus)
    checks = cc.detect_checksum(s.payload, cset)
    best = checks[0] if (checks and checks[0].match >= 0.999) else None
    if best is not None:
        plan.checksum = best.byte
        plan.algo = best.algo
        p0 = s.payload[0].astype(int)
        others = [int(p0[j]) for j in range(s.length) if j != best.byte]
        if best.algo == "sum8":
            plan.k = (int(p0[best.byte]) - sum(others)) & 0xFF
        elif best.algo == "xor8":
            x = 0
            for o in others:
                x ^= o
            plan.k = (int(p0[best.byte]) ^ x) & 0xFF
        else:
            plan.spec = next((sp for sp in cc.CRC8_VARIANTS if sp.name == best.algo), None)
    if plan.counter is None and plan.checksum is None:
        plan.note = "no rolling counter/checksum on this ID - a plain replay may work."
    return plan, ""


# ---------------------------------------------------------------------------
# Self-test: synthesize an ID with a counter + sum8 checksum, crack it, and
# confirm the plan regenerates a valid frame the detector accepts.
# ---------------------------------------------------------------------------

def _selftest() -> int:
    import os
    import tempfile

    rng = np.random.default_rng(0)
    t0 = 1_700_000_000.0
    K = 0x3A
    rows = []
    for i in range(400):
        d = bytearray(8)
        d[0] = i & 0xFF                                  # byte0: rolling counter
        for b in range(1, 7):
            d[b] = int(rng.integers(0, 256))             # payload
        d[7] = (sum(d[0:7]) + K) & 0xFF                  # byte7: sum8 checksum
        rows.append((f"{t0 + i*0.02:.6f}", "200", bytes(d).hex()))

    path = os.path.join(tempfile.gettempdir(), "can_tx_selftest.csv")
    with open(path, "w", encoding="utf-8") as fh:
        fh.write("epoch;id;data\n")
        for r in rows:
            fh.write(";".join(r) + "\n")
    print(f"[selftest] synthesized 0x200 (byte0 counter + byte7 sum8) -> {path}")

    plan, err = crack_id(path, 0x200)
    ok = True
    if err:
        print("  FAIL:", err); return 1
    print("  cracked:", plan.describe())
    ok &= plan.counter == (0, "byte", 256)
    ok &= plan.checksum == 7 and plan.algo == "sum8" and plan.k == K
    print(f"  {'PASS' if ok else 'FAIL'} recovered counter byte0 + sum8 byte7, k=0x{plan.k:02X}")

    # regenerate three frames and confirm each carries a valid counter + checksum
    good = True
    for i in range(3):
        base = bytearray([0, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0])
        plan.apply(base, i)
        valid = base[7] == ((sum(base[0:7])) + K) & 0xFF and base[0] == (i & 0xFF)
        print(f"    frame {i}: {base.hex(' ').upper()}  valid={valid}")
        good &= valid
    print(f"  {'PASS' if good else 'FAIL'} regenerated frames pass the sum8 check")
    ok &= good

    print("\n[selftest]", "ALL PASSED" if ok else "SOME FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    import sys
    if "--selftest" in sys.argv:
        sys.exit(_selftest())
    print(__doc__)
