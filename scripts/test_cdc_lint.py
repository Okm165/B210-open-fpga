#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Negative and positive controls for scripts/cdc_lint.py on tiny netlists.

  test_cdc_lint.py      exit 0 when every case gives the verdict it states

A lint that cannot fail is not a check. Each case builds a yosys-style JSON
netlist by hand (two clocks `ca`, `cb`, flip-flops and LUTs), runs the lint
with a crossing list, and states the exit status and a line the report must
hold. The cases are the defects the lint exists for: a Gray code computed
by gates in front of the synchroniser (the counter bug of aed57ed), a
synchroniser packed into an SRL, an asynchronous LOCKED read through logic,
an unlisted crossing, a stale line, and a counter that loads from a reset
asserted from another clock (a half-done increment; FR-F1b), with its fix.
"""
import json
import os
import subprocess
import sys
import tempfile

LINT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "cdc_lint.py")


class Net:
    """A netlist under construction: named nets, cells, two clock ports."""

    def __init__(self):
        self.bits = 2
        self.netnames = {}
        self.cells = {}
        self.ports = {}
        self.ca = self.port("ca")
        self.cb = self.port("cb")

    def net(self, name):
        if name not in self.netnames:
            self.bits += 1
            self.netnames[name] = {"bits": [self.bits]}
        return self.netnames[name]["bits"][0]

    def port(self, name):
        b = self.net(name)
        self.ports[name] = {"direction": "input", "bits": [b]}
        return b

    def cell(self, name, typ, ins, outs):
        conn, dirs = {}, {}
        for p, n in ins.items():
            conn[p] = [n if isinstance(n, int) else self.net(n)]
            dirs[p] = "input"
        for p, n in outs.items():
            conn[p] = [self.net(n)]
            dirs[p] = "output"
        self.cells[name] = {"type": typ, "connections": conn, "port_directions": dirs}

    def ff(self, q, d, clk, typ="FDRE", **extra):
        ins = {"C": clk, "D": d, "CE": "$one", "R": "$zero"}
        ins.update(extra)
        if typ == "FDCE":
            ins.pop("R")
        self.cell("ff_" + q, typ, ins, {"Q": q})

    def json(self):
        return {"modules": {"top": {"attributes": {"top": 1}, "ports": self.ports, "cells": self.cells,
                                    "netnames": self.netnames}}}


def sync_chain(n, src, name):
    """src (clock ca) -> name.g1 -> name.g2 on cb."""
    n.ff(name + ".g1", src, n.cb)
    n.ff(name + ".g2", name + ".g1", n.cb)


def case_good():
    n = Net()
    n.ff("cnt_g", "d0", n.ca)
    sync_chain(n, "cnt_g", "g_cnt")
    return n, "sync g_cnt.g1 lib gray\n", 0, "ok   sync   g_cnt.g1"


def case_gray_by_gates():
    # the defect of aed57ed: Gray = b ^ (b >> 1) computed by a LUT2 in front of g1
    n = Net()
    n.ff("cnt0", "d0", n.ca)
    n.ff("cnt1", "d1", n.ca)
    n.cell("lut", "LUT2", {"I0": "cnt0", "I1": "cnt1"}, {"O": "gray0"})
    sync_chain(n, "gray0", "g_cnt")
    return n, "sync g_cnt.g1 lib gray\n", 1, "D through logic (LUT2)"


def case_srl():
    # a synchroniser yosys packed into an SRL16E: no flip-flop to resolve in
    n = Net()
    n.ff("ack", "d0", n.ca)
    n.cell("srl", "SRL16E", {"CLK": n.cb, "D": "ack", "CE": "$one", "A0": "$zero"}, {"Q": "ack4"})
    n.ff("use", "ack4", n.cb)
    return n, "sync ack4 lib ack\n", 1, "first stage is a SRL16E"


def case_locked_through_logic():
    n = Net()
    n.cell("mmcm", "MMCME2_ADV", {"CLKIN1": "ref"}, {"LOCKED": "locked"})
    n.ff("other", "d0", n.cb)
    n.cell("mux", "LUT3", {"I0": "locked", "I1": "other", "I2": "sel"}, {"O": "rd"})
    n.ff("reg_rdata", "rd", n.cb)
    return n, "", 1, "FAIL ?      reg_rdata"


def case_unlisted():
    n = Net()
    n.ff("a", "d0", n.ca)
    sync_chain(n, "a", "s")
    return n, "", 1, "not in the crossing list"


def case_stale():
    n = Net()
    n.ff("a", "d0", n.ca)
    sync_chain(n, "a", "s")
    return n, "sync s.g1 lib a\nsync gone.g1 lib renamed away\n", 1, "FAIL stale  gone.g1"


def case_reset_bridge():
    n = Net()
    n.ff("rst_a", "d0", n.ca)
    n.ff("rst_b", "$one", n.cb, typ="FDCE", CLR="rst_a")
    return n, "reset rst_b lib bridge\n", 0, "ok   reset  rst_b"


def case_bundle():
    # data held by a handshake: any structure, named by its source
    n = Net()
    n.ff("shadow", "d0", n.ca)
    n.ff("req", "d1", n.ca)
    sync_chain(n, "req", "r")
    n.cell("lut", "LUT2", {"I0": "shadow", "I1": "x"}, {"O": "m"})
    n.ff("taken", "m", n.cb)
    return n, "sync r.g1 lib req\nbundle shadow lib held while req pends\n", 0, "ok   bundle"


def bridge(n):
    """x (clock ca) asserts s_rs (clock cb) through PRE: a reset bridge"""
    n.ff("x", "d0", n.ca)
    n.ff("s_rs", "$zero", n.cb, typ="FDPE", PRE="x")
    return "reset s_rs lib bridge\n"


def case_counter_from_async_reset():
    # cnt[1:0] (not reset) increments under !srst: its CE cone holds s_rs
    n = Net()
    lst = bridge(n)
    n.cell("en", "LUT2", {"I0": "s_rs", "I1": "ev"}, {"O": "ce"})
    n.ff("ev", "d1", n.cb)
    for i in range(2):
        n.cell("inc%d" % i, "LUT2", {"I0": "cnt%d" % i, "I1": "cnt0"}, {"O": "nx%d" % i})
        n.ff("cnt%d" % i, "nx%d" % i, n.cb, CE="ce")
        n.netnames["cnt"] = {"bits": [n.net("cnt0"), n.net("cnt1")]}
    return n, lst, 1, "FAIL async cnt"


def case_counter_from_pulse():
    # the fix: a one-bit event flop between: the counter's cone holds only flops
    n = Net()
    lst = bridge(n)
    n.cell("en", "LUT2", {"I0": "s_rs", "I1": "evd"}, {"O": "ev_d"})
    n.ff("evd", "d1", n.cb)
    n.ff("ev", "ev_d", n.cb)
    for i in range(2):
        n.cell("inc%d" % i, "LUT2", {"I0": "cnt%d" % i, "I1": "cnt0"}, {"O": "nx%d" % i})
        n.ff("cnt%d" % i, "nx%d" % i, n.cb, CE="ev")
        n.netnames["cnt"] = {"bits": [n.net("cnt0"), n.net("cnt1")]}
    return n, lst, 0, "1 one-bit registers load from them"


def case_held_register():
    # a register the bridge resets (R pin) may load from it: it is held
    n = Net()
    lst = bridge(n)
    for i in range(2):
        n.cell("lg%d" % i, "LUT2", {"I0": "s_rs", "I1": "st%d" % i}, {"O": "sn%d" % i})
        n.ff("st%d" % i, "sn%d" % i, n.cb, R="s_rs")
        n.netnames["st"] = {"bits": [n.net("st0"), n.net("st1")]}
    return n, lst, 0, "0 multi-bit registers"


CASES = [case_counter_from_async_reset, case_counter_from_pulse, case_held_register, case_good, case_gray_by_gates, case_srl, case_locked_through_logic, case_unlisted, case_stale,
         case_reset_bridge, case_bundle]


def main():
    bad = 0
    with tempfile.TemporaryDirectory() as tmp:
        for case in CASES:
            n, lst, want_rc, want_text = case()
            nl, cl = os.path.join(tmp, "n.json"), os.path.join(tmp, "c.txt")
            with open(nl, "w") as f:
                json.dump(n.json(), f)
            with open(cl, "w") as f:
                f.write(lst)
            r = subprocess.run([sys.executable, LINT, nl, cl], capture_output=True, text=True)
            ok = r.returncode == want_rc and want_text in r.stdout
            bad += not ok
            print("%-4s %-26s exit %d%s" % ("ok" if ok else "FAIL", case.__name__, r.returncode,
                                           "" if ok else "\n" + r.stdout + r.stderr))
    print("%d cases, %d wrong" % (len(CASES), bad))
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
