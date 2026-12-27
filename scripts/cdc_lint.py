#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Clock-domain crossings of a synthesised netlist, checked by structure.

  cdc_lint.py NETLIST.json CROSSINGS.txt [TOP]

Reads the flattened yosys netlist (write_json after synth_xilinx -flatten),
finds every input pin of a clocked cell whose logic cone reaches a clocked
cell of another clock domain (or an asynchronous primitive output such as
MMCM LOCKED or IDELAYCTRL RDY), and checks it against the crossing list.

A crossing endpoint is named by the net its cell drives (the flattened
register name, e.g. g_now.g1). Each line of CROSSINGS.txt names endpoints by
a glob on that name and says what the crossing must be:

  sync    a synchroniser: the endpoint is the D pin of an FDRE/FDSE/FDCE/FDPE
          (not an SRL, not LUT RAM), driven by exactly one flip-flop of the
          other domain (or one asynchronous primitive output) with no logic
          in between, and its Q drives only D pins of flip-flops of its own
          domain (the second stage), at least one: a chain of two flops.
          A multi-bit synchroniser is a Gray bus: every bit obeys this, so
          every bit's source is a register (a Gray code computed by gates
          can glitch, and the synchroniser can catch the glitch).
  reset   an asynchronous set/clear pin (PRE/CLR) driven by a flip-flop or an
          asynchronous primitive, through at most one inverter: a reset
          bridge (asynchronous assertion, release on the endpoint's clock).
  bundle  data qualified by a handshake or FIFO pointer that has its own
          sync line: any structure is accepted, because the qualifier
          guarantees the data is stable when it is used. Every bundle must
          say who guarantees it.

A reset bridge asserted from another clock domain (not from an
asynchronous primitive: a dead clock makes its whole domain moot) changes
its output at any moment of its own clock. Its domain may use it as a
synchronous reset, because the registers it resets are then held for many
cycles and settle; but a multi-bit register it does NOT reset must not load
from it (through its D or CE cone): an edge in the middle of its setup
window can update some of its bits and not others, a value it never had (a
counter's half-done increment). Each such register is an error; one flop
in between (an event pulse register) is the fix.

Every crossing endpoint must match a line, and every line must match at
least one endpoint (a stale line is an error: a renamed synchroniser must
not leave a hole). Input pins from package pins (IBUF, IDDR inputs) are not
crossings: their timing is the I/O interface's.

Exit status 0 when everything is as listed, 1 otherwise; the report lists
every crossing with its verdict.
"""
import fnmatch
import json
import os
import re
import sys
from collections import defaultdict

FLOPS = {"FDRE", "FDSE", "FDCE", "FDPE"}
COMB = {"LUT1", "LUT2", "LUT3", "LUT4", "LUT5", "LUT6", "CARRY4", "MUXF7", "MUXF8", "INV", "BUF"}
INVERTERS = {"INV", "LUT1"}
LUTRAM = {"RAM32M", "RAM64M", "RAM32X1D", "RAM64X1D", "RAM128X1D", "RAM32X1S", "RAM64X1S", "RAM16X1D",
          "RAMD32", "RAMS32", "RAMD64E", "RAM32M16", "RAM64M8"}
CLOCK_PINS = {"C", "CLK", "WCLK", "CLKARDCLK", "CLKBWRCLK", "CLKA", "CLKB"}
ASYNC_PINS = {"PRE", "CLR"}
# primitive outputs with no clock of their own: asynchronous to every domain
ASYNC_OUT = {("MMCME2_ADV", "LOCKED"), ("MMCME2_BASE", "LOCKED"), ("PLLE2_ADV", "LOCKED"),
             ("PLLE2_BASE", "LOCKED"), ("IDELAYCTRL", "RDY")}
# cells whose outputs are package pins seen by the fabric (not crossings)
PIN_OUT = {"IBUF", "IBUFDS", "IOBUF", "IBUFG", "IDELAYE2"}
CLOCK_BUFS = {"BUFG", "BUFGCTRL", "BUFH", "BUFR", "BUFIO", "BUFHCE", "BUFGCE"}


def main():
    if len(sys.argv) not in (3, 4):
        sys.exit(__doc__)
    netlist, crossings = sys.argv[1], sys.argv[2]
    top = sys.argv[3] if len(sys.argv) == 4 else None
    with open(netlist) as f:
        mods = json.load(f)["modules"]
    if top is None:
        tops = [k for k, v in mods.items() if v.get("attributes", {}).get("top")]
        top = tops[0] if tops else "b210"
    m = mods[top]
    cells = m["cells"]

    # bit -> its names (shortest first); bit -> driver; bit -> loads
    names = defaultdict(list)
    for n, v in m["netnames"].items():
        for i, b in enumerate(v["bits"]):
            if isinstance(b, int):
                names[b].append((n, i, len(v["bits"])))
    for b in names:
        names[b].sort(key=lambda x: (x[0].startswith("$"), x[0].count("."), len(x[0]), x[0]))
    driver, loads = {}, defaultdict(list)
    for p, v in m["ports"].items():
        if v["direction"] in ("input", "inout"):
            for b in v["bits"]:
                if isinstance(b, int):
                    driver[b] = ("port", p)
    for cn, c in cells.items():
        for p, bits in c["connections"].items():
            d = c["port_directions"].get(p, "input")
            for b in bits:
                if not isinstance(b, int):
                    continue
                if d == "output":
                    driver[b] = (cn, p)
                else:
                    loads[b].append((cn, p))

    def bitname(b):
        if b not in names:
            return "$%d" % b
        n, i, w = names[b][0]
        return n if w == 1 else "%s[%d]" % (n, i)

    # a bit with no public name (yosys's abc9 can leave a flop's output with
    # generated names only): the identifier at the source location of the
    # cell that drives it, e.g. "x_rst" from fpga/rtl/b210.v:174.13-174.18;
    # outside the top's own file it is prefixed with the file's stem
    src_lines = {}

    def src_names(b):
        d = driver.get(b)
        if d is None or d[0] == "port":
            return []
        out = []
        for loc in str(cells[d[0]].get("attributes", {}).get("src", "")).split("|"):
            mm = re.match(r"(.+):(\d+)\.(\d+)-(\d+)\.(\d+)$", loc)
            if not mm or mm.group(2) != mm.group(4) or not os.path.isfile(mm.group(1)):
                continue
            if mm.group(1) not in src_lines:
                with open(mm.group(1), errors="replace") as f:
                    src_lines[mm.group(1)] = f.read().split("\n")
            line = src_lines[mm.group(1)][int(mm.group(2)) - 1]
            ident = line[int(mm.group(3)) - 1:int(mm.group(5)) - 1]
            if re.match(r"^[A-Za-z_][A-Za-z0-9_]*$", ident):
                stem = os.path.splitext(os.path.basename(mm.group(1)))[0]
                out.append(ident if stem == top else "%s:%s" % (stem, ident))
        return out

    def allnames(b):
        public = [n for n, _, _ in names.get(b, []) if not n.startswith("$")]
        if public:
            return public
        return src_names(b) + [n for n, _, _ in names.get(b, [])] or ["$%d" % b]

    def basename(b):
        return allnames(b)[0] if isinstance(b, int) else str(b)

    def matches(pat, b_or_label):
        if isinstance(b_or_label, int):
            return any(fnmatch.fnmatchcase(n, pat) for n in allnames(b_or_label))
        return fnmatch.fnmatchcase(b_or_label, pat)

    # clock domains: a clock pin's net, followed back through clock buffers
    def clock_root(b):
        seen = 0
        while b in driver and seen < 8:
            cn, p = driver[b]
            if cn == "port" or cells[cn]["type"] not in CLOCK_BUFS:
                break
            b = cells[cn]["connections"]["I" if "I" in cells[cn]["connections"] else "I0"][0]
            seen += 1
        return b

    domain_name = {}

    def domain_of_bit(b):
        if not isinstance(b, int):
            return None                      # constant clock: not clocked
        r = clock_root(b)
        if r not in domain_name:
            # name the domain by the buffered clock net (shortest name)
            domain_name[r] = basename(b)
        return domain_name[r]

    def cell_domain(c):
        for p in sorted(CLOCK_PINS & set(c["connections"])):
            d = domain_of_bit(c["connections"][p][0])
            if d is not None:
                return d
        return None

    clocked = {}
    for cn, c in cells.items():
        if c["type"] in COMB or c["type"] in CLOCK_BUFS:
            continue
        d = cell_domain(c)
        if d is not None:
            clocked[cn] = d

    # sources of a bit: walk back through logic; a LUT RAM's output is its
    # stored state (its write clock) plus its read address (logic)
    memo = {}

    def sources(b):
        if b in memo:
            return memo[b]
        memo[b] = set()                      # cuts combinational loops
        out = set()                          # (kind, domain, source label, through logic)
        if not isinstance(b, int):
            out.add(("const", None, str(b), False))
        elif b not in driver:
            out.add(("undriven", None, bitname(b), False))
        else:
            cn, p = driver[b]
            if cn == "port":
                out.add(("pin", None, p, False))
            else:
                c = cells[cn]
                t = c["type"]
                if t in COMB:
                    for q, bits in c["connections"].items():
                        if c["port_directions"].get(q) == "input":
                            for x in bits:
                                for k, dm, lab, _ in sources(x):
                                    out.add((k, dm, lab, True))
                elif t in LUTRAM:
                    out.add(("lutram", clocked.get(cn), cn, True))
                    # RAM32M/RAM64M: DOx reads at ADDRx; others: every address
                    rd = ["ADDR" + p[2:]] if p.startswith("DO") and "ADDR" + p[2:] in c["connections"] else None
                    for q, bits in c["connections"].items():
                        if (q in rd) if rd else (q.startswith(("ADDR", "DPRA")) or (q[:1] == "A" and q[1:].isdigit())):
                            for x in bits:
                                for k, dm, lab, _ in sources(x):
                                    out.add((k, dm, lab, True))
                elif (t, p) in ASYNC_OUT:
                    out.add(("async", "async", "%s.%s" % (cn, p), False))
                elif t in PIN_OUT:
                    out.add(("pin", None, cn, False))
                elif cn in clocked:
                    out.add(("flop" if t in FLOPS else t, clocked[cn], b, False))
                else:
                    out.add(("other", None, "%s(%s).%s" % (cn, t, p), False))
        memo[b] = out
        return out

    # every input pin of every clocked cell
    findings = []                            # (endpoint label, base, verdict ok, kind, detail)
    endpoints = []
    for cn, dom in clocked.items():
        c = cells[cn]
        t = c["type"]
        for p, bits in c["connections"].items():
            if c["port_directions"].get(p) != "input" or p in CLOCK_PINS:
                continue
            # a LUT RAM's read address is logic in the reader's domain, not
            # an input of its write clock: it is followed from the output
            if t in LUTRAM and (p in ("ADDRA", "ADDRB", "ADDRC") or p.startswith("DPRA")):
                continue
            for i, b in enumerate(bits):
                foreign = [s for s in sources(b) if s[1] is not None and s[1] != dom]
                if foreign:
                    endpoints.append((cn, t, dom, p, i, b, foreign))

    # name each endpoint by the net its cell drives (Q for a flop)
    def out_bit(cn):
        c = cells[cn]
        for p in ("Q", "O", "DO", "DOA", "P", "Q1"):
            if p in c["connections"] and isinstance(c["connections"][p][0], int):
                return c["connections"][p][0]
        return None

    rules = []
    with open(crossings) as f:
        for ln, line in enumerate(f, 1):
            line = line.split("#", 1)[0].strip()
            if not line:
                continue
            parts = line.split(None, 3)
            if len(parts) < 4 or parts[0] not in ("sync", "reset", "bundle"):
                sys.exit("%s:%d: want: sync|reset|bundle PATTERN OWNER WHAT" % (crossings, ln))
            rules.append({"kind": parts[0], "pat": parts[1], "owner": parts[2], "what": parts[3], "hits": 0,
                          "line": ln})

    # one row per crossing pin; printed grouped by (crossing, verdict)
    rows = defaultdict(lambda: [0, set()])
    for cn, t, dom, p, i, b, foreign in endpoints:
        ob = out_bit(cn)
        base = basename(ob) if ob is not None else cn
        src_doms = ",".join(sorted({s[1] for s in foreign}))

        def fits(r):
            if r["kind"] == "bundle":     # named by its source: every foreign source is the bundle's
                return all(matches(r["pat"], s[2]) for s in foreign)
            return ob is not None and matches(r["pat"], ob)
        rule = next((r for r in rules if fits(r)), None)
        label = base
        if rule is not None and rule["kind"] != "bundle" and ob is not None:
            label = next((n for n in allnames(ob) if fnmatch.fnmatchcase(n, rule["pat"])), base)
        problems = []
        if rule is None:
            problems.append("not in the crossing list")
            kind = "?"
        else:
            kind = rule["kind"]
            rule["hits"] += 1
            if kind == "sync":
                if t not in FLOPS:
                    problems.append("first stage is a %s, not a flip-flop" % t)
                if p != "D":
                    problems.append("enters pin %s, not D" % p)
                srcs = sources(b)
                if len(srcs) != 1 or any(s[3] for s in srcs):
                    d = driver.get(b)
                    via = cells[d[0]]["type"] if d and d[0] != "port" else "?"
                    problems.append("D through logic (%s), %d sources" % (via, len(srcs)))
                elif next(iter(srcs))[0] not in ("flop", "async"):
                    problems.append("source is a %s, not a flip-flop" % next(iter(srcs))[0])
                if ob is not None and t in FLOPS:
                    ld = loads.get(ob, [])
                    second = [(x, q) for x, q in ld if cells[x]["type"] in FLOPS and q == "D" and clocked.get(x) == dom]
                    other = [(x, q) for x, q in ld if (x, q) not in second]
                    if not second:
                        problems.append("no second flip-flop stage")
                    if other:
                        problems.append("first stage also drives %s" % ",".join(
                            sorted({"%s.%s" % (cells[x]["type"], q) for x, q in other})))
            elif kind == "reset":
                if p not in ASYNC_PINS:
                    problems.append("enters pin %s, not PRE/CLR" % p)
                d = driver.get(b)
                if d is not None and d[0] != "port" and cells[d[0]]["type"] in COMB \
                        and cells[d[0]]["type"] not in INVERTERS:
                    problems.append("through logic (%s)" % cells[d[0]]["type"])
                if any(s[0] not in ("flop", "async") for s in sources(b)):
                    problems.append("source is not a flip-flop")
        verdict = "ok" if not problems else "FAIL"
        key = (verdict, kind, label, dom, src_doms, "%s.%s" % (t, p), "; ".join(problems),
               rule["owner"] if rule else "-")
        rows[key][0] += 1
        if kind == "bundle" or rule is None:
            for s in foreign:
                rows[key][1].add(bitname(s[2]).split("[")[0] if isinstance(s[2], int) else s[2])

    # registers that load from a reset bridge asserted from another clock
    bridges = defaultdict(set)               # domain -> Q bits of its bridges
    for cn, t, dom, p, i, b, foreign in endpoints:
        rule = next((r for r in rules if r["kind"] == "reset" and out_bit(cn) is not None
                     and matches(r["pat"], out_bit(cn))), None)
        if rule is not None and p in ASYNC_PINS and any(s[1] != "async" for s in foreign):
            bridges[dom].add(out_bit(cn))

    def cone(b, seen):
        """flop/primitive output bits reaching b through combinational cells"""
        if not isinstance(b, int) or b in seen:
            return set()
        seen.add(b)
        d = driver.get(b)
        if d is None or d[0] == "port":
            return set()
        c = cells[d[0]]
        if c["type"] in COMB:
            out = set()
            for q, bits in c["connections"].items():
                if c["port_directions"].get(q) == "input":
                    for x in bits:
                        out |= cone(x, seen)
            return out
        return {b}

    hazards = defaultdict(set)               # (register, bridge) -> bits
    for dom, qs in bridges.items():
        for cn, d in clocked.items():
            c = cells[cn]
            if d != dom or c["type"] not in FLOPS or out_bit(cn) in qs:
                continue
            conn = c["connections"]
            loads = set()
            for p in ("D", "CE"):
                for x in conn.get(p, []):
                    loads |= cone(x, set())
            hit = loads & qs
            if not hit:
                continue
            held = set()
            for p in ("R", "S", "PRE", "CLR"):
                for x in conn.get(p, []):
                    held |= cone(x, set())
            if held & qs:
                continue                     # reset by the bridge: held, settles
            hazards[(basename(out_bit(cn)), ",".join(sorted(bitname(q) for q in hit)))].add(out_bit(cn))
    bad_async = 0
    for (reg, via), bits in sorted(hazards.items()):
        if len(bits) > 1:
            bad_async += 1
            print("FAIL async %-26s %3d bits loads from %s, asserted from another clock and not resetting it: "
                  "a half-done update is possible" % (reg, len(bits), via))
    singles = sum(1 for bits in hazards.values() if len(bits) == 1)
    print("async-asserted resets: %d bridge bits, %d one-bit registers load from them (a flop resolves), "
          "%d multi-bit registers" % (sum(len(v) for v in bridges.values()), singles, bad_async))

    bad = bad_async
    for key in sorted(rows, key=lambda k: (k[0] == "ok", k[2], k[5])):
        verdict, kind, label, dom, src_doms, pin, problems, owner = key
        n, srcs = rows[key]
        if verdict != "ok":
            bad += 1
        line = "%-4s %-6s %-26s %3d bit%s %-7s <- %-8s %-12s %s" % (
            verdict, kind, label, n, " " if n == 1 else "s", dom, src_doms, pin, owner)
        if problems:
            line += "  " + problems
        if srcs and (len(srcs) <= 4 or verdict != "ok"):
            line += "  (from %s)" % ", ".join(sorted(srcs))
        elif srcs:
            line += "  (from %s, ... %d sources)" % (", ".join(sorted(srcs)[:3]), len(srcs))
        print(line)
    for r in rules:
        if r["hits"] == 0:
            bad += 1
            print("FAIL stale  %-26s line %d of %s matches no crossing (%s: %s)" % (
                r["pat"], r["line"], crossings, r["owner"], r["what"]))
    print("domains: %s" % ", ".join(sorted(set(domain_name.values()))))
    print("cdc: %d crossings (%d pins), %d wrong" % (len(rows), sum(v[0] for v in rows.values()), bad))
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
