#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Mutants of the FPGA RTL for scripts/mutate.sh.

Each mutant is one small change at one place in one file: an operator
swapped, a comparison moved by one (< for <=), an addition made a
subtraction, a negation dropped, a constant inverted. The benches then say
whether the design's tests notice it. A mutant no bench notices is either a
gap in the benches or an equivalent change (one that cannot alter
behaviour); both are reported, and every survivor has to be classified by
hand.

Operators are found by a small lexer on the code part of a line, not by
text search: `<=` is a comparison only where it is not the statement's
non-blocking assignment, `<` is never part of `<<` or `<=`, and nothing
inside a bit range [..] or a parameter declaration is touched (a width
change is not a logic slip; it mostly fails to elaborate). Code between
`ifndef SYNTHESIS and its `endif is a simulation-only check, not design:
it is not mutated.

  mutate.py list            one line per mutant: id, file, line, old, new
  mutate.py apply ID DIR    copy fpga/rtl into DIR with that mutant applied
  mutate.py count           mutants per operator class
"""
import os
import re
import shutil
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RTL = os.path.join(ROOT, "fpga", "rtl")

# (class, old token, new token). A token is matched as a whole operator.
SWAPS = [
    ("logic", "&&", "||"),
    ("logic", "||", "&&"),
    ("equality", "==", "!="),
    ("equality", "!=", "=="),
    ("bitwise", "&", "|"),
    ("bitwise", "|", "&"),
    ("bitwise", "^", "&"),
    ("shift", ">>", "<<"),
    ("shift", "<<", ">>"),
    ("constant", "1'b0", "1'b1"),
    ("constant", "1'b1", "1'b0"),
    # relational: the boundary moved by one, and the direction reversed
    ("relational", "<", "<="),
    ("relational", "<=", "<"),
    ("relational", ">", ">="),
    ("relational", ">=", ">"),
    ("relational", "<", ">"),
    ("relational", ">", "<"),
    # arithmetic
    ("arithmetic", "+", "-"),
    ("arithmetic", "-", "+"),
    # a negation dropped
    ("negation", "!", ""),
    ("negation", "~", ""),
]

# operators, longest first, as the lexer splits them
OPS = ["<<<", ">>>", "===", "!==", "&&", "||", "==", "!=", "<=", ">=", "<<", ">>", "->", "+:", "-:",
       "<", ">", "+", "-", "!", "~", "&", "|", "^", "=", "?", ":", "(", ")", "[", "]", "{", "}", ";", ","]
DECL = re.compile(r"^\s*(localparam|parameter|input|output|inout|integer|genvar|`)\b")


def code_part(line: str) -> str:
    """The line without its comment: a change in a comment observes nothing."""
    for marker in ("//", "/*"):
        i = line.find(marker)
        if i >= 0:
            line = line[:i]
    return line


def tokens(code: str):
    """(position, text) of operators and words, skipping string literals."""
    out = []
    i = 0
    n = len(code)
    while i < n:
        c = code[i]
        if c.isspace():
            i += 1
            continue
        if c == '"':
            j = code.find('"', i + 1)
            i = n if j < 0 else j + 1
            continue
        m = re.match(r"\d+'[sS]?[bBoOdDhH][0-9a-fA-F_xXzZ?]+|[A-Za-z_$`][A-Za-z0-9_$]*|\d[\d_]*(\.\d+)?", code[i:])
        if m:
            out.append((i, m.group(0)))
            i += len(m.group(0))
            continue
        for op in OPS:
            if code.startswith(op, i):
                out.append((i, op))
                i += len(op)
                break
        else:
            out.append((i, c))
            i += 1
    return out


def sites(code: str):
    """Mutable operator positions of one line: (position, token)."""
    if not code.strip() or code.lstrip().startswith(("`", "*")) or DECL.match(code):
        return []
    toks = tokens(code)
    out = []
    paren = bracket = brace = 0
    # per statement: has its non-blocking assignment (or an `=`) been seen
    assigned = False
    decl = re.match(r"^\s*(wire|reg|assign)\b", code) is not None
    for k, (i, t) in enumerate(toks):
        if t == ";":
            assigned = False
            continue
        if t in ("begin", "end", "else"):
            assigned = False
            continue
        if t == "(":
            paren += 1
        elif t == ")":
            paren -= 1
            if paren == 0 and k >= 1:
                # `if (...)` / `case (...)` closes: a statement follows
                assigned = False
        elif t == "[":
            bracket += 1
        elif t == "]":
            bracket -= 1
        elif t == "{":
            brace += 1
        elif t == "}":
            brace -= 1
        if bracket > 0 or (t == "]"):
            continue                          # widths and indices are not logic slips
        if t == "=":
            assigned = True
            continue
        if t == "<=" and paren == 0 and brace == 0 and not assigned and not decl:
            assigned = True                   # the non-blocking assignment itself
            continue
        if t in ("+:", "-:"):
            continue
        if t == "-" and k >= 1 and toks[k - 1][1] in ("(", "=", "<=", ",", "?", ":", "{", "return"):
            continue                          # a unary minus
        out.append((i, t))
    return out


def mutants():
    out = []
    for name in sorted(os.listdir(RTL)):
        if not name.endswith(".v"):
            continue
        with open(os.path.join(RTL, name)) as f:
            lines = f.readlines()
        sim_only = 0                          # `if(n)def nesting inside `ifndef SYNTHESIS
        for no, line in enumerate(lines, 1):
            code = code_part(line)
            word = code.split()[0] if code.split() else ""
            if sim_only:
                if word in ("`ifdef", "`ifndef"):
                    sim_only += 1
                elif word == "`endif":
                    sim_only -= 1
                continue
            if code.split()[:2] == ["`ifndef", "SYNTHESIS"]:
                sim_only = 1
                continue
            for i, t in sites(code):
                for cls, old, new in SWAPS:
                    if t == old:
                        out.append((name, no, i, old, new, cls))
    out.sort(key=lambda m: (m[0], m[1], m[2], m[3], m[4]))
    return out


def manifest():
    for k, (name, line, _, old, new, cls) in enumerate(mutants()):
        print(f"{k}\t{name}\t{line}\t{old}\t{new}\t{cls}")


def apply(mid: int, dest: str):
    ms = mutants()
    if not 0 <= mid < len(ms):
        sys.exit(f"no mutant {mid} (0 .. {len(ms) - 1})")
    name, line, i, old, new, _ = ms[mid]
    os.makedirs(dest, exist_ok=True)
    for f in os.listdir(RTL):
        if f.endswith(".v") or f.endswith(".vh"):
            shutil.copy(os.path.join(RTL, f), os.path.join(dest, f))
    with open(os.path.join(RTL, name)) as f:
        lines = f.readlines()
    target = lines[line - 1]
    if target[i:i + len(old)] != old:
        sys.exit(f"mutant {mid}: {old!r} not at column {i} of line {line}")
    lines[line - 1] = target[:i] + new + target[i + len(old):]
    with open(os.path.join(dest, name), "w") as f:
        f.writelines(lines)


def count():
    from collections import Counter
    c = Counter(m[5] for m in mutants())
    for k, v in sorted(c.items()):
        print(f"{k}\t{v}")
    print(f"total\t{sum(c.values())}")


if __name__ == "__main__":
    if len(sys.argv) >= 2 and sys.argv[1] == "list":
        manifest()
    elif len(sys.argv) >= 2 and sys.argv[1] == "count":
        count()
    elif len(sys.argv) == 4 and sys.argv[1] == "apply":
        apply(int(sys.argv[2]), sys.argv[3])
    else:
        sys.exit(__doc__)
