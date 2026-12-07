#!/usr/bin/env python3
"""Simplified state diagrams of Event_Logic.ino and event_logic.rs, extracted from the AST.

Nothing is hand-drawn: every box/arrow comes from a statement in the source and the chain of
conditions guarding it (same extraction as ast_compare.py's event_guards.md).

  Rust  (out/state_rs.png):  states = `Phase` variants. One arrow per `flight_phase = Phase::X`
        (plus the `*self = Flight::new` reset). Source = the `flight_phase == Phase::Y` test in
        its guard; label = the rest of the guard + events returned under that guard.
        Events that change no phase but test one are drawn as self-loops.
  C++   (out/state_ino.png): the C++ has no phase variable; its state is the `events.*` flags.
        One box per block that sets flags; arrows come from each flag its guard requires true.

Staging (2-stage / airstart) logic changes no phase/core flag and is listed in a side box.
Usage: python state_diagram.py
"""
import re
import subprocess

import tree_sitter_cpp
import tree_sitter_rust
from tree_sitter import Language, Parser

import ast_compare as ac

EV_WRAP = 44


def split_and(cond: str):
    """Split a condition on top-level && (outer parens removed)."""
    c = ac.squash(cond)
    while c.startswith("(") and c.endswith(")") and balanced(c[1:-1]):
        c = c[1:-1].strip()
    out, depth, cur, i = [], 0, "", 0
    while i < len(c):
        ch = c[i]
        depth += ch in "([{"
        depth -= ch in ")]}"
        if depth == 0 and c.startswith("&&", i):
            out.append(cur.strip())
            cur, i = "", i + 2
            continue
        cur += ch
        i += 1
    out.append(cur.strip())
    return [t for t in out if t]


def balanced(s: str) -> bool:
    d = 0
    for ch in s:
        d += ch in "([{"
        d -= ch in ")]}"
        if d < 0:
            return False
    return d == 0


def terms(path):
    out = []
    for cond in path:
        for t in split_and(cond):
            # `let (FlightProfile::TwoStage{..}, StageState::..) = (..)` -> readable, same meaning
            m = re.match(r"let \(FlightProfile::(\w+)\{", t)
            out.append(f"flight_profile is {m.group(1)}" if m else t)
    return out


def label_lines(lines, width=EV_WRAP):
    import textwrap
    out = []
    for kind, text in lines:
        for i, l in enumerate(textwrap.wrap(text, width, subsequent_indent="   ") or [""]):
            out.append(ac.dot_escape(l) + "\\l")
    return "".join(out)


def html_lines(lines, width=EV_WRAP):
    """Graphviz HTML-like label: events bold green, conditions plain."""
    import html
    import textwrap
    rows = []
    for kind, text in lines:
        for l in textwrap.wrap(text, width, subsequent_indent="   ") or [""]:
            l = html.escape(l)
            if kind == "event":
                l = f'<B><FONT COLOR="#146c43">{l}</FONT></B>'
            elif kind == "title":
                l = f"<B>{l}</B>"
            rows.append(l)
    return "<" + '<BR ALIGN="LEFT"/>'.join(rows) + '<BR ALIGN="LEFT"/>>'


def event_names(evs):
    seen = []
    for e in evs:
        if e not in seen:
            seen.append(e)
    return seen


def render(dot, png):
    p = png.with_suffix(".dot")
    p.write_text(dot)
    subprocess.run(["dot", "-Tpng", "-Gdpi=120", str(p), "-o", str(png)], check=True)


HEADER = [
    "digraph S {",
    '  graph [fontname="Helvetica", fontsize=18, labelloc=t, nodesep=0.5, ranksep=0.55, newrank=true];',
    '  node [fontname="Helvetica", fontsize=12];',
    '  edge [fontname="Menlo", fontsize=9, color="#555555"];',
]


# ======================================================================= Rust
def rust_diagram(rs_tree, rs_src: str) -> str:
    phases = re.findall(r"^\s*(\w+),", re.search(r"enum Phase\s*\{(.*?)\}", rs_src, re.S).group(1), re.M)
    # check_events(): Pad only runs liftoff_check, Landed/TimedOut return immediately
    gated = {"Pad", "Landed", "TimedOut"}
    active = [p for p in phases if p not in gated]

    trans = ac.sites(rs_tree, r"flight_phase\s*=(?!=)\s*Phase::(\w+)|\*self\s*=\s*Flight::new")
    evs = ac.sites(rs_tree, ac.EVENT_RE)
    used_ev = set()

    def src_phases(ts):
        for t in ts:
            m = re.fullmatch(r"(?:self\.)?flight_phase\s*==\s*Phase::(\w+)", t)
            if m:
                return [m.group(1)]
            m = re.fullmatch(r"!matches!\((?:self\.)?flight_phase,\s*([\w:| ]+)\)", t)
            if m:
                excl = {x.strip().split("::")[-1] for x in m.group(1).split("|")}
                return [p for p in phases if p not in excl]
        return None

    def is_phase_term(t):
        return re.search(r"flight_phase\s*==\s*Phase::|matches!\((self\.)?flight_phase", t) is not None

    def attached(func, path):
        out = []
        for i, (m, f, line, p) in enumerate(evs):
            if f == func and p[: len(path)] == path:
                out.append(m.group(1))
                used_ev.add(i)
        return event_names(out)

    lines = HEADER + [
        '  graph [label="rust/flight/src/event_logic.rs — flight phases (extracted from AST)"];',
        '  node [shape=box, style="rounded,filled", fillcolor="#cfe2ff"];',
    ]
    for p in phases:
        extra = ', fillcolor="#e9ecef"' if p in ("Landed", "TimedOut") else ""
        lines.append(f'  {p} [label="{p}"{extra}];')
    lines.append(f'  ANY [label="any of\\n{", ".join(active)}", shape=box, style="dashed,rounded", fillcolor=white];')

    edges = []
    for m, func, line, path in trans:
        dst = m.group(1) or "Pad"
        ts = terms(path)
        srcs = src_phases(ts)
        if srcs is None:
            srcs = ["ANY"]                # no phase test: runs in every active phase
        elif sorted(srcs) == sorted(active):
            srcs = ["ANY"]
        rest = [ac.norm_cond(t) for t in ts if not is_phase_term(t)
                and not re.fullmatch(r"!?\(?(self\.)?settings\.flight_profile\s*==\s*FlightProfile::Booster\)?", t)]
        ev = attached(func, path)
        lab = [("event", " / ".join(ev))] if ev else []
        if m.group(0).startswith("*self"):
            lab.append(("title", "reset: Flight::new()"))
        lab += [("cond", r) for r in rest]
        lab.append(("cond", f"[{func[3:]} L{line}]"))
        for s in srcs:
            edges.append(f"  {s} -> {dst} [label={html_lines(lab)}];")

    # events that test a phase but change none -> self loop; the rest -> side box
    loops, side = {}, {}
    for i, (m, func, line, path) in enumerate(evs):
        if i in used_ev:
            continue
        ts = terms(path)
        srcs = src_phases(ts)
        if srcs and len(srcs) == 1:
            loops.setdefault((srcs[0], func, tuple(path[:1])), []).append((m.group(1), ts, line))
        else:
            side.setdefault(func, []).append(m.group(1))
    for (ph, func, _), items in loops.items():
        ev = event_names(e for e, _, _ in items)
        ts = items[0][1]
        rest = [ac.norm_cond(t) for t in ts if not is_phase_term(t)
                and "FlightProfile::Booster" not in t]
        lab = [("event", " / ".join(ev) + "  (no phase change)")] + [("cond", r) for r in rest]
        lab.append(("cond", f"[{func[3:]} L{items[0][2]}]"))
        edges.append(f'  {ph} -> {ph} [style=dashed, label={html_lines(lab)}];')
    lines += edges

    side_lab = [("title", "Events that change no phase"), ("cond", "(conditions: out/event_guards.md;"),
                ("cond", " skipped in Pad/Landed/TimedOut)")]
    for func, ev in side.items():
        side_lab.append(("event", f"{func[3:]}: " + ", ".join(event_names(ev))))
    lines.append(f'  SIDE [shape=note, style=filled, fillcolor="#fff8e1", label={html_lines(side_lab, 60)}];')
    lines.append("  { rank=sink; SIDE; }")
    lines.append("}")
    return "\n".join(lines)


# ======================================================================== C++
STAGING = re.compile(r"settings\.fltProfile\s*==\s*'(2|A)'")


def cpp_diagram(cpp_tree) -> str:
    flag_sites = ac.sites(cpp_tree, r"events\.(\w+)\s*=(?!=)\s*(true|false)|events\s*=\s*resetEvents")
    evs = ac.sites(cpp_tree, ac.EVENT_RE)

    blocks = {}                                    # (func, path) -> info
    for m, func, line, path in flag_sites:
        key = (func, tuple(path))
        b = blocks.setdefault(key, {"line": line, "path": path, "set": [], "staging": False})
        b["set"].append(("RESET", None) if m.group(0).startswith("events =") else (m.group(1), m.group(2) == "true"))
        b["staging"] = any(STAGING.search(c) for c in path)

    core = {k: b for k, b in blocks.items() if not b["staging"]}
    setters = {}                                   # flag -> [block ids] that set it true
    for i, (k, b) in enumerate(core.items()):
        b["id"] = f"b{i}"
        for f, v in b["set"]:
            if v:
                setters.setdefault(f, []).append(b["id"])
    staged_flags = {f for b in blocks.values() if b["staging"] for f, v in b["set"] if v}

    used_ev = set()
    lines = HEADER + [
        '  graph [label="Main Code/Event_Logic.ino — events.* flags (extracted from AST)"];',
        '  node [shape=box, style="rounded,filled", fillcolor="#cfe2ff"];',
        '  START [label="every checkEvents() call", shape=box, style="dashed,rounded", fillcolor=white];',
    ]
    external = {}
    edges = []
    for (func, _), b in core.items():
        ts = terms(b["path"])
        own = {f for f, v in b["set"] if v}
        req = [re.fullmatch(r"events\.(\w+)", t).group(1) for t in ts if re.fullmatch(r"events\.(\w+)", t)]
        rest = [ac.norm_cond(t) for t in ts
                if not re.fullmatch(r"events\.(\w+)", t)
                and not any(re.fullmatch(rf"!events\.{f}", t) for f in own)
                and not re.fullmatch(r"!?\(?settings\.fltProfile\s*==\s*'B'\)?", t)]
        ev = []
        for i, (m, f, line, p) in enumerate(evs):
            if f == func and p[: len(b["path"])] == b["path"]:
                ev.append(m.group(1))
                used_ev.add(i)
        sets = ", ".join("RESET (events = resetEvents)" if f == "RESET" else (f if v else f"{f} = false")
                         for f, v in b["set"])
        lab = [("title", sets)]
        if ev:
            lab.append(("event", " / ".join(event_names(ev))))
        lab += [("cond", "if " + r) for r in rest] + [("cond", f"[L{b['line']}]")]
        fill = "#f8d7da" if any(not v for f, v in b["set"]) else "#cfe2ff"
        lines.append(f'  {b["id"]} [fillcolor="{fill}", label={html_lines(lab)}];')
        srcs = []
        for f in req:
            if f in setters:
                srcs += [s for s in setters[f] if s != b["id"]]
            else:
                xid = "x_" + f
                where = "set in staging block" if f in staged_flags else "set outside Event_Logic.ino"
                external[xid] = f"{f}\\n({where})"
                srcs.append(xid)
        for s in dict.fromkeys(srcs or ["START"]):
            edges.append(f"  {s} -> {b['id']};")
    for xid, lab in external.items():
        lines.append(f'  {xid} [label="{lab}", style="dashed,rounded", fillcolor=white];')
    lines += edges

    side = {}
    for i, (m, func, line, path) in enumerate(evs):
        if i in used_ev:
            continue
        prof = next((STAGING.search(c).group(1) for c in path if STAGING.search(c)), None)
        key = {"2": "fltProfile '2' (two-stage)", "A": "fltProfile 'A' (airstart)"}.get(prof, "no flag change")
        side.setdefault(key, []).append(m.group(1))
    side_lab = [("title", "Events that set no core flag"), ("cond", "(conditions: out/event_guards.md)")]
    for k, ev in side.items():
        side_lab.append(("event", f"{k}: " + ", ".join(event_names(ev))))
    lines.append(f'  SIDE [shape=note, style=filled, fillcolor="#fff8e1", label={html_lines(side_lab, 60)}];')
    lines.append("  { rank=sink; SIDE; }")
    lines.append("}")
    return "\n".join(lines)


def main():
    ac.OUT.mkdir(exist_ok=True)
    cpp_ast = Parser(Language(tree_sitter_cpp.language())).parse(ac.INO.read_bytes())
    rs_ast = Parser(Language(tree_sitter_rust.language())).parse(ac.RS.read_bytes())
    cpp_tree, rs_tree = [], []
    ac.cpp_block(cpp_ast.root_node, cpp_tree)
    ac.rs_block(rs_ast.root_node, rs_tree)
    render(rust_diagram(rs_tree, ac.RS.read_text()), ac.OUT / "state_rs.png")
    render(cpp_diagram(cpp_tree), ac.OUT / "state_ino.png")
    print("wrote out/state_rs.png, out/state_ino.png")


if __name__ == "__main__":
    main()
