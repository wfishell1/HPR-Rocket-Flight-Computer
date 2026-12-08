#!/usr/bin/env python3
"""Structural comparison of Main Code/Event_Logic.ino and rust/flight/src/event_logic.rs.

Parses both files with tree-sitter, condenses each AST into a control-flow tree
(functions, if/else, match/switch, loops, statements), and writes:

  out/event_logic_ino.png / .txt   condensed tree of the C++ file
  out/event_logic_rs.png  / .txt   condensed tree of the Rust file
  out/event_guards.md              per-RadioEvent guard conditions, C++ vs Rust

Usage:  python ast_compare.py [--full-ast]
  --full-ast   also render the raw (uncondensed) tree-sitter ASTs (very large)

Requires: pip install tree-sitter tree-sitter-cpp tree-sitter-rust ; graphviz `dot`.
"""
import re
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path

import tree_sitter_cpp
import tree_sitter_rust
from tree_sitter import Language, Parser

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
INO = REPO / "Main Code" / "Event_Logic.ino"
RS = REPO / "rust" / "flight" / "src" / "event_logic.rs"
OUT = HERE / "out"

MAX_LABEL = 100000  # keep full text; wrapping happens at render time
WRAP = 64


@dataclass
class N:
    kind: str           # func | if | elif | else | loop | match | arm | stmt | event | fire | ret
    label: str
    line: int
    children: list = field(default_factory=list)


def squash(text: str) -> str:
    text = re.sub(r"//[^\n]*", "", text)
    return re.sub(r"\s+", " ", text).strip()


def short(text: str, n: int = MAX_LABEL) -> str:
    text = squash(text)
    return text if len(text) <= n else text[: n - 1] + "…"


def src(node) -> str:
    return node.text.decode()


# ---------------------------------------------------------------- C++ condenser
def cpp_stmt_kind(text: str) -> str:
    if "radio.event" in text and "=" in text:
        return "event"
    if text.startswith("firePyros"):
        return "fire"
    if text.startswith("return"):
        return "ret"
    return "stmt"


def cpp_block(node, out: list):
    for ch in node.named_children:
        cpp_node(ch, out)


def cpp_if(node, out: list, kind="if"):
    cond = node.child_by_field_name("condition")
    n = N(kind, short(src(cond).strip("()")), node.start_point[0] + 1)
    out.append(n)
    cons = node.child_by_field_name("consequence")
    if cons.type == "compound_statement":
        cpp_block(cons, n.children)
    else:
        cpp_node(cons, n.children)
    alt = node.child_by_field_name("alternative")
    if alt is not None:
        inner = [c for c in alt.named_children][0]
        if inner.type == "if_statement":
            cpp_if(inner, out, "elif")
        else:
            e = N("else", "else", alt.start_point[0] + 1)
            out.append(e)
            if inner.type == "compound_statement":
                cpp_block(inner, e.children)
            else:
                cpp_node(inner, e.children)


def cpp_node(node, out: list):
    t = node.type
    if t == "comment":
        return
    if t == "function_definition":
        name = src(node.child_by_field_name("declarator"))
        f = N("func", name, node.start_point[0] + 1)
        out.append(f)
        cpp_block(node.child_by_field_name("body"), f.children)
    elif t == "if_statement":
        cpp_if(node, out)
    elif t in ("for_statement", "while_statement"):
        body = node.child_by_field_name("body")
        hdr = src(node)[: body.start_byte - node.start_byte]
        lp = N("loop", short(hdr), node.start_point[0] + 1)
        out.append(lp)
        if body.type == "compound_statement":
            cpp_block(body, lp.children)
        else:
            cpp_node(body, lp.children)
    elif t == "switch_statement":
        m = N("match", "switch " + short(src(node.child_by_field_name("condition"))), node.start_point[0] + 1)
        out.append(m)
        cpp_block(node.child_by_field_name("body"), m.children)
    elif t == "case_statement":
        a = N("arm", short(src(node).split(":")[0]), node.start_point[0] + 1)
        out.append(a)
        for ch in node.named_children[1:]:
            cpp_node(ch, a.children)
    elif t == "compound_statement":
        cpp_block(node, out)
    else:
        text = squash(src(node))
        out.append(N(cpp_stmt_kind(text), short(text), node.start_point[0] + 1))


# --------------------------------------------------------------- Rust condenser
def rs_stmt_kind(text: str) -> str:
    if "fire_pyros(" in text:
        return "fire"
    if "RadioEvent::" in text and ("return" in text or text.startswith("Some(") or "=>" in text):
        return "event"
    if text.startswith("return") or text in ("None", "sync", "out"):
        return "ret"
    return "stmt"


def rs_block(node, out: list):
    for ch in node.named_children:
        rs_node(ch, out)


def rs_if(node, out: list, kind="if"):
    cond = node.child_by_field_name("condition")
    n = N(kind, short(src(cond)), node.start_point[0] + 1)
    out.append(n)
    rs_block(node.child_by_field_name("consequence"), n.children)
    alt = node.child_by_field_name("alternative")
    if alt is not None:
        inner = alt.named_children[0]
        if inner.type == "if_expression":
            rs_if(inner, out, "elif")
        else:
            e = N("else", "else", alt.start_point[0] + 1)
            out.append(e)
            rs_block(inner, e.children)


def rs_expr_holder(node):
    """Return the control expression inside a statement/let, if any."""
    if node.type in ("if_expression", "match_expression", "for_expression", "while_expression"):
        return node
    if node.type == "expression_statement" and node.named_children:
        return rs_expr_holder(node.named_children[0])
    return None


def rs_node(node, out: list):
    t = node.type
    if t in ("line_comment", "block_comment", "attribute_item", "use_declaration"):
        return
    if t == "mod_item":                     # skip #[cfg(test)] mod tests
        return
    if t in ("struct_item", "enum_item"):
        name = src(node.child_by_field_name("name"))
        out.append(N("stmt", f"{t.split('_')[0]} {name}", node.start_point[0] + 1))
        return
    if t == "impl_item":
        f = N("func", "impl " + src(node.child_by_field_name("type")), node.start_point[0] + 1)
        out.append(f)
        rs_block(node.child_by_field_name("body"), f.children)
        return
    if t == "function_item":
        f = N("func", "fn " + src(node.child_by_field_name("name")), node.start_point[0] + 1)
        out.append(f)
        rs_block(node.child_by_field_name("body"), f.children)
        return
    ctl = rs_expr_holder(node)
    if ctl is not None:
        if ctl.type == "if_expression":
            rs_if(ctl, out)
        elif ctl.type == "match_expression":
            m = N("match", "match " + short(src(ctl.child_by_field_name("value"))), ctl.start_point[0] + 1)
            out.append(m)
            for arm in ctl.child_by_field_name("body").named_children:
                if arm.type != "match_arm":
                    continue
                a = N("arm", short(src(arm.child_by_field_name("pattern"))), arm.start_point[0] + 1)
                m.children.append(a)
                val = arm.child_by_field_name("value")
                if val.type == "block":
                    rs_block(val, a.children)
                else:
                    rs_node(val, a.children)
        else:
            body = ctl.child_by_field_name("body")
            hdr = src(ctl)[: body.start_byte - ctl.start_byte]
            lp = N("loop", short(hdr), ctl.start_point[0] + 1)
            out.append(lp)
            rs_block(body, lp.children)
        return
    # `let x = match ... { }` -> show the let then expand the match
    if t == "let_declaration":
        val = node.child_by_field_name("value")
        if val is not None and val.type == "match_expression":
            pat = src(node.child_by_field_name("pattern"))
            holder = N("stmt", f"let {pat} =", node.start_point[0] + 1)
            out.append(holder)
            rs_node(val, holder.children)
            return
    text = squash(src(node))
    out.append(N(rs_stmt_kind(text), short(text), node.start_point[0] + 1))


# ------------------------------------------------------------------- outputs
def outline(nodes, depth=0, lines=None):
    lines = [] if lines is None else lines
    for n in nodes:
        tag = {"func": "FN", "if": "IF", "elif": "ELIF", "else": "ELSE", "loop": "LOOP",
               "match": "MATCH", "arm": "ARM", "event": "EVT", "fire": "FIRE", "ret": "RET"}.get(n.kind, "")
        lines.append(f"{n.line:4d} {'  ' * depth}{tag + ' ' if tag else ''}{n.label}")
        outline(n.children, depth + 1, lines)
    return lines


STYLE = {
    "func":  'shape=box, style="filled,bold", fillcolor="#cfe2ff"',
    "if":    'shape=box, style="filled,rounded", fillcolor="#fff3cd"',
    "elif":  'shape=box, style="filled,rounded", fillcolor="#fff3cd"',
    "else":  'shape=box, style="filled,rounded", fillcolor="#e9ecef"',
    "loop":  'shape=box, style="filled,rounded", fillcolor="#e2d9f3"',
    "match": 'shape=box, style="filled,rounded", fillcolor="#e2d9f3"',
    "arm":   'shape=box, style="filled", fillcolor="#f3eefb"',
    "event": 'shape=box, style="filled", fillcolor="#d1e7dd"',
    "fire":  'shape=box, style="filled,bold", fillcolor="#f8d7da"',
    "ret":   'shape=box, style="filled", fillcolor="#f8f9fa"',
    "stmt":  'shape=box, style="filled", fillcolor="white"',
}
PREFIX = {"if": "if ", "elif": "else if ", "loop": "", "match": "", "arm": "⇒ ", "func": ""}


def dot_escape(s: str) -> str:
    return s.replace("\\", "\\\\").replace('"', '\\"')


def wrap(s: str, width: int = WRAP) -> str:
    """Wrap on spaces, return a dot label with left-justified lines."""
    import textwrap
    lines = textwrap.wrap(s, width, subsequent_indent="    ", break_long_words=True) or [""]
    return "".join(dot_escape(l) + "\\l" for l in lines)


def to_dot(nodes, title: str) -> str:
    lines = [
        "digraph G {",
        '  graph [rankdir=LR, fontname="Helvetica", fontsize=20, labelloc=t, nodesep=0.08, ranksep=0.35,'
        f' label="{dot_escape(title)}"];',
        '  node [fontname="Menlo", fontsize=10, height=0.2, margin="0.06,0.02"];',
        '  edge [arrowsize=0.5, color="#888888"];',
    ]
    counter = [0]

    def walk(ns, parent):
        prev_sibling_if = None
        for n in ns:
            counter[0] += 1
            nid = f"n{counter[0]}"
            label = f"L{n.line}: {PREFIX.get(n.kind, '')}{n.label}"
            lines.append(f'  {nid} [label="{wrap(label)}", {STYLE[n.kind]}];')
            if n.kind in ("elif", "else") and prev_sibling_if is not None:
                lines.append(f'  {prev_sibling_if} -> {nid} [style=dashed, color="#c08000", constraint=false];')
            if parent:
                lines.append(f"  {parent} -> {nid};")
            prev_sibling_if = nid if n.kind in ("if", "elif") else None
            walk(n.children, nid)

    walk(nodes, None)
    lines.append("}")
    return "\n".join(lines)


def render(dot_text: str, png: Path):
    dot_path = png.with_suffix(".dot")
    dot_path.write_text(dot_text)
    subprocess.run(["dot", "-Tpng", "-Gdpi=110", str(dot_path), "-o", str(png)], check=True)


def full_ast_dot(tree, title: str) -> str:
    lines = ["digraph G {", f'  graph [label="{dot_escape(title)}", labelloc=t];',
             '  node [shape=box, fontname="Menlo", fontsize=9];']
    counter = [0]

    def walk(node, parent):
        counter[0] += 1
        nid = f"a{counter[0]}"
        lbl = node.type if node.child_count else f"{node.type}: {short(src(node), 30)}"
        lines.append(f'  {nid} [label="{dot_escape(lbl)}"];')
        if parent:
            lines.append(f"  {parent} -> {nid};")
        for ch in node.named_children:
            walk(ch, nid)

    walk(tree.root_node, None)
    lines.append("}")
    return "\n".join(lines)


# ------------------------------------------------------- event guard extraction
def camel_to_snake(s: str) -> str:
    return re.sub(r"(?<=[a-z0-9])([A-Z])", r"_\1", s).lower()


def norm_event(name: str) -> str:
    return name.replace("_", "").lower()


def norm_cond(c: str) -> str:
    c = squash(c)
    for pat in (r"self\.sensor_history\[0\]\.", r"self\.settings\.", r"self\.", r"settings\.",
                r"events\.", r"fltTime\."):
        c = re.sub(pat, "", c)
    c = re.sub(r"[A-Za-z_][A-Za-z0-9_]*", lambda m: camel_to_snake(m.group(0)) if m.group(0)[0].islower() else m.group(0), c)
    c = re.sub(r"_(us|m|mps|counts)\b", "", c)
    return c


def exits(children) -> bool:
    """True if this statement list always leaves the enclosing scope (return/continue/break)."""
    for chain in group_chains(children):
        head = chain[0]
        if head.kind in ("stmt", "ret", "event", "fire") and re.match(r"(return|continue|break)\b", head.label):
            return True
        if head.kind == "if" and chain[-1].kind == "else" and all(exits(b.children) for b in chain):
            return True
    return False


def group_chains(nodes):
    """Group if/elif/else siblings into one chain; every other node is its own group."""
    groups = []
    for n in nodes:
        if n.kind in ("elif", "else") and groups and groups[-1][0].kind == "if":
            groups[-1].append(n)
        else:
            groups.append([n])
    return groups


def branch_conds(chain):
    """[(branch_node, [conditions that select it])] for an if/elif/else chain."""
    out, negated = [], []
    for b in chain:
        if b.kind == "else":
            out.append((b, [f"!({x})" for x in negated]))
        else:
            out.append((b, [f"!({x})" for x in negated] + [b.label]))
            negated.append(b.label)
    if chain[-1].kind != "else":            # implicit empty else
        out.append((None, [f"!({x})" for x in negated]))
    return out


def fallthrough(children):
    """Conditions that must hold to get past this statement list (guard clauses)."""
    conds = []
    for chain in group_chains(children):
        if chain[0].kind != "if":
            continue
        live = [(b, c) for b, c in branch_conds(chain) if b is None or not exits(b.children)]
        if len(live) == 1:                  # only one way through -> it is a guard
            b, c = live[0]
            conds += c + (fallthrough(b.children) if b is not None else [])
    return conds


def sites(nodes, pattern: str, path=None, func="", found=None):
    """Every statement whose text matches `pattern`, with the raw chain of enclosing
    conditions (outermost first, guard clauses included): [(match, func, line, path)]."""
    path = list(path or [])
    found = [] if found is None else found
    for chain in group_chains(nodes):
        head = chain[0]
        if head.kind == "func":
            sites(head.children, pattern, [], head.label, found)
            continue
        if head.kind == "if":
            for b, c in branch_conds(chain):
                if b is not None:
                    sites(b.children, pattern, path + c, func, found)
            # guard clause: later siblings only run if a non-exiting branch was taken
            live = [(b, c) for b, c in branch_conds(chain) if b is None or not exits(b.children)]
            if len(live) == 1:
                b, c = live[0]
                # new list: earlier sites keep their own path (no aliasing)
                path = path + c + (fallthrough(b.children) if b is not None else [])
            continue
        if head.kind == "arm":
            here = path + [f"match ⇒ {head.label}"]
        elif head.kind in ("loop", "match"):
            here = path + [head.label]
        else:
            here = list(path)
        for m in re.finditer(pattern, head.label):
            found.append((m, func, head.line, here))
        sites(head.children, pattern, here, func, found)
    return found


EVENT_RE = r"(?:radio\.event\s*=\s*|RadioEvent::)([A-Za-z0-9_]+)"


def guards(nodes, lang: str):
    found = {}
    for m, func, line, path in sites(nodes, EVENT_RE):
        found.setdefault(norm_event(m.group(1)), []).append(
            (m.group(1), func, line, [norm_cond(x) for x in path]))
    return found


def guard_report(cpp_tree, rs_tree) -> str:
    g_cpp = guards(cpp_tree, "cpp")
    g_rs = guards(rs_tree, "rs")
    keys = sorted(set(g_cpp) | set(g_rs))
    out = ["# RadioEvent guard comparison",
           "",
           "Generated by `rust/ast_compare/ast_compare.py`. For every RadioEvent, the chain of",
           "enclosing conditions (outermost first) at each place it is set (C++) or returned (Rust).",
           "Identifiers are normalised: camelCase→snake_case, `self.`/`settings.`/`events.`/`fltTime.`",
           "and unit suffixes stripped. `!(…)` = an earlier sibling branch was not taken.",
           "Rust guards include guard clauses (`else { return None }`) but are local to one",
           "function: cross-function gating (e.g. `trigger()` → `fire_decision()`, call order in",
           "`check_events`) is not followed. Rust `let x = match` arms list the event the arm *maps to*.",
           "",
           "| Event | C++ sites | Rust sites |",
           "|---|---|---|"]
    for k in keys:
        name = (g_cpp.get(k) or g_rs.get(k))[0][0]
        out.append(f"| {name} | {len(g_cpp.get(k, []))} | {len(g_rs.get(k, []))} |")
    out.append("")
    for k in keys:
        name = (g_cpp.get(k) or g_rs.get(k))[0][0]
        out.append(f"## {name}")
        for lang, g in (("C++", g_cpp), ("Rust", g_rs)):
            sites = g.get(k, [])
            if not sites:
                out.append(f"**{lang}:** _not present_")
                out.append("")
                continue
            for ev, func, line, chain in sites:
                out.append(f"**{lang}** `{func}` line {line}:")
                out.append("```")
                for i, c in enumerate(chain):
                    out.append("  " * i + c)
                if not chain:
                    out.append("(unconditional)")
                out.append("```")
        out.append("")
    return "\n".join(out)


def main():
    OUT.mkdir(exist_ok=True)
    cpp_parser = Parser(Language(tree_sitter_cpp.language()))
    rs_parser = Parser(Language(tree_sitter_rust.language()))
    cpp_ast = cpp_parser.parse(INO.read_bytes())
    rs_ast = rs_parser.parse(RS.read_bytes())
    for name, t in (("ino", cpp_ast), ("rs", rs_ast)):
        if t.root_node.has_error:
            print(f"warning: parse errors in {name}", file=sys.stderr)

    cpp_tree, rs_tree = [], []
    cpp_block(cpp_ast.root_node, cpp_tree)
    rs_block(rs_ast.root_node, rs_tree)

    (OUT / "event_logic_ino.txt").write_text("\n".join(outline(cpp_tree)) + "\n")
    (OUT / "event_logic_rs.txt").write_text("\n".join(outline(rs_tree)) + "\n")
    render(to_dot(cpp_tree, "Main Code/Event_Logic.ino — condensed AST"), OUT / "event_logic_ino.png")
    render(to_dot(rs_tree, "rust/flight/src/event_logic.rs — condensed AST (tests excluded)"),
           OUT / "event_logic_rs.png")
    (OUT / "event_guards.md").write_text(guard_report(cpp_tree, rs_tree))

    if "--full-ast" in sys.argv:
        render(full_ast_dot(cpp_ast, "Event_Logic.ino full AST"), OUT / "event_logic_ino_full_ast.png")
        render(full_ast_dot(rs_ast, "event_logic.rs full AST"), OUT / "event_logic_rs_full_ast.png")

    for p in sorted(OUT.iterdir()):
        print(p.relative_to(REPO))


if __name__ == "__main__":
    main()
