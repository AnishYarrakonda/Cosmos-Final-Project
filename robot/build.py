"""Concatenate the robot sources into pasteable MakeCode programs.

MakeCode has no module system: whatever you paste into the Python view is the
whole program. So the project is written as small files for the sake of the
people reading it, and this script glues them into the three artifacts that
actually get flashed.

    python3 robot/build.py            # write robot/build/*.py
    python3 robot/build.py --check    # exit 1 if they are stale or non-compliant

Every output is checked against the MakeCode dialect before it is written. The
check is not decorative: `import`, f-strings, comprehensions, dicts and tuples
all parse fine in CPython and all fail on the micro:bit, so a file that passes
the simulator can still be unflashable. Better to find that here than in the
editor the night before.
"""

import ast
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "build")

#: Concatenation order matters: names must be defined before the module-level
#: code that uses them runs. rules.py first (it defines every constant), then
#: the protocol, then hardware, then driving, then the program itself.
PROGRAMS = {
    "cop": ["rules.py", "policy_table.py", "policy.py",
            "proto.py", "hal.py", "drive.py", "cop_main.py"],
    "robber": ["rules.py", "policy_table.py", "policy.py",
               "proto.py", "hal.py", "drive.py", "robber_main.py"],
    "base": ["rules.py", "proto.py", "hal.py", "base_main.py"],
    "patrol": ["patrol_main.py"],
    # The hardcoded backup demo. Deliberately carries NO rules.py: it has no
    # topology, no policy and nothing to decide, so the constants hal.py names
    # come from script.py's generated block instead (sim/gen_script.py emits
    # them from the same config keys sim/gen_rules.py reads).
    "scripted": ["script.py", "proto.py", "hal.py", "script_main.py"],
}

RADIO_HANDLER = '''

# ----------------------------------------------------------------------------
# Radio receive handler. Inserted immediately after hal.py: the inbox already
# exists there, and registration must happen before role_main's permanent loop.
# ----------------------------------------------------------------------------

def on_received_number(receivedNumber: number):
    global radio_inbox_n
    if radio_inbox_n < RADIO_INBOX_MAX:
        radio_inbox[radio_inbox_n] = receivedNumber
        radio_inbox_n = radio_inbox_n + 1

radio.on_received_number(on_received_number)
'''

HEADER = '''# ============================================================================
# %s.py -- GENERATED. Do not edit; edit the sources and re-run robot/build.py.
#
# Built from: %s
#
# Paste this entire file into the MakeCode Python view. Add both extensions BY
# URL first (searching for "Maqueen Plus V3" finds nothing -- DFRobot folded V3
# support into the library still called V2):
#     https://github.com/DFRobot/pxt-DFRobot_MaqueenPlus_v20
#     https://github.com/DFRobot/pxt-DFRobot_HuskyLens
# ============================================================================

'''


# --------------------------------------------------------------------------
# DIALECT GATE
# --------------------------------------------------------------------------

class DialectChecker(ast.NodeVisitor):
    """Flags every construct MakeCode's Python subset does not accept.

    Deliberately strict. A false positive costs a rewrite; a false negative
    costs an evening in the editor chasing an error message that points at the
    wrong line.
    """

    def __init__(self, path):
        self.path = path
        self.problems = []
        self._func_depth = 0

    def flag(self, node, what):
        self.problems.append((getattr(node, "lineno", 0), what))

    def visit_Import(self, node):
        self.flag(node, "import")

    def visit_ImportFrom(self, node):
        self.flag(node, "from-import")

    def visit_ClassDef(self, node):
        self.flag(node, "class definition")

    def visit_Dict(self, node):
        self.flag(node, "dict literal")
        self.generic_visit(node)

    def visit_Set(self, node):
        self.flag(node, "set literal")
        self.generic_visit(node)

    def visit_Tuple(self, node):
        # Tuple in a subscript is fine (never used here); a tuple VALUE is not.
        if isinstance(node.ctx, ast.Load):
            self.flag(node, "tuple literal")
        self.generic_visit(node)

    def visit_JoinedStr(self, node):
        self.flag(node, "f-string")

    def visit_ListComp(self, node):
        self.flag(node, "list comprehension")

    def visit_DictComp(self, node):
        self.flag(node, "dict comprehension")

    def visit_SetComp(self, node):
        self.flag(node, "set comprehension")

    def visit_GeneratorExp(self, node):
        self.flag(node, "generator expression")

    def visit_Lambda(self, node):
        self.flag(node, "lambda")

    def visit_Try(self, node):
        self.flag(node, "try/except")

    def visit_With(self, node):
        self.flag(node, "with statement")

    def visit_Assert(self, node):
        self.flag(node, "assert")

    def visit_Yield(self, node):
        self.flag(node, "yield")

    def visit_Starred(self, node):
        self.flag(node, "star-args")

    def visit_FunctionDef(self, node):
        a = node.args
        if a.defaults or a.kw_defaults:
            self.flag(node, "default argument in %s()" % node.name)
        if a.vararg or a.kwarg:
            self.flag(node, "*args/**kwargs in %s()" % node.name)
        # The editor demands an annotation on every parameter; without one the
        # converter types it `any`, and the first table indexed by an any is a
        # wall of "non-numeric indexer" errors. Found by pasting, 2026-07-27.
        for arg in a.args:
            if arg.annotation is None:
                self.flag(node, "unannotated parameter %r in %s()"
                          % (arg.arg, node.name))
        self._func_depth += 1
        self.generic_visit(node)
        self._func_depth -= 1

    def visit_Assign(self, node):
        # A MODULE-LEVEL `X = []` types as `any[]` in the editor and every read
        # of it errors ("implicitly has an 'any[]' type"). Seed it with one
        # element and append the rest in a while loop. Function-local empty
        # lists are fine -- TypeScript grows those -- and are left alone.
        if self._func_depth == 0:
            if isinstance(node.value, ast.List) and not node.value.elts:
                self.flag(node, "module-level empty list (seed it with one element)")
        self.generic_visit(node)

    def visit_Call(self, node):
        banned = ("enumerate", "zip", "map", "filter", "sorted", "sum",
                  "any", "all", "reversed", "isinstance", "float", "print")
        if isinstance(node.func, ast.Name) and node.func.id in banned:
            self.flag(node, "%s()" % node.func.id)
        if isinstance(node.func, ast.Name) and node.func.id == "range":
            if len(node.args) > 2:
                self.flag(node, "range() with a step")
        self.generic_visit(node)

    def visit_BinOp(self, node):
        # `[0.0] * 25` is valid CPython and NOT valid MakeCode: the editor
        # converts the repetition to a TODO node, the list types as
        # `{ TODO: any; }`, and every later index into it is a type error.
        # Found by pasting a build into the real editor, 2026-07-27. Build the
        # list with a while loop and append instead.
        if isinstance(node.op, ast.Mult):
            if isinstance(node.left, ast.List) or isinstance(node.right, ast.List):
                self.flag(node, "list repetition ([x] * n)")
        self.generic_visit(node)

    def visit_Return(self, node):
        # `return x != -1` types as BOOLEAN in the editor, and every caller in
        # this dialect tests flags with `== 1` -- boolean vs 1 is a type error
        # there even though CPython shrugs. Same paste, same day. Return 1 or 0
        # through an if instead.
        if isinstance(node.value, (ast.Compare, ast.BoolOp)):
            self.flag(node, "return of a bare comparison (return 1 or 0 instead)")
        self.generic_visit(node)


def check_dialect(path, source):
    tree = ast.parse(source, filename=path)
    c = DialectChecker(path)
    c.visit(tree)
    return c.problems


# --------------------------------------------------------------------------
# BUILD
# --------------------------------------------------------------------------

SHIM_BEGIN = "# === CPYTHON ANNOTATION SHIM"
SHIM_END = "# === END CPYTHON ANNOTATION SHIM ==="


def strip_shim(body):
    """Drop the CPython annotation shim from a built program.

    The type names in every annotation (`number`, `List`, `str`) are MakeCode's
    own: its converter resolves them structurally. CPython instead EVALUATES
    annotations when a def runs, so rules.py defines the names as values inside
    a marked block -- which must not reach the editor, where `float` and `list`
    do not exist and a variable named `number` would shadow the type."""
    if SHIM_BEGIN not in body:
        return body
    out = []
    dropping = False
    for line in body.split("\n"):
        if line.startswith(SHIM_BEGIN):
            dropping = True
            continue
        if line.startswith(SHIM_END):
            dropping = False
            continue
        if not dropping:
            out.append(line)
    return "\n".join(out)


def build_one(name, parts):
    chunks = [HEADER % (name, ", ".join(parts))]
    for part in parts:
        with open(os.path.join(HERE, part)) as fh:
            body = strip_shim(fh.read())
        chunks.append("\n# " + "-" * 74)
        chunks.append("# ---- %s" % part)
        chunks.append("# " + "-" * 74 + "\n")
        chunks.append(body)
        if part == "hal.py":
            chunks.append(RADIO_HANDLER)
    return "\n".join(chunks)


def main():
    check_only = "--check" in sys.argv
    if not os.path.isdir(OUT):
        os.makedirs(OUT)

    failures = []
    stale = []

    # Check the SOURCES individually first, so a violation is reported against
    # the file you would actually edit rather than a line number in the blob.
    for part in sorted(set(p for parts in PROGRAMS.values() for p in parts)):
        path = os.path.join(HERE, part)
        with open(path) as fh:
            src = fh.read()
        problems = check_dialect(path, src)
        status = "ok" if not problems else "%d VIOLATIONS" % len(problems)
        print("  %-16s %s" % (part, status))
        for lineno, what in problems[:6]:
            print("      %s:%d  %s" % (part, lineno, what))
            failures.append((part, lineno, what))

    print()
    for name in sorted(PROGRAMS):
        text = build_one(name, PROGRAMS[name])
        dest = os.path.join(OUT, name + ".py")
        existing = None
        if os.path.exists(dest):
            with open(dest) as fh:
                existing = fh.read()
        if existing == text:
            print("  build/%-12s up to date  (%d lines)" % (name + ".py", text.count("\n")))
            continue
        if check_only:
            print("  build/%-12s STALE" % (name + ".py"))
            stale.append(name)
            continue
        with open(dest, "w") as fh:
            fh.write(text)
        print("  build/%-12s written     (%d lines)" % (name + ".py", text.count("\n")))

    print()
    if failures:
        print("RESULT: FAIL -- %d dialect violations" % len(failures))
        return 1
    if stale:
        print("RESULT: FAIL -- %d stale artifacts; run python3 robot/build.py" % len(stale))
        return 1
    print("RESULT: PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
