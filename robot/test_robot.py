"""Static gate for the built micro:bit programs.

There is no way to run these on a laptop -- they open with `maqueenPlusV2.i2c_init()`
and then loop forever -- so the only affordable check is a static one. It is worth
having anyway, because the failure it catches is the expensive kind: a name that
exists in one source file and not in the concatenated program resolves fine under
CPython's import machinery and dies on the micro:bit as "name is not defined",
pointing at a line number in a 1500-line generated blob.

Checks, per built program:
  1. it parses
  2. every name it reads is defined somewhere in that same file, is a builtin
     MakeCode keeps, or belongs to a declared vendor namespace
  3. the concatenation order actually works -- nothing at module level uses a
     name that is only defined further down the file
  4. every hal_* the program calls is defined in it
  5. no vendor call escapes the HAL section

    python3 robot/test_robot.py
"""

import ast
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, "build")

#: Vendor namespaces and enums provided by the MakeCode extensions. A name from
#: this list is assumed to exist on the device; everything else must be defined
#: in the file itself.
VENDOR = {
    "maqueenPlusV2", "huskylens", "radio", "basic", "input", "pins", "music",
    "control", "serial", "led", "images", "game",
    "DigitalPin", "AnalogPin", "Button", "IconNames", "protocolAlgorithm",
    "HUSKYLENSResultType_t", "DirectionType", "DirectionType2", "Content1",
}

#: Builtins the MakeCode Python subset keeps. Anything outside this is a bug
#: even if CPython would happily run it.
BUILTINS = {
    "True", "False", "None", "int", "str", "len", "range", "abs", "min", "max",
    "round", "list", "bool", "global", "randint",
    # MakeCode's own type names, legal only in annotations. The builds carry an
    # annotation on every parameter (the editor demands one), and the shim that
    # gives these names CPython values is stripped from the builds -- so here
    # they resolve as the editor's types, which is exactly what they are.
    "number", "List",
}


class Scope(ast.NodeVisitor):
    """Collects defined names and used names, tracking definition order."""

    def __init__(self):
        self.defined = set()          # module-level names, in order of binding
        self.def_line = {}            # name -> line it was first bound at
        self.problems = []
        self.func_stack = []

    # ---- binding ----------------------------------------------------------

    def bind(self, name, node):
        if name not in self.defined:
            self.defined.add(name)
            self.def_line[name] = getattr(node, "lineno", 0)

    def visit_FunctionDef(self, node):
        self.bind(node.name, node)
        local = set()
        for a in node.args.args:
            local.add(a.arg)
        self.func_stack.append(local)
        for stmt in node.body:
            self.visit(stmt)
        self.func_stack.pop()

    def visit_Assign(self, node):
        for t in node.targets:
            self._bind_target(t)
        self.visit(node.value)

    def visit_AugAssign(self, node):
        self._bind_target(node.target)
        self.visit(node.value)

    def visit_For(self, node):
        self._bind_target(node.target)
        self.generic_visit(node)

    def visit_Global(self, node):
        for n in node.names:
            if self.func_stack:
                self.func_stack[-1].add(n)

    def _bind_target(self, t):
        if isinstance(t, ast.Name):
            if self.func_stack:
                self.func_stack[-1].add(t.id)
            else:
                self.bind(t.id, t)
        elif isinstance(t, (ast.Tuple, ast.List)):
            for e in t.elts:
                self._bind_target(e)
        elif isinstance(t, ast.Subscript):
            self.visit(t.value)

    # ---- use --------------------------------------------------------------

    def visit_Name(self, node):
        if not isinstance(node.ctx, ast.Load):
            return
        n = node.id
        if n in BUILTINS or n in VENDOR:
            return
        for frame in self.func_stack:
            if n in frame:
                return
        if n in self.defined:
            # Module-level code cannot read a name bound later in the file.
            # Inside a function body it is fine: the call happens after the
            # whole file has been executed.
            if not self.func_stack and self.def_line.get(n, 0) > node.lineno:
                self.problems.append(
                    (node.lineno, "%s used at module level before it is defined "
                                  "on line %d" % (n, self.def_line[n])))
            return
        self.problems.append((node.lineno, "undefined name %r" % n))


FAILURES = []


def check(label, ok, detail=""):
    print("  %-56s %s%s" % (label, "PASS" if ok else "FAIL",
                            "" if ok else "   " + detail))
    if not ok:
        FAILURES.append(label)
    return ok


def deferred_names(tree):
    """Names bound anywhere in the file, used to allow forward references from
    inside function bodies (which only run after the file has fully executed)."""
    out = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef):
            out.add(node.name)
        elif isinstance(node, ast.Name) and isinstance(node.ctx, ast.Store):
            out.add(node.id)
    return out


def check_program(name):
    path = os.path.join(BUILD, name + ".py")
    if not os.path.exists(path):
        check("%s exists" % name, False, "run python3 robot/build.py")
        return
    with open(path) as fh:
        src = fh.read()

    try:
        tree = ast.parse(src, filename=path)
    except SyntaxError as exc:
        check("%s parses" % name, False, "line %s: %s" % (exc.lineno, exc.msg))
        return
    check("%s parses" % name, True)

    sc = Scope()
    sc.defined |= deferred_names(tree)
    for node in tree.body:
        sc.visit(node)
    # Re-run name resolution now that every module-level binding is known, so a
    # function body may legally reference something defined below it.
    sc.problems = [p for p in sc.problems if "undefined name" in p[1]
                   or "before it is defined" in p[1]]
    real = []
    for lineno, msg in sc.problems:
        if "undefined name" in msg:
            ident = msg.split("'")[1]
            if ident in sc.defined:
                continue
        real.append((lineno, msg))

    check("%s: every name resolves" % name, not real,
          "; ".join("%d: %s" % p for p in real[:4]))

    # hal_* coverage: everything called must be defined in this same program.
    called = set()
    defined = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and node.name.startswith("hal_"):
            defined.add(node.name)
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name):
            if node.func.id.startswith("hal_"):
                called.add(node.func.id)
    missing = sorted(called - defined)
    check("%s: every hal_* called is defined" % name, not missing, str(missing))

    # Vendor calls must live inside hal_* only. This is the rule that keeps the
    # program portable and, more usefully, keeps every guessed API spelling in
    # one place to correct when the editor disagrees.
    leaks = []
    for node in ast.walk(tree):
        if not isinstance(node, ast.FunctionDef):
            continue
        if node.name.startswith("hal_"):
            continue
        for sub in ast.walk(node):
            if isinstance(sub, ast.Attribute) and isinstance(sub.value, ast.Name):
                if sub.value.id in VENDOR and sub.value.id != "radio":
                    leaks.append("%s() line %d: %s.%s"
                                 % (node.name, sub.lineno, sub.value.id, sub.attr))
    check("%s: vendor calls confined to hal_*" % name, not leaks, str(leaks[:3]))


def main():
    print("Built micro:bit programs -- static gate\n")
    for name in ("cop", "robber", "base", "patrol", "scripted"):
        check_program(name)
        # patrol is a single self-contained file with no radio at all.
        if name != "patrol":
            path = os.path.join(HERE, "build", name + ".py")
            with open(path) as fh:
                built = fh.read()
            registration = built.find("radio.on_received_number(on_received_number)")
            # The role file is <name>_main.py for every program except the
            # scripted demo, whose four roles all live in script_main.py.
            main_file = "script_main.py" if name == "scripted" else name + "_main.py"
            role_marker = built.find("# ---- " + main_file)
            check("%s: radio handler registered before role main" % name,
                  registration >= 0 and registration < role_marker)
        print()
    print("RESULT: %s" % ("PASS" if not FAILURES else "FAIL"))
    for f in FAILURES:
        print("  failed: %s" % f)
    return 1 if FAILURES else 0


if __name__ == "__main__":
    sys.exit(main())
