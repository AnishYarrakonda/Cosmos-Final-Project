"""Turn a scripted-demo frame trace into one self-contained, scrubbable web page.

    python3 -m sim.script_player                      -> plots/script_player.html
    python3 sim/script_player.py --trace path.json
    python3 -m sim.script_player --out /tmp/page.html

WHAT THIS IS
------------
`sim/script_sim.py` plays robot/script.py's hardcoded 71 s choreography and writes
ONE file, `plots/script_run.json`, described by `docs/script_trace_schema.md`. This
reads that file and nothing else, and inlines it into `sim/script_player_template.html`.

It contains NO policy, NO physics and NO geometry of its own. Every road, node, sign
and robot pose on the page came out of the trace. If the page and the robot disagree
about where a road is, the trace is wrong -- there is nowhere else for the drawing to
have come from. That is the entire reason the schema is a contract.

THE ONE NUMBER THAT IS NOT IN THE TRACE
---------------------------------------
The robot's own footprint, because the schema does not carry it and a robot drawn at
an invented size is a robot whose clearances are a lie. It is read from
`config/mat_config.json` -> `scripted_demo.robot` (LEN/WID, cm, MEASURED 2026-07-30),
which is the same section gen_script.py builds the timeline from. Colours come from
`render` for consistency with the other player; colours are presentation, not
measurements, and the template has its own fallbacks.

RUNNABLE BEFORE THE SIM EXISTS
------------------------------
If `--trace` is absent the exporter falls back to `plots/script_run.sample.json` -- the
4-frame synthetic instance of the same contract -- says so loudly on stdout, and the
page carries a banner saying so too. A page built from the sample must never be
mistaken for a page built from a run.

SELF-CONTAINED
--------------
No CDN, no external stylesheet, font, image or fetch. The JSON is inlined at two
comment tokens the template carries, which keeps the template valid, runnable
JavaScript on its own, and keeps the trace in the page byte-for-byte as the contract
describes it. The page opens from file:// with the network off.
"""

import argparse
import json
import os
import sys

if __package__ in (None, ""):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PLOT_DIR = os.path.join(ROOT, "plots")
CONFIG_PATH = os.path.join(ROOT, "config", "mat_config.json")
TEMPLATE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        "script_player_template.html")

DEFAULT_TRACE = os.path.join(PLOT_DIR, "script_run.json")
SAMPLE_TRACE = os.path.join(PLOT_DIR, "script_run.sample.json")
DEFAULT_OUT = os.path.join(PLOT_DIR, "script_player.html")

#: The two tokens the template hands over to this file. Comments rather than bare
#: names so the template stays valid JavaScript that can be opened on its own.
TRACE_TOKEN = "/*__SCRIPT_TRACE__*/null"
META_TOKEN = "/*__SCRIPT_META__*/null"

KIND_NAMES = ["HOLD", "FOLLOW", "PIVOT", "CREEP", "DONE"]
KIND_PIVOT = 2


# --------------------------------------------------------------------------------------
# LOADING
# --------------------------------------------------------------------------------------

def resolve_trace(path):
    """(path, is_sample). Falls back to the synthetic sample, loudly."""
    if os.path.exists(path):
        return path, False
    print("  NOTICE: %s does not exist yet." % _rel(path))
    if not os.path.exists(SAMPLE_TRACE):
        print("  ERROR: and neither does the fallback %s" % _rel(SAMPLE_TRACE))
        return None, False
    print("  NOTICE: falling back to %s -- 4 SYNTHETIC frames, obviously fake"
          % _rel(SAMPLE_TRACE))
    print("  NOTICE: numbers. The page will say so. Nothing built from it is a")
    print("  NOTICE: measurement or a rehearsal of anything.")
    return SAMPLE_TRACE, True


def _rel(path):
    try:
        return os.path.relpath(path, ROOT)
    except ValueError:
        return path


def load_config():
    """The robot footprint and the mat palette. Nothing else is read from config.

    Read straight out of the JSON rather than through sim/config.py, the same way
    sim/gen_script.py does: sim/config.py models the ADAPTIVE mat in inches, and this
    page draws the scripted mat in cm. Two mats, two unit systems, one loader each.
    """
    with open(CONFIG_PATH) as fh:
        cfg = json.load(fh)
    rb = cfg["scripted_demo"]["robot"]
    rn = cfg.get("render", {})
    return {
        "robot": {
            "len_cm": float(rb["LEN"]),
            "wid_cm": float(rb["WID"]),
            # Drawn as the body, but the bracket is what actually hits things, so the
            # page says both rather than quietly picking the flattering one.
            "len_with_bracket_cm": float(rb.get("LEN_WITH_BRACKET", rb["LEN"])),
            "source": "config/mat_config.json -> scripted_demo.robot (MEASURED)",
        },
        "colours": {
            "field": rn.get("FIELD_COLOR"),
            "line": rn.get("LINE_COLOR"),
            "gold": rn.get("BUILDING_COLOR"),
            "cop": rn.get("COP_COLOR"),
            "robber": rn.get("ROBBER_COLOR"),
            "corpse": rn.get("CORPSE_COLOR"),
            "stop": rn.get("STOP_SIGN_COLOR"),
        },
    }


# --------------------------------------------------------------------------------------
# CONTRACT CHECK
# --------------------------------------------------------------------------------------

def check(tr):
    """(fatal, warn) against docs/script_trace_schema.md.

    Fatal is reserved for what makes the DRAWING wrong or impossible -- a missing mat,
    an agent list that does not line up with the roles, a clock that was accumulated
    instead of computed. Everything else is a warning, because a player that refuses
    to open is no use for finding out why a trace is odd.
    """
    fatal = []
    warn = []

    for key in ("meta", "mat", "roles", "steps", "frames"):
        if key not in tr:
            fatal.append("missing top-level key %r" % key)
    if fatal:
        return fatal, warn

    meta, mat = tr["meta"], tr["mat"]
    for key in ("total_ms", "dt_ms", "n_frames", "provisional"):
        if key not in meta:
            warn.append("meta is missing %r" % key)
    for key in ("outer", "cross_h", "cross_v", "nodes", "bank", "signs"):
        if key not in mat:
            fatal.append("mat is missing %r -- nothing to draw" % key)
    if fatal:
        return fatal, warn

    for name in ("C", "N", "S", "E", "W"):
        if name not in mat["nodes"]:
            warn.append("mat.nodes has no %r" % name)
    for key in ("x", "y", "w", "h"):
        if key not in mat["bank"]:
            fatal.append("mat.bank has no %r" % key)

    roles = tr["roles"]
    if not isinstance(roles, list) or not roles:
        fatal.append("roles must be a non-empty list")
        return fatal, warn
    if len(roles) != 4:
        warn.append("roles has %d entries; the contract says 4" % len(roles))

    # 4 signs, none at the hub. The repo's SIGN_APPROACHES puts two at the hub and the
    # adaptive renderer draws them there; that clutter is what this page replaces, so
    # a trace that reintroduces it gets said out loud rather than drawn quietly.
    signs = mat["signs"]
    if len(signs) != 4:
        warn.append("mat.signs has %d entries; the contract says EXACTLY 4" % len(signs))
    reds = len([s for s in signs if s.get("colour") == "red"])
    greens = len([s for s in signs if s.get("colour") == "green"])
    if reds != 2 or greens != 2:
        warn.append("mat.signs is %d red / %d green; the contract says 2 and 2"
                    % (reds, greens))
    for s in signs:
        if "facing_deg" not in s:
            warn.append("a sign has no facing_deg -- it will be drawn facing east")
        hub = mat["nodes"].get("C", [0.0, 0.0])
        if abs(s.get("x", 0) - hub[0]) < 1e-6 and abs(s.get("y", 0) - hub[1]) < 1e-6:
            warn.append("a sign sits ON the hub; the contract puts all four at outer corners")

    frames = tr["frames"]
    if not frames:
        fatal.append("frames is empty")
        return fatal, warn
    dt = meta.get("dt_ms", 0)
    for i, f in enumerate(frames):
        if "t_ms" not in f or "agents" not in f:
            fatal.append("frame %d has no t_ms/agents" % i)
            break
        if len(f["agents"]) != len(roles):
            fatal.append("frame %d has %d agents, roles has %d"
                         % (i, len(f["agents"]), len(roles)))
            break
        # t_ms is COMPUTED, never accumulated -- the schema calls this non-negotiable and
        # every timing claim on the page rests on it. An off-by-a-tick clock here means
        # the page's seconds are not the robot's seconds.
        if dt and f["t_ms"] != i * dt:
            fatal.append("frame %d has t_ms=%s; frame_index * dt_ms is %d. The clock was "
                         "accumulated, not computed." % (i, f["t_ms"], i * dt))
            break
    if fatal:
        return fatal, warn

    if meta.get("n_frames") not in (None, len(frames)):
        warn.append("meta.n_frames is %s but there are %d frames"
                    % (meta.get("n_frames"), len(frames)))

    have = set()
    for s in tr["steps"]:
        have.add((s.get("role"), s.get("index")))
    missing = 0
    for f in frames:
        for r, a in enumerate(f["agents"]):
            i = a.get("step", -1)
            if i is not None and i >= 0 and (r, i) not in have:
                missing += 1
    if missing:
        warn.append("%d frame/agent step references have no entry in steps[]; those "
                    "readouts will show a dash" % missing)
    return fatal, warn


# --------------------------------------------------------------------------------------
# SUMMARY -- everything here is DERIVED FROM THE TRACE, and labelled as such
# --------------------------------------------------------------------------------------

def summarise(tr):
    """Headline numbers the page shows. All of them are sums over the trace's own
    tables -- nothing is looked up, assumed, or carried over from a measurement."""
    frames = tr["frames"]
    steps = tr["steps"]
    roles = tr["roles"]

    per_role = []
    for r in range(len(roles)):
        mine = [s for s in steps if s.get("role") == r]
        pivot_ms = sum(s.get("ms", 0) for s in mine if s.get("kind") == KIND_PIVOT)
        still_ms = sum(s.get("ms", 0) for s in mine
                       if s.get("kind") in (0, KIND_PIVOT, 4))
        per_role.append({
            "role": roles[r],
            "steps": len(mine),
            "pivots": len([s for s in mine if s.get("kind") == KIND_PIVOT]),
            "pivot_ms": pivot_ms,
            "still_ms": still_ms,
            "total_ms": sum(s.get("ms", 0) for s in mine),
        })

    return {
        "frames": len(frames),
        "span_ms": frames[-1]["t_ms"] - frames[0]["t_ms"],
        "first_ms": frames[0]["t_ms"],
        "last_ms": frames[-1]["t_ms"],
        "steps": len(steps),
        "pivots": sum(p["pivots"] for p in per_role),
        "pivot_ms": sum(p["pivot_ms"] for p in per_role),
        "per_role": per_role,
    }


# --------------------------------------------------------------------------------------
# MAIN
# --------------------------------------------------------------------------------------

def build_page(trace_blob, meta_blob):
    with open(TEMPLATE) as fh:
        page = fh.read()
    for token in (TRACE_TOKEN, META_TOKEN):
        if page.count(token) != 1:
            raise ValueError("%s must contain exactly one %s (found %d)"
                             % (_rel(TEMPLATE), token, page.count(token)))
    # Only a closing script tag can break out of the block; JSON carries no other
    # HTML-significant text, so this is the whole escape.
    page = page.replace(TRACE_TOKEN, trace_blob.replace("</", "<\\/"))
    page = page.replace(META_TOKEN, meta_blob.replace("</", "<\\/"))
    return page


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--trace", default=DEFAULT_TRACE,
                    help="frame trace to render (default plots/script_run.json; "
                         "falls back to plots/script_run.sample.json)")
    ap.add_argument("--out", default=DEFAULT_OUT, help="page to write")
    ap.add_argument("--strict", action="store_true",
                    help="treat contract warnings as errors")
    args = ap.parse_args(argv)

    print("Pursuit City -- scripted-demo player")
    path, is_sample = resolve_trace(args.trace)
    if path is None:
        return 1
    with open(path) as fh:
        tr = json.load(fh)
    print("  trace   %s" % _rel(path))

    fatal, warn = check(tr)
    for w in warn:
        print("  WARN    %s" % w)
    for f in fatal:
        print("  FAIL    %s" % f)
    if fatal:
        print("  the trace does not satisfy docs/script_trace_schema.md; nothing written")
        return 1
    if warn and args.strict:
        print("  --strict: %d warning(s) treated as errors; nothing written" % len(warn))
        return 1

    meta = tr["meta"]
    summary = summarise(tr)
    cfg = load_config()

    page_meta = {
        "trace_path": _rel(path),
        "is_sample": is_sample,
        "requested_path": _rel(args.trace),
        "warnings": warn,
        "summary": summary,
        "robot": cfg["robot"],
        "colours": cfg["colours"],
        "kind_names": KIND_NAMES,
        "generator": "sim/script_player.py",
    }

    print("  meta    total %.1f s, dt %d ms, %s frames declared, source %r"
          % (meta.get("total_ms", 0) / 1000.0, meta.get("dt_ms", 0),
             meta.get("n_frames"), meta.get("source")))
    print("  frames  %d, spanning %.2f s -> %.2f s"
          % (summary["frames"], summary["first_ms"] / 1000.0, summary["last_ms"] / 1000.0))
    print("  steps   %d over %d roles; %d pivots, %.1f s of pivoting summed over all cars"
          % (summary["steps"], len(tr["roles"]), summary["pivots"],
             summary["pivot_ms"] / 1000.0))
    print("  signs   %d (%s)"
          % (len(tr["mat"]["signs"]),
             ", ".join("%s %s" % (s.get("colour"), s.get("label"))
                       for s in tr["mat"]["signs"])))
    print("  robot   %.1f x %.1f cm, from %s"
          % (cfg["robot"]["len_cm"], cfg["robot"]["wid_cm"], cfg["robot"]["source"]))

    trace_blob = json.dumps(tr, separators=(",", ":"))
    meta_blob = json.dumps(page_meta, separators=(",", ":"))
    try:
        page = build_page(trace_blob, meta_blob)
    except (IOError, OSError, ValueError) as exc:
        print("  FAIL    %s" % exc)
        return 1

    out = args.out
    if os.path.dirname(out):
        os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w") as fh:
        fh.write(page)
    print("  wrote   %s (%.0f KB, self-contained -- no network, opens from file://)"
          % (_rel(out), os.path.getsize(out) / 1024.0))
    if is_sample:
        print("  REMINDER: built from the SYNTHETIC SAMPLE. Rerun once "
              "plots/script_run.json exists.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
