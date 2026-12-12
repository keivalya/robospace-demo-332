#!/usr/bin/env python3
"""Run the prelude's set_physics() on the inputs it must refuse or convert.

check-prelude.py only proves the prelude parses. This lifts the real set_physics
definition out of the template literal and runs it with a stub `window` that
records what would cross to JavaScript, so the assertions are against the shipped
source. Review E (2026-12-11) found that a numpy scalar inside a list skipped the
finiteness check and then broke json.dumps, and that None was sent on as null and
silently ignored; the NaN check itself had never been executed.

    python3 tools/check-set-physics.py
"""

from __future__ import annotations

import ast
import io
import json
import math
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
TARGET = HERE.parent / "examples" / "pythonIntegration.js"
MARKER = "runPythonAsync(`"


class Window:
    def __init__(self):
        self.sent = []

    def robospaceSetPhysics(self, payload):
        self.sent.append(json.loads(payload))   # strict JSON: NaN would not parse in JS either
        return "{}"


def lift():
    src = io.open(TARGET, encoding="utf-8").read()
    start = src.index(MARKER) + len(MARKER)
    body = src[start:][: src[start:].index("`")]
    tree = compile(body, "<prelude>", "exec", ast.PyCF_ALLOW_TOP_LEVEL_AWAIT | ast.PyCF_ONLY_AST)
    picked = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "set_physics"]
    if not picked:
        raise SystemExit("prelude no longer defines set_physics")
    window = Window()
    ns = {"json": json, "math": math, "window": window}
    exec(compile(ast.Module(body=picked, type_ignores=[]), "<set_physics>", "exec"), ns)
    return ns["set_physics"], window


def main() -> int:
    set_physics, window = lift()
    failures = 0

    def ok(cond, msg):
        nonlocal failures
        print(f"  {'ok  ' if cond else 'FAIL'}  {msg}")
        if not cond:
            failures += 1

    def refuses(kwargs, key, msg):
        before = len(window.sent)
        try:
            set_physics(**kwargs)
        except ValueError as e:
            ok(key in str(e) and len(window.sent) == before, f"{msg}: {e}")
            return
        except Exception as e:  # noqa: BLE001 - any other type is the bug
            ok(False, f"{msg}: raised {type(e).__name__}, not ValueError: {e}")
            return
        ok(False, f"{msg}: accepted and sent {window.sent[-1] if window.sent else None}")

    # Must be converted and sent (the controls: these are not refused).
    set_physics(gravity=[0, 0, np.float32(-9.8)])
    g = window.sent[-1].get("gravity")
    ok(isinstance(g, list) and abs(g[2] + 9.8) < 1e-5, f"a numpy float32 inside a list is sent as a number: {g}")
    set_physics(timestep=np.float64(0.001), iterations=np.int64(50))
    ok(window.sent[-1] == {"timestep": 0.001, "iterations": 50}, f"numpy scalars are sent as numbers: {window.sent[-1]}")
    set_physics(gravity=np.array([0.0, 0.0, -1.62]), integrator="RK4")
    ok(window.sent[-1] == {"gravity": [0.0, 0.0, -1.62], "integrator": "RK4"}, f"an array and a name pass through: {window.sent[-1]}")
    set_physics(wind=(1, 0, 0))
    ok(window.sent[-1] == {"wind": [1, 0, 0]}, "a tuple becomes a list")

    # Must be refused, naming the setting, with nothing sent.
    refuses({"timestep": float("nan")}, "timestep", "NaN")
    refuses({"timestep": np.float64("inf")}, "timestep", "a numpy infinity")
    refuses({"gravity": [0, 0, float("inf")]}, "gravity", "infinity inside a list")
    refuses({"gravity": [0, 0, np.float32("nan")]}, "gravity", "a numpy NaN inside a list")
    refuses({"gravity": np.array([0.0, 0.0, np.nan])}, "gravity", "NaN inside an array")
    refuses({"timestep": None}, "timestep", "None")
    refuses({"timestep": object()}, "timestep", "a value JSON cannot carry")
    refuses({"integrator": "RK4", "timestep": float("nan")}, "timestep", "one bad value sends none of the others")
    try:
        set_physics()
        ok(False, "no settings at all is refused")
    except ValueError:
        ok(True, "no settings at all is refused")

    print(f"{failures} failure(s)")
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
