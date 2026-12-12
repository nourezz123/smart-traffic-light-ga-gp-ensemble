"""Genetic Programming representation for adaptive traffic-light control (notebook 3).

An evolved program is a PRIORITY FUNCTION. Every `decision_interval` seconds it is evaluated
once for each of the 4 green phases, using that phase's traffic information (terminals below).
The phase with the highest priority gets (or keeps) the green. The simulator adds the yellow
phase and enforces min/max green, so every evolved program is safe to run.
"""
import math
import operator
import random

from deap import gp

# ---------------------------------------------------------------- terminals (inputs per phase)
TERMINALS = {
    "queue":  "stopped vehicles on the phase's lanes",
    "wait":   "total waiting time of vehicles on the phase's lanes (minutes)",
    "count":  "vehicles on the phase's lanes (moving or stopped)",
    "tsg":    "seconds since this phase was last green (0 for the current phase)",
    "green":  "seconds the current green has lasted (0 for other phases)",
    "is_cur": "1 if this phase is green now, else 0",
}


# ---------------------------------------------------------------- functions
def pdiv(a, b):
    """Protected division: returns 1 when dividing by (almost) zero."""
    return a / b if abs(b) > 1e-6 else 1.0


def if_gt(a, b, c, d):
    """if a > b then c else d"""
    return c if a > b else d


FUNCTIONS = {
    "add": "a + b", "sub": "a - b", "mul": "a * b", "pdiv": "a / b (protected)",
    "max": "max(a, b)", "min": "min(a, b)", "neg": "-a", "if_gt": "c if a > b else d",
}


def _rand_const():
    return round(random.uniform(-5, 5), 1)


def build_pset():
    pset = gp.PrimitiveSet("PRIORITY", len(TERMINALS))
    pset.renameArguments(**{f"ARG{i}": name for i, name in enumerate(TERMINALS)})
    pset.addPrimitive(operator.add, 2, name="add")
    pset.addPrimitive(operator.sub, 2, name="sub")
    pset.addPrimitive(operator.mul, 2, name="mul")
    pset.addPrimitive(pdiv, 2, name="pdiv")
    pset.addPrimitive(max, 2, name="max")
    pset.addPrimitive(min, 2, name="min")
    pset.addPrimitive(operator.neg, 1, name="neg")
    pset.addPrimitive(if_gt, 4, name="if_gt")
    pset.addEphemeralConstant("const", _rand_const)
    return pset


PSET = build_pset()


# ---------------------------------------------------------------- controller
class GPController:
    """Runs an evolved priority program as a traffic-light controller."""

    needs_obs = True
    decision_interval = 5  # seconds between decisions

    def __init__(self, expr, name="gp_rule"):
        self.expr = str(expr)
        self.name = name
        self._f = None

    def __getstate__(self):  # compiled functions cannot be pickled -> recompile in each worker
        return {"expr": self.expr, "name": self.name, "_f": None}

    def reset(self):
        if self._f is None:
            self._f = gp.compile(self.expr, PSET)

    def priority(self, o):
        try:
            v = float(self._f(o["queue"], o["wait"] / 60.0, o["count"],
                              o["time_since_green"], o["green_time"], o["is_current"]))
        except (OverflowError, ValueError, ZeroDivisionError, TypeError):
            return -math.inf
        return v if math.isfinite(v) else -math.inf

    def act(self, t, cur, green_time, obs):
        scores = [self.priority(o) for o in obs]
        best = max(scores)
        if scores[cur] >= best:  # ties keep the current phase (avoids needless switching)
            return cur
        return scores.index(best)

    def __repr__(self):
        return f"GPController({self.expr})"


# ---------------------------------------------------------------- readable output
_INFIX = {"add": "+", "sub": "-", "mul": "*", "pdiv": "/"}


def to_infix(tree):
    """Turn a DEAP tree (or its string) into normal maths notation, e.g. (queue + (2.5 * wait))."""
    if isinstance(tree, str):
        tree = gp.PrimitiveTree.from_string(tree, PSET)

    def rec(i):
        node = tree[i]
        if node.arity == 0:
            return node.format(), i + 1
        args, j = [], i + 1
        for _ in range(node.arity):
            s, j = rec(j)
            args.append(s)
        if node.name in _INFIX:
            return f"({args[0]} {_INFIX[node.name]} {args[1]})", j
        if node.name == "neg":
            return f"-{args[0]}", j
        if node.name == "if_gt":
            return f"({args[2]} if {args[0]} > {args[1]} else {args[3]})", j
        return f"{node.name}({', '.join(args)})", j

    return rec(0)[0]
