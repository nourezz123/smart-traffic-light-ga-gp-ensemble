"""Fitness (traffic cost) shared by the GA (notebook 2) and GP (notebook 3). Lower is better.

cost = avg_wait + W_QUEUE * avg_queue + W_UNFINISHED * unfinished_ratio

- avg_wait          mean seconds each vehicle spends stopped -> driver delay (main objective)
- avg_queue         mean stopped vehicles on the approaches  -> congestion / risk of spill-back
- unfinished_ratio  share of generated vehicles not finished  -> flow / throughput
"""
import numpy as np

from . import sim
from .controllers import FixedTimeController

W_QUEUE = 0.5
W_UNFINISHED = 50.0


def traffic_cost(r):
    unfinished = r["backlog_end"] / max(r["demand"], 1)
    return r["avg_wait"] + W_QUEUE * r["avg_queue"] + W_UNFINISHED * unfinished


def evaluate_controller(controller, scenarios, seeds):
    """Run a controller on every (scenario, seed) and average the cost and main metrics."""
    rows = [sim.run_episode(controller, s, sd) for s in scenarios for sd in seeds]
    return {
        "cost": float(np.mean([traffic_cost(r) for r in rows])),
        "avg_wait": float(np.mean([r["avg_wait"] for r in rows])),
        "avg_queue": float(np.mean([r["avg_queue"] for r in rows])),
        "throughput": float(np.mean([r["throughput"] for r in rows])),
        "n_sims": len(rows),
        "sim_wall": float(sum(r["wall_time"] for r in rows)),
    }


def evaluate_plan(args):
    """GA fitness job (picklable for parallel workers): args = (greens, scenarios, seeds)."""
    greens, scenarios, seeds = args
    return evaluate_controller(FixedTimeController(greens), scenarios, seeds)


def evaluate_program(args):
    """GP fitness job (picklable for parallel workers): args = (program string, scenarios, seeds).
    The parsimony (size) penalty is added in the notebook, where the tree size is known."""
    from .gp import GPController

    expr, scenarios, seeds = args
    return evaluate_controller(GPController(expr), scenarios, seeds)
