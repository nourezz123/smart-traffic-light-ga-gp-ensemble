"""Loads the finished controllers from results/ and shows them in the SUMO window (notebook 5).

Nothing is trained here: the GA plan, the GP rule and the ensemble predictions were saved by
notebooks 2, 3 and 4, so any simulation can be watched without running those notebooks again.
"""
import json

import pandas as pd

from . import config as C  # sets SUMO_HOME before traci is imported
from . import network, sim
from .controllers import FixedTimeController, SumoActuatedController
from .gp import GPController
import traci


def _load(name):
    path = C.RESULTS_DIR / name
    if not path.exists():
        raise FileNotFoundError(f"{path.name} is missing: run the notebook that creates it once.")
    return json.loads(path.read_text(encoding="utf-8"))


def load_controllers():
    """All finished controllers, by the name used in the result tables."""
    return {
        "fixed_time": FixedTimeController(name="fixed_time"),
        "sumo_actuated": SumoActuatedController(),
        "ga_fixed": FixedTimeController(_load("ga_best_plan.json")["best_plan"], name="ga_fixed"),
        "gp_rule": GPController(_load("gp_best_program.json")["best_program"], name="gp_rule"),
    }


def level_plans():
    """GA plan for each traffic level; the ensemble prediction chooses between them."""
    return {k: v["plan"] for k, v in _load("ga_best_plan.json")["per_level_plans"].items()}


def load_predictions():
    """Ensemble predictions for the test period, indexed by hour (notebook 4)."""
    return pd.read_csv(C.RESULTS_DIR / "ensemble_test_predictions.csv", parse_dates=["time"], index_col="time")


def hour_scenario(time):
    """Create a SUMO scenario with the real (scaled) demand of one hour of the dataset."""
    time = pd.Timestamp(time)
    total = load_predictions().loc[time, "actual_demand"]
    name = f"real_{time:%Y%m%d_%H}"
    network.write_routes(name, [(0, C.SIM_END, {a: total / 4 for a in "NSEW"})])
    return name


def predictive_controller(time, column="predicted_level", name="ensemble_plan"):
    """Fixed plan chosen from the ensemble's prediction for that hour."""
    level = load_predictions().loc[pd.Timestamp(time), column]
    return FixedTimeController(level_plans()[level], name=name)


def watch(controller, scenario="unbalanced", seed=101, minutes=10, delay=100):
    """Open the SUMO window and show `minutes` of traffic. Larger delay = slower animation."""
    if isinstance(controller, str):
        controller = load_controllers()[controller]
    print(f"{controller.name} | scenario: {scenario} | {minutes} simulated minutes")
    try:
        r = sim.run_episode(controller, scenario, seed, gui=True, end=int(minutes * 60), delay=delay)
    except (traci.exceptions.FatalTraCIError, traci.exceptions.TraCIException) as e:
        print(f"The connection to the SUMO window ended early ({type(e).__name__}: {e}).")
        print("This is normal if you closed the window yourself. Otherwise run the cell again.")
        return None
    keep = ["avg_wait", "avg_queue", "max_queue", "demand", "throughput"]
    return pd.DataFrame({controller.name: {k: r[k] for k in keep}}).round(1)


def watch_prediction(time, seed=101, minutes=10, delay=100):
    """Same as watch(), for the plan chosen by the ensemble for one real hour."""
    row = load_predictions().loc[pd.Timestamp(time)]
    ctrl = predictive_controller(time)
    print(f"{time}: predicted {row.predicted:.0f} veh/h on the highway (actual {row.actual:.0f})")
    print(f"-> level '{row.predicted_level}' -> plan {ctrl.greens}")
    return watch(ctrl, hour_scenario(time), seed, minutes, delay)
