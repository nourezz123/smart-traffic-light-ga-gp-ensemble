"""Shared settings for every notebook: paths, intersection layout, scenarios, seeds, signal limits.

Change values here (not inside notebooks) so all experiments stay consistent and reproducible.
"""
import os
from pathlib import Path

# ---------------------------------------------------------------- paths
ROOT = Path(__file__).resolve().parents[1]
SUMO_DIR = ROOT / "sumo"
ROUTES_DIR = SUMO_DIR / "routes"
RESULTS_DIR = ROOT / "results"
DATA_DIR = ROOT / "data"
for _d in (SUMO_DIR, ROUTES_DIR, RESULTS_DIR):
    _d.mkdir(parents=True, exist_ok=True)

NET_FILE = SUMO_DIR / "intersection.net.xml"
TLS_FILE = SUMO_DIR / "tls_programs.add.xml"
PHASES_FILE = SUMO_DIR / "phases.json"

# Make SUMO binaries findable when SUMO was installed with `pip install eclipse-sumo`.
if "SUMO_HOME" not in os.environ:
    try:
        import sumo  # provided by the eclipse-sumo pip package

        os.environ["SUMO_HOME"] = sumo.SUMO_HOME
    except ImportError:
        pass

# ---------------------------------------------------------------- reproducibility
RANDOM_SEED = 42

# ---------------------------------------------------------------- intersection layout
TLS_ID = "C"            # the signalised junction in the centre
EDGE_LENGTH = 300.0     # metres from each approach end to the junction
SPEED_LIMIT = 13.89     # m/s (50 km/h)
LANES = 3               # per direction: lane 0 = right+straight, lane 1 = straight, lane 2 = left only

# Incoming edge of each approach (vehicles coming FROM that side)
APPROACH_EDGE = {"N": "n2c", "S": "s2c", "E": "e2c", "W": "w2c"}

# Outgoing edge for every movement (from approach, turn) -> edge
TURNS = {
    "N": {"right": "c2w", "straight": "c2s", "left": "c2e"},  # heading south
    "S": {"right": "c2e", "straight": "c2n", "left": "c2w"},  # heading north
    "E": {"right": "c2n", "straight": "c2w", "left": "c2s"},  # heading west
    "W": {"right": "c2s", "straight": "c2e", "left": "c2n"},  # heading east
}
TURN_RATIOS = {"right": 0.2, "straight": 0.6, "left": 0.2}

# ---------------------------------------------------------------- signal plan
# Four protected green phases, each followed by a yellow phase.
GREEN_PHASES = ["NS_through", "NS_left", "EW_through", "EW_left"]
YELLOW_TIME = 3      # s
MIN_GREEN = 10       # s  (safety: no phase shorter than this)
MAX_GREEN = 60       # s  (fairness: no phase longer than this)
BASELINE_GREENS = [30, 30, 30, 30]   # fixed-time baseline (s)

# ---------------------------------------------------------------- simulation
SIM_END = 3600       # one simulated hour
STEP = 1.0           # s per simulation step


# ---------------------------------------------------------------- traffic scenarios
# Each scenario is a list of (begin_s, end_s, {approach: vehicles per hour}).
def _uniform(vph):
    return {a: vph for a in "NSEW"}


SCENARIOS = {
    "low":        [(0, SIM_END, _uniform(300))],
    "medium":     [(0, SIM_END, _uniform(600))],
    "high":       [(0, SIM_END, _uniform(850))],
    "unbalanced": [(0, SIM_END, {"N": 1000, "S": 1000, "E": 250, "W": 250})],
    "rush_hour":  [(0, 1200, _uniform(300)), (1200, 2400, _uniform(900)), (2400, SIM_END, _uniform(500))],
}

# Training cases are used to tune / evolve methods (GA, GP).
# Test cases are only used for the final comparison (new seeds + two unseen traffic patterns).
TRAIN_SCENARIOS = ["low", "medium", "high"]
TRAIN_SEEDS = [1, 2, 3]
TEST_SCENARIOS = ["low", "medium", "high", "unbalanced", "rush_hour"]
TEST_SEEDS = [101, 102, 103, 104, 105]


def route_file(scenario):
    return ROUTES_DIR / f"{scenario}.rou.xml"
