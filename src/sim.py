"""Runs one SUMO episode with any controller and returns traffic metrics.

All methods (baseline, GA, GP, predictive) are evaluated through run_episode / evaluate,
using the same network, scenarios and seeds, so the comparison is fair.
"""
import json
import os
import tempfile
import time
import uuid
import xml.etree.ElementTree as ET
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from . import config as C  # sets SUMO_HOME before sumolib/traci are imported
import sumolib
import traci
import traci.constants as tc

# Values read after every step through TraCI subscriptions (one round trip per step instead of many).
SIM_VARS = [tc.VAR_LOADED_VEHICLES_NUMBER, tc.VAR_DEPARTED_VEHICLES_NUMBER, tc.VAR_ARRIVED_VEHICLES_NUMBER]
EDGE_VARS = [tc.LAST_STEP_VEHICLE_HALTING_NUMBER]
LANE_VARS = [tc.LAST_STEP_VEHICLE_HALTING_NUMBER, tc.VAR_WAITING_TIME, tc.LAST_STEP_VEHICLE_NUMBER]

INCOMING_EDGES = list(C.APPROACH_EDGE.values())
_PHASES = None


def load_phases():
    global _PHASES
    if _PHASES is None:
        _PHASES = json.loads(C.PHASES_FILE.read_text(encoding="utf-8"))
    return _PHASES


def _observe(lane_res, phases, t, cur, green_time, last_green_end):
    """Traffic information per green phase (what adaptive controllers such as GP can see)."""
    obs = []
    for p, name in enumerate(C.GREEN_PHASES):
        vals = [lane_res.get(l, {}) for l in phases["lanes"][name]]
        obs.append({
            "queue": float(sum(v.get(tc.LAST_STEP_VEHICLE_HALTING_NUMBER, 0) for v in vals)),  # stopped vehicles
            "wait": float(sum(v.get(tc.VAR_WAITING_TIME, 0.0) for v in vals)),                 # total waiting s
            "count": float(sum(v.get(tc.LAST_STEP_VEHICLE_NUMBER, 0) for v in vals)),          # vehicles on lanes
            "time_since_green": 0.0 if p == cur else float(t - last_green_end[p]),
            "green_time": float(green_time) if p == cur else 0.0,
            "is_current": float(p == cur),
        })
    return obs


def _read_tripinfo(path):
    try:
        root = ET.parse(path).getroot()
    except (ET.ParseError, FileNotFoundError):
        return float("nan"), float("nan")
    travel, loss = [], []
    for trip in root.iter("tripinfo"):
        travel.append(float(trip.get("duration")) + float(trip.get("departDelay", 0)))
        loss.append(float(trip.get("timeLoss")))
    if not travel:
        return float("nan"), float("nan")
    return sum(travel) / len(travel), sum(loss) / len(loss)


def run_episode(controller, scenario, seed, gui=False, record=False, end=None, delay=100):
    """Simulate `end` seconds of `scenario` with random seed `seed`.

    Metrics returned:
      avg_wait        mean waiting time per vehicle (s): time spent stopped (< 0.1 m/s) on the
                      approaches + time spent waiting to enter the network; counts unfinished vehicles too
      avg_queue       mean number of stopped vehicles on all approaches (veh)
      max_queue       largest number of stopped vehicles at one moment (veh)
      throughput      vehicles that completed their trip
      backlog_end     vehicles generated but not finished at the end (sign of congestion)
      avg_travel_time mean trip time incl. insertion delay of finished vehicles (s)
      avg_time_loss   mean delay vs. free-flow of finished vehicles (s)
    """
    end = int(end or C.SIM_END)
    phases = load_phases()
    label = f"sim-{os.getpid()}-{uuid.uuid4().hex[:8]}"
    trip_file = Path(tempfile.gettempdir()) / f"{label}_tripinfo.xml"

    cmd = [
        sumolib.checkBinary("sumo-gui" if gui else "sumo"),
        "-n", str(C.NET_FILE),
        "-r", str(C.route_file(scenario)),
        "-a", str(C.TLS_FILE),
        "--seed", str(seed),
        "--step-length", str(C.STEP),
        "--end", str(end),
        "--time-to-teleport", "-1",       # no teleporting: congestion must show up in the metrics
        "--no-step-log", "true",
        "--no-warnings", "true",
        "--duration-log.disable", "true",
        "--tripinfo-output", str(trip_file),
    ]
    if gui:
        cmd += ["--start", "--quit-on-end", "--delay", str(delay)]

    builtin = getattr(controller, "builtin_program", None)
    name = getattr(controller, "name", type(controller).__name__)
    needs_obs = getattr(controller, "needs_obs", False)
    interval = max(1, int(getattr(controller, "decision_interval", 1)))  # seconds between decisions

    t0 = time.perf_counter()
    traci.start(cmd, label=label)
    conn = traci.getConnection(label)
    try:
        conn.simulation.subscribe(SIM_VARS)
        for e in INCOMING_EDGES:
            conn.edge.subscribe(e, EDGE_VARS)
        if needs_obs:
            for lanes in phases["lanes"].values():
                for l in lanes:
                    conn.lane.subscribe(l, LANE_VARS)
        lane_res = {}
        if gui:  # start zoomed in on the junction, with realistic colours
            x, y = conn.junction.getPosition(C.TLS_ID)
            conn.gui.setSchema("View #0", "real world")
            conn.gui.setBoundary("View #0", x - 90, y - 90, x + 90, y + 90)

        cur, green_time, yellow_left, nxt, switches = 0, 0, 0, 0, 0
        last_green_end = [0.0] * len(C.GREEN_PHASES)
        if builtin:
            conn.trafficlight.setProgram(C.TLS_ID, builtin)
        else:
            controller.reset()
            conn.trafficlight.setRedYellowGreenState(C.TLS_ID, phases["green"][cur])

        loaded = departed = arrived = 0
        total_wait = queue_sum = 0.0
        max_queue = 0
        series = []

        for t in range(end):
            if not builtin:
                if yellow_left > 0:                      # in yellow: count down, then start next green
                    yellow_left -= 1
                    if yellow_left == 0:
                        cur, green_time = nxt, 1         # this step is already the first green second
                        conn.trafficlight.setRedYellowGreenState(C.TLS_ID, phases["green"][cur])
                else:
                    if t % interval == 0:
                        obs = _observe(lane_res, phases, t, cur, green_time, last_green_end) if needs_obs else None
                        req = int(controller.act(t, cur, green_time, obs)) % len(C.GREEN_PHASES)
                    else:
                        req = cur
                    if req != cur and green_time < C.MIN_GREEN:     # safety: minimum green
                        req = cur
                    if req == cur and green_time >= C.MAX_GREEN:    # fairness: maximum green
                        req = (cur + 1) % len(C.GREEN_PHASES)
                    if req != cur:
                        last_green_end[cur] = t
                        nxt, yellow_left = req, C.YELLOW_TIME
                        switches += 1
                        conn.trafficlight.setRedYellowGreenState(C.TLS_ID, phases["yellow"][cur])
                    else:
                        green_time += 1

            conn.simulationStep()
            s = conn.simulation.getSubscriptionResults()
            loaded += s[tc.VAR_LOADED_VEHICLES_NUMBER]
            departed += s[tc.VAR_DEPARTED_VEHICLES_NUMBER]
            arrived += s[tc.VAR_ARRIVED_VEHICLES_NUMBER]
            edge_res = conn.edge.getAllSubscriptionResults()
            halting = sum(edge_res[e][tc.LAST_STEP_VEHICLE_HALTING_NUMBER] for e in INCOMING_EDGES)
            if needs_obs:
                lane_res = conn.lane.getAllSubscriptionResults()
            backlog = loaded - departed                  # vehicles that could not enter yet
            total_wait += halting + backlog
            queue_sum += halting
            max_queue = max(max_queue, halting)
            if record:
                series.append((t + 1, halting, backlog, cur))

        if gui:  # keep the last frame on screen (zoom / screenshots) until the user is done
            input("Simulation finished. Look at the SUMO window, then press Enter here to close it...")
    finally:
        conn.close()

    avg_tt, avg_loss = _read_tripinfo(trip_file)
    trip_file.unlink(missing_ok=True)

    result = {
        "controller": name,
        "scenario": scenario,
        "seed": seed,
        "demand": loaded,
        "throughput": arrived,
        "backlog_end": loaded - arrived,
        "avg_wait": total_wait / max(loaded, 1),
        "avg_queue": queue_sum / end,
        "max_queue": max_queue,
        "avg_travel_time": avg_tt,
        "avg_time_loss": avg_loss,
        "switches": switches,
        "wall_time": time.perf_counter() - t0,
    }
    if record:
        result["series"] = series
    return result


def _job(args):
    controller, scenario, seed = args
    return run_episode(controller, scenario, seed)


def evaluate(controller, scenarios, seeds, workers=1):
    """Run a controller on every (scenario, seed) pair. workers > 1 runs simulations in parallel."""
    import pandas as pd

    jobs = [(controller, s, sd) for s in scenarios for sd in seeds]
    if workers and workers > 1:
        with ProcessPoolExecutor(max_workers=workers) as ex:
            rows = list(ex.map(_job, jobs))
    else:
        rows = [_job(j) for j in jobs]
    return pd.DataFrame(rows)
