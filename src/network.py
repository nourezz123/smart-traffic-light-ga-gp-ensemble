"""Builds the SUMO intersection network, the traffic-light phase definitions and the scenario route files."""
import json
import subprocess
from pathlib import Path

from . import config as C  # sets SUMO_HOME before sumolib is imported
import sumolib


def _write(path, lines):
    Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8")


# ---------------------------------------------------------------- network
def build_network():
    """Write plain-XML node/edge/connection files and convert them with netconvert."""
    L, v = C.EDGE_LENGTH, C.SPEED_LIMIT
    nodes = {"C": (0, 0), "N": (0, L), "S": (0, -L), "E": (L, 0), "W": (-L, 0)}

    nod = ["<nodes>"]
    for n, (x, y) in nodes.items():
        kind = "traffic_light" if n == C.TLS_ID else "priority"
        nod.append(f'  <node id="{n}" x="{x}" y="{y}" type="{kind}"/>')
    nod.append("</nodes>")

    edg = ["<edges>"]
    for a in "NSEW":
        edg.append(f'  <edge id="{a.lower()}2c" from="{a}" to="C" numLanes="{C.LANES}" speed="{v}"/>')
        edg.append(f'  <edge id="c2{a.lower()}" from="C" to="{a}" numLanes="{C.LANES}" speed="{v}"/>')
    edg.append("</edges>")

    # Lane use: lane 0 -> right + straight, lane 1 -> straight, lane 2 -> left (protected left lane)
    con = ["<connections>"]
    for a, turns in C.TURNS.items():
        fe = C.APPROACH_EDGE[a]
        con.append(f'  <connection from="{fe}" to="{turns["right"]}" fromLane="0" toLane="0"/>')
        con.append(f'  <connection from="{fe}" to="{turns["straight"]}" fromLane="0" toLane="0"/>')
        con.append(f'  <connection from="{fe}" to="{turns["straight"]}" fromLane="1" toLane="1"/>')
        con.append(f'  <connection from="{fe}" to="{turns["left"]}" fromLane="2" toLane="2"/>')
    con.append("</connections>")

    nod_f, edg_f, con_f = (C.SUMO_DIR / f"intersection.{k}.xml" for k in ("nod", "edg", "con"))
    _write(nod_f, nod)
    _write(edg_f, edg)
    _write(con_f, con)

    cmd = [
        sumolib.checkBinary("netconvert"),
        "--node-files", str(nod_f),
        "--edge-files", str(edg_f),
        "--connection-files", str(con_f),
        "--output-file", str(C.NET_FILE),
        "--no-turnarounds", "true",
        "--tls.default-type", "static",
    ]
    out = subprocess.run(cmd, capture_output=True, text=True)
    if out.returncode != 0:
        raise RuntimeError("netconvert failed:\n" + out.stderr)
    return C.NET_FILE


# ---------------------------------------------------------------- traffic-light phases
def _phase_of(approach, turn):
    axis = "NS" if approach in "NS" else "EW"
    return f"{axis}_left" if turn == "left" else f"{axis}_through"


def build_tls_programs():
    """Map every signal link to one of the 4 green phases and write:
    - phases.json          (signal state strings + lanes served by each phase; used by sim.py)
    - tls_programs.add.xml (a 'fixed' and an 'actuated' SUMO program, used for the reference controller)
    """
    net = sumolib.net.readNet(str(C.NET_FILE))
    tls = net.getTLS(C.TLS_ID)

    movement = {}
    for a, turns in C.TURNS.items():
        for turn, to_edge in turns.items():
            movement[(C.APPROACH_EDGE[a], to_edge)] = (a, turn)

    link_phase = {}
    lanes = {p: set() for p in C.GREEN_PHASES}
    for in_lane, out_lane, idx in tls.getConnections():
        a, turn = movement[(in_lane.getEdge().getID(), out_lane.getEdge().getID())]
        p = _phase_of(a, turn)
        link_phase[idx] = p
        lanes[p].add(in_lane.getID())

    n = max(link_phase) + 1
    green = ["".join("G" if link_phase.get(i) == p else "r" for i in range(n)) for p in C.GREEN_PHASES]
    yellow = ["".join("y" if link_phase.get(i) == p else "r" for i in range(n)) for p in C.GREEN_PHASES]

    phases = {
        "names": C.GREEN_PHASES,
        "green": green,
        "yellow": yellow,
        "lanes": {p: sorted(lanes[p]) for p in C.GREEN_PHASES},
        "link_phase": {str(i): link_phase[i] for i in sorted(link_phase)},
    }
    C.PHASES_FILE.write_text(json.dumps(phases, indent=2), encoding="utf-8")

    xml = ["<additional>"]
    xml.append(f'  <tlLogic id="{C.TLS_ID}" type="static" programID="fixed" offset="0">')
    for g_state, y_state, g in zip(green, yellow, C.BASELINE_GREENS):
        xml.append(f'    <phase duration="{g}" state="{g_state}"/>')
        xml.append(f'    <phase duration="{C.YELLOW_TIME}" state="{y_state}"/>')
    xml.append("  </tlLogic>")
    # SUMO's built-in vehicle-actuated control (extends green while detectors see vehicles).
    xml.append(f'  <tlLogic id="{C.TLS_ID}" type="actuated" programID="actuated" offset="0">')
    xml.append('    <param key="max-gap" value="3.0"/>')
    xml.append('    <param key="detector-gap" value="2.0"/>')
    for g_state, y_state in zip(green, yellow):
        xml.append(f'    <phase duration="30" minDur="{C.MIN_GREEN}" maxDur="{C.MAX_GREEN}" state="{g_state}"/>')
        xml.append(f'    <phase duration="{C.YELLOW_TIME}" state="{y_state}"/>')
    xml.append("  </tlLogic>")
    xml.append("</additional>")
    _write(C.TLS_FILE, xml)
    return phases


# ---------------------------------------------------------------- traffic demand
def write_routes(name, intervals):
    """Write the route file of one scenario. Arrivals are random (Bernoulli per second), so the
    SUMO --seed changes the exact traffic while the scenario keeps the same average demand."""
    lines = [
        "<routes>",
        '  <vType id="car" accel="2.6" decel="4.5" sigma="0.5" length="5" minGap="2.5" maxSpeed="13.89"/>',
    ]
    for a, turns in C.TURNS.items():
        for turn, to_edge in turns.items():
            lines.append(f'  <route id="{a}_{turn}" edges="{C.APPROACH_EDGE[a]} {to_edge}"/>')
    for k, (begin, end, vph) in enumerate(sorted(intervals, key=lambda iv: iv[0])):
        for a in "NSEW":
            for turn, ratio in C.TURN_RATIOS.items():
                prob = vph[a] * ratio / 3600.0
                if prob <= 0:
                    continue
                lines.append(
                    f'  <flow id="f{k}_{a}_{turn}" type="car" route="{a}_{turn}" begin="{begin}" '
                    f'end="{end}" probability="{prob:.5f}" departLane="best" departSpeed="desired"/>'
                )
    lines.append("</routes>")
    path = C.route_file(name)
    _write(path, lines)
    return path


def build_routes():
    """One route file per scenario in config.SCENARIOS."""
    return {name: write_routes(name, intervals) for name, intervals in C.SCENARIOS.items()}


def expected_vehicles(scenario):
    """Average number of vehicles a scenario generates in one hour."""
    return sum(sum(vph.values()) * (e - b) / 3600.0 for b, e, vph in C.SCENARIOS[scenario])


def build_all():
    build_network()
    phases = build_tls_programs()
    routes = build_routes()
    return phases, routes
