"""Traffic-light controllers.

Every controller has the same interface, so sim.run_episode can evaluate any of them:
    name       : str, used in result tables
    needs_obs  : bool, True if act() needs traffic observations (queues, waits, ...)
    reset()    : called at the start of each episode
    act(t, cur, green_time, obs) -> index of the green phase wanted next
        t          : simulation time (s)
        cur        : index of the current green phase (0..3, see config.GREEN_PHASES)
        green_time : seconds the current green has lasted
        obs        : list of 4 dicts (one per phase) or None if needs_obs is False

The simulator adds the yellow phase and enforces MIN_GREEN / MAX_GREEN, so a controller
cannot produce unsafe switching.
"""
from . import config as C


class FixedTimeController:
    """Cycles through the 4 phases with fixed green times (the baseline; GA tunes the green times)."""

    needs_obs = False

    def __init__(self, greens=None, name="fixed_time"):
        self.greens = [int(round(g)) for g in (greens if greens is not None else C.BASELINE_GREENS)]
        self.name = name

    def reset(self):
        pass

    def act(self, t, cur, green_time, obs):
        return (cur + 1) % len(self.greens) if green_time >= self.greens[cur] else cur

    def __repr__(self):
        return f"FixedTimeController(greens={self.greens})"


class SumoActuatedController:
    """Reference only: hands control to SUMO's built-in vehicle-actuated program
    (green is extended while vehicles keep arriving, within MIN_GREEN..MAX_GREEN)."""

    name = "sumo_actuated"
    needs_obs = False
    builtin_program = "actuated"

    def reset(self):
        pass

    def act(self, t, cur, green_time, obs):
        raise RuntimeError("SUMO runs this program itself")
