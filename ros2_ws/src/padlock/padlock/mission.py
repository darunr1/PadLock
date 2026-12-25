"""Feedback supervisor for the offline simulator. No autopilot I/O."""

from dataclasses import dataclass
from enum import Enum
from math import hypot, isfinite


class Phase(str, Enum):
    INIT = "INIT"
    TAKEOFF = "TAKEOFF"
    ACQUIRE = "ACQUIRE"
    ALIGN = "ALIGN"
    DESCEND = "DESCEND"
    RECOVER = "RECOVER"
    LAND = "LAND"
    COMPLETE = "COMPLETE"
    ABORT = "ABORT"


@dataclass(frozen=True)
class Observation:
    stamp: float  # seconds in the simulator's time domain
    tag_id: int
    north: float  # pad relative to vehicle, metres
    east: float
    depth: float


@dataclass(frozen=True)
class Command:
    phase: Phase
    north: float = 0.0  # m/s in NED
    east: float = 0.0
    down: float = 0.0


@dataclass(frozen=True)
class Config:
    tag_id: int = 0
    takeoff_m: float = 3.0
    max_age_s: float = 0.20
    dwell_s: float = 0.50
    acquire_s: float = 5.0
    recover_s: float = 2.0
    mission_s: float = 90.0
    align_m: float = 0.08
    max_speed: float = 0.60
    gain: float = 1.2
    descent_speed: float = 0.30
    handoff_m: float = 0.55

    def __post_init__(self):
        for key, value in vars(self).items():
            if key != "tag_id" and (not isfinite(value) or value <= 0):
                raise ValueError(key)
        if self.handoff_m >= self.takeoff_m or self.dwell_s <= self.max_age_s:
            raise ValueError("Check altitude and alignment dwell thresholds")


class Mission:
    def __init__(self, config=Config()):
        self.cfg = config
        self.phase = Phase.INIT
        self.started = self.entered = self.last_tick = None
        self.aligned_since = self.last_stamp = None

    def _enter(self, phase, now):
        if phase != self.phase:
            self.phase, self.entered = phase, now
            self.aligned_since = None

    def valid(self, obs, now):
        return (
            isinstance(obs, Observation)
            and type(obs.tag_id) is int
            and obs.tag_id == self.cfg.tag_id
            and all(
                isinstance(v, (int, float)) and not isinstance(v, bool) and isfinite(v)
                for v in (obs.stamp, obs.north, obs.east, obs.depth)
            )
            and obs.depth > 0
            and 0 <= now - obs.stamp <= self.cfg.max_age_s
            and (self.last_stamp is None or obs.stamp >= self.last_stamp)
        )

    def step(self, now, altitude, obs, *, ready=True, landed=False):
        """One simulation tick. LAND requests a separate terminal landing procedure."""
        cfg = self.cfg
        if self.phase in (Phase.COMPLETE, Phase.ABORT):
            return Command(self.phase)
        if not isfinite(now) or (self.last_tick is not None and now < self.last_tick):
            self.phase = Phase.ABORT
            return Command(self.phase)
        if self.started is None:
            self.started = self.entered = now
        gap = self.last_tick is not None and now - self.last_tick > cfg.max_age_s
        self.last_tick = now
        if now - self.started >= cfg.mission_s or not isfinite(altitude):
            self._enter(Phase.ABORT, now)
        elif self.phase == Phase.INIT:
            if ready:
                self._enter(Phase.TAKEOFF, now)
        elif not ready:
            self._enter(Phase.ABORT, now)
        elif self.phase == Phase.TAKEOFF:
            if altitude < cfg.takeoff_m - 0.01:
                return Command(
                    self.phase, down=-min(1.0, 2 * (cfg.takeoff_m - altitude))
                )
            self._enter(Phase.ACQUIRE, now)
        elif self.phase == Phase.LAND:
            if landed:
                self._enter(Phase.COMPLETE, now)
        elif (
            self.phase == Phase.ACQUIRE
            and now - self.entered >= cfg.acquire_s
            or self.phase == Phase.RECOVER
            and now - self.entered >= cfg.recover_s
        ):
            self._enter(Phase.ABORT, now)
        elif not self.valid(obs, now) or gap:
            if self.phase != Phase.ACQUIRE:
                self._enter(Phase.RECOVER, now)
        else:
            self.last_stamp = obs.stamp
            error = hypot(obs.north, obs.east)
            if self.phase in (Phase.ACQUIRE, Phase.RECOVER) or error > cfg.align_m:
                self._enter(Phase.ALIGN, now)
            if error > cfg.align_m:
                self.aligned_since = None
            elif self.phase == Phase.ALIGN:
                if self.aligned_since is None:
                    self.aligned_since = now
                if now - self.aligned_since >= cfg.dwell_s:
                    self._enter(Phase.DESCEND, now)
            if self.phase == Phase.DESCEND and altitude <= cfg.handoff_m:
                self._enter(Phase.LAND, now)
                return Command(self.phase)
            scale = min(cfg.gain, cfg.max_speed / error) if error else 0.0
            down = cfg.descent_speed if self.phase == Phase.DESCEND else 0.0
            return Command(self.phase, obs.north * scale, obs.east * scale, down)
        return Command(self.phase)
