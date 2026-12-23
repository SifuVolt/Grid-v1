"""Thin ctypes wrapper around the Rust planner (source in ../planner)."""
from __future__ import annotations

import ctypes as ct
import mmap
import os
from pathlib import Path

BLOCK = 4  # ticks per plan step; must match the planner

F2, F3 = ct.c_float * 2, ct.c_float * 3


class Ctl(ct.Structure):
    _fields_ = [(n, ct.c_float) for n in ("throttle", "steer", "pitch", "yaw", "roll")] + [
        (n, ct.c_int) for n in ("jump", "boost", "handbrake")]


class State(ct.Structure):
    _fields_ = [(n, F3) for n in ("pos", "vel", "fwd", "right", "up", "ang")] + [
        ("boost", ct.c_float), ("flip_time", ct.c_float), ("flip_dir", F2), ("since_jump", ct.c_float), ("handbrake", ct.c_float)] + [
        (n, ct.c_int) for n in ("on_ground", "jumping", "jumped", "double_jumped", "flipped", "flipping", "wheels", "air_ticks", "held", "jump_ticks")]


class Weights(ct.Structure):
    _fields_ = [(n, ct.c_float) for n in ("dash", "height", "ready", "nose", "up", "turn", "pad", "drift", "min_gap", "keep", "aim", "radius", "hop", "slip", "ram", "rock", "flat")]


SEEDS = 24
KEEP_BOOST = 90.0   # boost is burnt only down to this: a car with a full 100 cannot collect a pad

# uu/s of value for each thing a plan can have, besides the progress it makes
WEIGHTS = dict(dash=192.0, height=23.0, ready=288.0, nose=115.0, up=535.0, turn=0.76, pad=1500.0, drift=0.1, min_gap=10.0,
               rock=239.0, flat=998.0, keep=KEEP_BOOST, aim=2.0, radius=175.0, hop=1.0, slip=800.0)

ENTRY = 103 * 4     # bytes per plan in dashes.bin

Block = Ctl * BLOCK


class Aim(ct.Structure):
    """What a touch should do to the ball (see shot.rs)."""
    _fields_ = [(n, ct.c_float) for n in ("x", "y", "half", "top", "speed", "hurry", "leap")] + [("boost", ct.c_int), ("fly", ct.c_int)]


class Touch:
    """The result of planning a touch: `time` seconds from the end of the queue, or None when no touch was found."""
    def __init__(self, block, info):
        self.block, self.score, self.vel, self.miss = block, info[0], tuple(info[2:5]), info[5]
        self.flight = info[6] > 0
        self.time = info[1] if info[1] >= 0 else None


def load_library(folder: Path) -> ct.CDLL:
    lib_path = folder.parent / "target" / "release" / ("zolfy_shot.dll" if os.name == "nt" else "libzolfy_shot.so")
    lib = ct.CDLL(str(lib_path))
    lib.cd_new.restype, lib.cd_new.argtypes = ct.c_void_p, [ct.c_char_p, ct.c_int, ct.c_uint64]
    lib.cd_free.restype, lib.cd_free.argtypes = None, [ct.c_void_p]
    lib.cd_plan.restype = ct.c_int
    lib.cd_rehearse.argtypes = [ct.c_void_p, ct.POINTER(State), ct.POINTER(Ctl), ct.c_int, ct.POINTER(State)]
    lib.cd_rehearse.restype = None
    lib.cd_touch.argtypes = [ct.c_void_p, ct.POINTER(State), ct.POINTER(ct.c_float), ct.POINTER(Ctl), ct.c_int, ct.POINTER(Aim), ct.c_int, ct.c_int64, ct.c_int,
                             ct.POINTER(Ctl), ct.POINTER(State), ct.POINTER(ct.c_float)]
    lib.cd_touch.restype = ct.c_int
    lib.cd_tune.restype, lib.cd_tune.argtypes = None, [ct.c_void_p, ct.c_int] + [ct.c_float] * 4 + [ct.c_int]
    lib.cd_library.restype, lib.cd_library.argtypes = None, [ct.c_void_p, ct.c_void_p, ct.c_int]
    lib.cd_grounded.argtypes = [ct.c_void_p, ct.POINTER(State)]
    lib.cd_plan.argtypes = [ct.c_void_p, ct.POINTER(State), ct.POINTER(Ctl), ct.c_int, ct.POINTER(ct.c_float), ct.POINTER(ct.c_float), ct.POINTER(Weights),
                            ct.c_int64, ct.c_int, ct.POINTER(Ctl), ct.POINTER(State)]
    lib.cd_world_step.restype = None
    lib.cd_world_step.argtypes = [ct.c_void_p, ct.POINTER(State), ct.POINTER(Ctl), ct.POINTER(State)]
    return lib


class Planner:
    def __init__(self, threads: int = 6, seed: int = 1, folder: Path = Path(__file__).parent, known: bool = True, **weights):
        self.lib = load_library(folder)
        self.handle = self.lib.cd_new(str(folder / "collision_meshes").encode(), threads, seed)
        if not self.handle:
            raise RuntimeError(f"no collision meshes in {folder / 'collision_meshes' / 'soccar'}")
        self.threads = threads
        self.weights = Weights(**{**WEIGHTS, **weights})
        self.predicted = State()
        # A small search gets far when it starts from good plans: dashes.bin holds 20,000 that a 25 times larger
        # search found, each with the situation it was for. The 24 for the most similar situations are tried first.
        # Plans more than 400 points behind the best one half-way are dropped.
        if known and SEEDS:
            # the file is mapped, not read, so that all bots on a computer share one copy in memory
            with open(folder / "dashes.bin", "rb") as f:
                self.known = mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_COPY)
            self.lib.cd_library(self.handle, (ct.c_char * len(self.known)).from_buffer(self.known), len(self.known) // ENTRY)
            self.lib.cd_tune(self.handle, 1_000_000, 400.0, 0.1, 0.0, 0.0, SEEDS)

    def rehearse(self, now: State, queued) -> State:
        """The car after `queued`; nothing is planned or changed."""
        out = State()
        self.lib.cd_rehearse(self.handle, now, (Ctl * len(queued))(*queued), len(queued), out)
        return out

    def grounded(self, s: State) -> bool:
        return bool(self.lib.cd_grounded(self.handle, s))

    def plan(self, now: State, queued, targets, micros: int = 0, evals: int = 1_000_000, frame=None):
        """The block of controls to run after `queued`, and how many options were tried.

        `targets` are 2D points on the surface described by `frame` (12 floats), or on the floor."""
        out = Block()
        flat = [float(v) for t in targets for v in t]
        tried = self.lib.cd_plan(self.handle, now, queued, len(queued), (ct.c_float * 6)(*flat), (ct.c_float * 12)(*frame) if frame else None, self.weights, micros, evals, out, self.predicted)
        return out, tried

    def touch(self, now: State, ball, queued, aim: Aim, keep: bool, micros: int = 0, evals: int = 400) -> Touch:
        """The next block on the way to hitting the ball at `aim`. `ball`: position, velocity and spin now."""
        out, info = Block(), (ct.c_float * 7)()
        self.lib.cd_touch(self.handle, now, (ct.c_float * 9)(*ball), (Ctl * len(queued))(*queued), len(queued), aim, int(keep), micros, evals, out, self.predicted, info)
        return Touch(out, info)
