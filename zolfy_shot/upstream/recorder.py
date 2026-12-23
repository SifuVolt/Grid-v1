"""Flight recorder: one compact line per tick, so that a mistake seen in a match can be looked up afterwards.

Writes flight<bot number>.csv next to the bot. When it is full, or the bot starts again, it becomes
flight<n>.old.csv and a new one is started, so the last 10 minutes or more are there. Turn it off with the environment variable CHAINDASH_RECORD=0.
"""
from __future__ import annotations

import os
from pathlib import Path

LIMIT = 15_000_000    # bytes per file
COLUMNS = ("frame,ticks,x,y,z,vx,vy,vz,pitch,yaw,roll,wx,wy,wz,boost,air_state,jumped,double,dodged,dodge_timeout,dodge_elapsed,"
           "air_ticks,lag,throttle,steer,cpitch,cyaw,croll,jump,cboost,slide,planned_jump,queued,late,doing,aim_x,aim_y,ball_x,ball_y,ball_z,ball_vx,ball_vy,ball_vz")


class Recorder:
    def __init__(self, index: int):
        self.path = Path(__file__).with_name(f"flight{index}.csv")
        self.file = None
        if os.environ.get("CHAINDASH_RECORD", "1") != "0":
            self.open()

    def open(self):
        try:
            if self.path.exists():
                os.replace(self.path, self.path.with_suffix(".old.csv"))
            self.file = open(self.path, "w", encoding="ascii", buffering=1 << 16)
            self.file.write(COLUMNS + "\n")
            self.size = 0
        except OSError:                      # a read-only folder must not stop the bot
            self.file = None

    def write(self, frame, ticks, me, air_ticks, lag, c, planned, queued, late, doing, aim, ball):
        if self.file is None:
            return
        p, a = me.physics, me.physics.angular_velocity
        r = p.rotation
        line = (f"{frame},{ticks},{p.location.x:.1f},{p.location.y:.1f},{p.location.z:.1f},{p.velocity.x:.0f},{p.velocity.y:.0f},{p.velocity.z:.0f},"
                f"{r.pitch:.3f},{r.yaw:.3f},{r.roll:.3f},{a.x:.2f},{a.y:.2f},{a.z:.2f},{me.boost:.0f},{int(me.air_state)},"
                f"{int(me.has_jumped)},{int(me.has_double_jumped)},{int(me.has_dodged)},{me.dodge_timeout:.3f},{me.dodge_elapsed:.3f},{air_ticks},{lag},"
                f"{c.throttle:.2g},{c.steer:.2g},{c.pitch:.2g},{c.yaw:.2g},{c.roll:.2g},{c.jump},{c.boost},{c.handbrake},{planned},{queued},{late},{doing},{aim[0]:.0f},{aim[1]:.0f},"
                + (f"{ball.location.x:.0f},{ball.location.y:.0f},{ball.location.z:.0f},{ball.velocity.x:.0f},{ball.velocity.y:.0f},{ball.velocity.z:.0f}" if ball else ",,,,,") + "\n")
        try:
            self.file.write(line)
            self.size += len(line)
            if self.size > LIMIT:
                self.close()
                self.open()
        except OSError:
            self.file = None

    def flush(self):
        if self.file is not None:
            self.file.flush()

    def close(self):
        if self.file is not None:
            self.file.close()
            self.file = None
