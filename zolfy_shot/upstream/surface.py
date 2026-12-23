"""Floor and walls, each seen as a flat floor, so that everything that works on the ground works on a wall."""
from __future__ import annotations

from .planner import F3, State

SIDE, BACK = 4096.0, 5120.0
GOAL_HALF, GOAL_HIGH = 893.0, 643.0


def dot(a, b) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


class Surface:
    def __init__(self, name, origin, x, y, normal):
        self.name, self.origin, self.axes = name, origin, (x, y, normal)
        self.frame = None if name == "floor" else [*origin, *x, *y, *normal]

    def turn(self, v):
        return tuple(dot(a, v) for a in self.axes)

    def view(self, s: State) -> State:
        """The car as it looks when this surface is the floor."""
        if self.frame is None:
            return s
        out = State.from_buffer_copy(s)
        out.pos = F3(*self.turn([a - b for a, b in zip(s.pos, self.origin)]))
        for n in ("vel", "fwd", "right", "up", "ang"):
            setattr(out, n, F3(*self.turn(getattr(s, n))))
        return out

    def flat(self, p) -> tuple[float, float]:
        """A point of the arena in this surface's plane, with the arena's walls folded down like a box."""
        u, v, h = self.turn([a - b for a, b in zip(p, self.origin)])
        if self.name == "floor":
            x, y, z = p
            if z > 200 and SIDE - abs(x) < 350:
                return (SIDE + z) * (1 if x > 0 else -1), y
            if z > 200 and BACK - abs(y) < 350 and not (abs(x) < GOAL_HALF and z < GOAL_HIGH):
                return x, (BACK + z) * (1 if y > 0 else -1)
            return u, v
        # from a wall, the floor continues below it: the further out a point is, the further "down"
        if self.name in ("left", "right"):
            return u + (h if self.name == "left" else -h), v
        return u, v + (h if self.name == "front" else -h)


FLOOR = Surface("floor", (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
WALLS = (
    Surface("left", (-SIDE, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0)),
    Surface("right", (SIDE, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0)),
    Surface("front", (0.0, -BACK, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0)),
    Surface("back", (0.0, BACK, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0)),
)


def surface_of(s: State) -> Surface:
    """What the car is driving on. In the open air that is the floor, since it is where the car will land."""
    for w in WALLS:
        n = w.axes[2]
        h = dot([a - b for a, b in zip(s.pos, w.origin)], n)
        if h < 130 and s.pos[2] > 130 and dot(s.up, n) > 0.6:
            return w
    return FLOOR
