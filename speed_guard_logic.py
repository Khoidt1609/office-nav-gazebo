"""Pure distance-only velocity limiter. All distances are in robot base_link."""
from dataclasses import dataclass
import math

@dataclass(frozen=True)
class Limits:
    max_linear: float = .26
    stop_distance: float = .42
    slow_distance: float = 1.20
    half_width: float = .22
    turn_stop_radius: float = .27

@dataclass(frozen=True)
class Decision:
    linear: float
    angular: float
    state: str
    distance: float

def limit_velocity(v, w, points, cfg=Limits()):
    """Only obstacles in the travel strip limit translation; permit ordinary turns.

    Conservative radial check blocks turns very near contact. Never accelerate
    beyond Nav2's requested speed or generate our own steering command.
    """
    if not math.isfinite(v) or not math.isfinite(w):
        return Decision(0.,0.,'INVALID_CMD',math.inf)
    points = [(x,y) for x,y in points if math.isfinite(x) and math.isfinite(y)]
    direction = -1 if v < 0 else 1
    forward = [direction*x for x,y in points if direction*x >= 0 and abs(y) <= cfg.half_width]
    d = min(forward,default=math.inf)
    radial = min((math.hypot(x,y) for x,y in points),default=math.inf)
    turn_blocked = radial < cfg.turn_stop_radius and abs(w)>1e-6
    out_w = 0. if turn_blocked else w
    if abs(v)<1e-6:
        return Decision(0.,out_w,'STOP' if turn_blocked else 'CLEAR',d)
    if d <= cfg.stop_distance:
        return Decision(0.,out_w,'STOP',d)
    ratio = min(1.,(d-cfg.stop_distance)/(cfg.slow_distance-cfg.stop_distance))
    cap = cfg.max_linear*ratio
    out_v=math.copysign(min(abs(v),cap),v)
    # SLOW indicates an active distance zone; actual command may already be slower.
    return Decision(out_v,out_w,'TURN_BLOCKED' if turn_blocked else 'SLOW' if ratio<1. else 'CLEAR',d)
