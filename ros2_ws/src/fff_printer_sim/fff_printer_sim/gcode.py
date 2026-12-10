"""G-code parser: a list of timed straight moves (no ROS).

Supported: G0/G1, G2/G3 (split into chords), G4, G28, G90/G91, M82/M83, G92 (E only),
M104/M109, M140/M190, M106/M107, M204. Everything else is ignored. Units are mm, mm/min feed.

With an acceleration, moves follow trapezoidal speed profiles planned with lookahead, like
Klipper: corners are taken at the junction speed of its square_corner_velocity model, and
M204 sets the acceleration (P printing, T travel, S both). Extrusion stays proportional to
the distance travelled, so the flow slows down with the nozzle. Without one, moves run at
constant speed.
"""
from bisect import bisect_right
from dataclasses import dataclass
import math
import re

_WORD = re.compile(r'([A-Z])\s*([-+]?(?:\d+\.?\d*|\.\d+))')


@dataclass
class Move:
    start: tuple          # (x, y, z) mm
    end: tuple            # (x, y, z) mm
    e: float              # filament length pushed during the move [mm]; < 0 = retract
    duration: float       # s
    line: int             # 1-based source line
    layer: int            # -1 until the first extrusion
    layer_height: float   # mm (0 until known)
    nozzle_temp: float    # degC target
    bed_temp: float       # degC target
    fan: float            # 0..1
    t0: float = 0.0       # start time in the program [s]
    e0: float = 0.0       # filament fed before this move [mm] (cumulative, ignores G92)
    accel: float = 0.0    # along the path [mm/s2]; 0 = constant speed
    v0: float = 0.0       # entry, peak and exit speed along the path [mm/s] (accel > 0)
    vp: float = 0.0
    v1: float = 0.0
    t_acc: float = 0.0    # time spent speeding up, then slowing down [s]
    t_dec: float = 0.0

    def travelled(self, t):
        """Distance along the path [mm] and speed [mm/s] t s into a planned move."""
        a, tc = self.accel, self.duration - self.t_acc - self.t_dec
        if t <= self.t_acc:
            return self.v0 * t + 0.5 * a * t * t, self.v0 + a * t
        d = (self.vp ** 2 - self.v0 ** 2) / (2 * a)
        if t <= self.t_acc + tc:
            return d + self.vp * (t - self.t_acc), self.vp
        td = min(t - self.t_acc - tc, self.t_dec)
        return d + self.vp * tc + (self.vp - 0.5 * a * td) * td, self.vp - a * td


class Program:
    """A planned G-code program: sample(t) gives the commanded state at time t."""

    def __init__(self, moves, warnings=()):
        self.moves = moves
        self.warnings = list(warnings)
        t, e = 0.0, 0.0
        for m in moves:
            m.t0, m.e0 = t, e
            t += m.duration
            e += m.e
        self.duration = t
        self._starts = [m.t0 for m in moves]
        # times where extrusion switches on or off; the player samples exactly at each
        self.feed_edges = [m.t0 for prev, m in zip(moves, moves[1:])
                           if (prev.e > 0) != (m.e > 0)]

    def sample(self, t):
        """State at time t: (move, (x, y, z) mm, (vx, vy, vz) mm/s, filament rate mm/s,
        cumulative filament fed mm)."""
        if not self.moves:
            return None, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0, 0.0
        if t >= self.duration:
            m = self.moves[-1]
            return m, m.end, (0.0, 0.0, 0.0), 0.0, m.e0 + m.e
        m = self.moves[max(0, bisect_right(self._starts, t) - 1)]
        if m.duration <= 0.0:
            return m, m.end, (0.0, 0.0, 0.0), 0.0, m.e0 + m.e
        if m.accel > 0.0:
            dist = math.dist(m.start, m.end)
            d, v = m.travelled(t - m.t0)
            s = min(max(d / dist, 0.0), 1.0)
            pos = tuple(a + s * (b - a) for a, b in zip(m.start, m.end))
            vel = tuple((b - a) / dist * v for a, b in zip(m.start, m.end))
            return m, pos, vel, m.e * v / dist, m.e0 + s * m.e
        s = min(max((t - m.t0) / m.duration, 0.0), 1.0)
        pos = tuple(a + s * (b - a) for a, b in zip(m.start, m.end))
        vel = tuple((b - a) / m.duration for a, b in zip(m.start, m.end))
        return m, pos, vel, m.e / m.duration, m.e0 + s * m.e


def plan(moves, square_corner_velocity):
    """Trapezoidal speed profiles with lookahead. Moves with accel 0 (dwells, retracts) keep
    constant speed, and the nozzle stops before and after them."""
    n = len(moves)
    dist = [math.dist(m.start, m.end) for m in moves]
    vc = [d / m.duration if m.accel > 0 else 0.0 for m, d in zip(moves, dist)]
    vj = [0.0] * (n + 1)          # speed limit at the junction into move k
    for k in range(1, n):
        a, b = moves[k - 1], moves[k]
        if a.accel > 0 and b.accel > 0:
            cos_theta = -sum((a1 - a0) * (b1 - b0) for a0, a1, b0, b1
                             in zip(a.start, a.end, b.start, b.end)) / (dist[k - 1] * dist[k])
            if cos_theta < -0.999999:                     # straight on
                vj[k] = min(vc[k - 1], vc[k])
            elif cos_theta < 0.999999:                    # Klipper's junction deviation model
                sin_half = math.sqrt(0.5 * (1.0 - cos_theta))
                v2 = sin_half / (1.0 - sin_half) * square_corner_velocity ** 2 * (2 ** 0.5 - 1)
                vj[k] = min(math.sqrt(v2), vc[k - 1], vc[k])
    vin, vout = [0.0] * n, [0.0] * n
    nxt = 0.0                     # backward: fastest entry that can still slow down in time
    for k in range(n - 1, -1, -1):
        m = moves[k]
        if m.accel <= 0:
            nxt = 0.0
            continue
        vout[k] = min(nxt, vj[k + 1])
        vin[k] = nxt = min(vj[k], vc[k], math.sqrt(vout[k] ** 2 + 2 * m.accel * dist[k]))
    prev = 0.0                    # forward: what speeding up from the previous move allows
    for k, m in enumerate(moves):
        if m.accel <= 0:
            prev = 0.0
            continue
        a, d = m.accel, dist[k]
        m.v0 = min(vin[k], prev)
        m.v1 = prev = min(vout[k], math.sqrt(m.v0 ** 2 + 2 * a * d))
        m.vp = min(vc[k], math.sqrt(a * d + 0.5 * (m.v0 ** 2 + m.v1 ** 2)))
        m.t_acc, m.t_dec = max(0.0, (m.vp - m.v0) / a), max(0.0, (m.vp - m.v1) / a)
        cruise = d - (m.vp ** 2 - m.v0 ** 2) / (2 * a) - (m.vp ** 2 - m.v1 ** 2) / (2 * a)
        m.duration = m.t_acc + m.t_dec + max(0.0, cruise) / m.vp


def parse(text, max_speed_xy=500.0, max_speed_z=20.0, max_speed_e=120.0,
          home=(0.0, 0.0, 0.0), arc_segment=0.5, acceleration=None, max_accel_z=200.0,
          square_corner_velocity=5.0):
    """Parse G-code text into a Program. Speeds in mm/s cap the slicer feedrates per axis.
    acceleration [mm/s2] turns on speed planning until M204 changes it; max_accel_z caps
    moves along Z; square_corner_velocity [mm/s] is the speed of a 90 degree corner."""
    pos = [0.0, 0.0, 0.0]
    e_pos = 0.0
    abs_xyz, abs_e = True, True
    feed = 1500.0 / 60.0                       # mm/s until the first F word
    nozzle_t, bed_t, fan = 0.0, 0.0, 0.0
    layer, layer_z, layer_h = -1, None, 0.0
    moves, warnings, warned = [], [], set()
    acc_print = acc_travel = acceleration or 0.0

    def warn_once(key, msg):
        if key not in warned:
            warned.add(key)
            warnings.append(msg)

    def add(end, de, lineno, feed_mm_s):
        nonlocal layer, layer_z, layer_h
        d = [b - a for a, b in zip(pos, end)]
        dist = math.sqrt(sum(c * c for c in d))
        if dist < 1e-9 and abs(de) < 1e-12:
            return
        # Constant feed along the path, slowed so no single axis exceeds its limit.
        duration = max(
            dist / feed_mm_s if dist > 1e-9 else abs(de) / feed_mm_s,
            math.hypot(d[0], d[1]) / max_speed_xy,
            abs(d[2]) / max_speed_z,
            abs(de) / max_speed_e,
        )
        # a new layer starts at the first extrusion at a higher Z
        if de > 0 and dist > 1e-9 and (layer_z is None or end[2] > layer_z + 1e-6):
            layer_h = end[2] - (layer_z if layer_z is not None else 0.0)
            layer_z = end[2]
            layer += 1
        accel = 0.0
        if acceleration and dist > 1e-9:
            accel = acc_print if de > 0 else acc_travel
            if abs(d[2]) > 1e-9:
                accel = min(accel, max_accel_z * dist / abs(d[2]))
        moves.append(Move(tuple(pos), tuple(end), de, duration, lineno, layer, layer_h,
                          nozzle_t, bed_t, fan, accel=accel))
        pos[:] = end

    for lineno, raw in enumerate(text.splitlines(), start=1):
        line = re.sub(r'\(.*?\)', '', raw.split(';', 1)[0]).split('*', 1)[0].upper()
        words = _WORD.findall(line)
        if not words:
            continue
        if words[0][0] == 'N':                 # line number
            words = words[1:]
            if not words:
                continue
        cmd = words[0][0] + str(int(float(words[0][1])))
        args = {k: float(v) for k, v in words[1:]}

        if cmd in ('G0', 'G1', 'G2', 'G3'):
            if 'F' in args:
                feed = max(args['F'], 1e-3) / 60.0
            target = list(pos)
            for i, ax in enumerate('XYZ'):
                if ax in args:
                    target[i] = args[ax] if abs_xyz else pos[i] + args[ax]
            de = 0.0
            if 'E' in args:
                de = args['E'] - e_pos if abs_e else args['E']
                e_pos = args['E'] if abs_e else e_pos + args['E']
            if cmd in ('G0', 'G1') or not ('I' in args or 'J' in args):
                if cmd in ('G2', 'G3'):
                    warn_once('arcR', f'line {lineno}: arc without I/J treated as a line')
                add(target, de, lineno, feed)
                continue
            # Arc in the XY plane around pos + (I, J), split into short chords.
            cx, cy = pos[0] + args.get('I', 0.0), pos[1] + args.get('J', 0.0)
            r = math.hypot(pos[0] - cx, pos[1] - cy)
            a0 = math.atan2(pos[1] - cy, pos[0] - cx)
            a1 = math.atan2(target[1] - cy, target[0] - cx)
            sweep = a1 - a0
            if cmd == 'G2':                     # clockwise
                sweep = sweep - 2 * math.pi if sweep >= 0 else sweep
            else:
                sweep = sweep + 2 * math.pi if sweep <= 0 else sweep
            n = max(1, int(math.ceil(abs(sweep) * r / arc_segment)))
            z0 = pos[2]
            for k in range(1, n + 1):
                a = a0 + sweep * k / n
                p = [cx + r * math.cos(a), cy + r * math.sin(a), z0 + (target[2] - z0) * k / n]
                if k == n:
                    p = target
                add(p, de / n, lineno, feed)
        elif cmd == 'G4':
            dwell = args.get('P', 0.0) / 1000.0 + args.get('S', 0.0)
            if dwell > 0:
                moves.append(Move(tuple(pos), tuple(pos), 0.0, dwell, lineno, layer, layer_h,
                                  nozzle_t, bed_t, fan))
        elif cmd == 'G28':
            axes = [i for i, ax in enumerate('XYZ') if ax in args] or [0, 1, 2]
            target = list(pos)
            for i in axes:
                target[i] = home[i]
            add(target, 0.0, lineno, 50.0)
        elif cmd == 'G90':
            abs_xyz = abs_e = True
        elif cmd == 'G91':
            abs_xyz = abs_e = False
        elif cmd == 'M82':
            abs_e = True
        elif cmd == 'M83':
            abs_e = False
        elif cmd == 'G92':
            if 'E' in args:
                e_pos = args['E']
            if any(ax in args for ax in 'XYZ'):
                warn_once('G92', f'line {lineno}: G92 X/Y/Z offsets are ignored')
        elif cmd == 'G20':
            raise ValueError(f'line {lineno}: inch units (G20) are not supported')
        elif cmd in ('M104', 'M109'):
            nozzle_t = args.get('S', nozzle_t)
        elif cmd in ('M140', 'M190'):
            bed_t = args.get('S', bed_t)
        elif cmd == 'M106' and args.get('P', 0) <= 1:   # P2/P3: Bambu aux/chamber fans
            fan = min(max(args.get('S', 255.0) / 255.0, 0.0), 1.0)
        elif cmd == 'M107':
            fan = 0.0
        elif cmd == 'M204' and acceleration:
            if 'S' in args:
                acc_print = acc_travel = args['S']
            acc_print, acc_travel = args.get('P', acc_print), args.get('T', acc_travel)

    if acceleration:
        plan(moves, square_corner_velocity)
    return Program(moves, warnings)
