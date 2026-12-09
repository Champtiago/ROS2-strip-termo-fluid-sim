"""G-code -> list of timed straight moves. Plain Python (no ROS) so it is unit-testable.

Supported: G0/G1, G2/G3 (split into chords), G4, G28, G90/G91, M82/M83, G92 (E only),
M104/M109, M140/M190, M106/M107. Everything else is ignored. Units are mm, mm/min feed.
Motion is constant-velocity per move (no acceleration planning): good enough to drive a
thermal model whose time constants are seconds, not milliseconds.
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
        # Times where extrusion switches on or off. The player puts a sample exactly on each,
        # so no setpoint mixes the end of a bead with the travel or lift that follows it.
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
        s = min(max((t - m.t0) / m.duration, 0.0), 1.0)
        pos = tuple(a + s * (b - a) for a, b in zip(m.start, m.end))
        vel = tuple((b - a) / m.duration for a, b in zip(m.start, m.end))
        return m, pos, vel, m.e / m.duration, m.e0 + s * m.e


def parse(text, max_speed_xy=500.0, max_speed_z=20.0, max_speed_e=120.0,
          home=(0.0, 0.0, 0.0), arc_segment=0.5):
    """Parse G-code text into a Program. Speeds in mm/s cap the slicer feedrates per axis."""
    pos = [0.0, 0.0, 0.0]
    e_pos = 0.0
    abs_xyz, abs_e = True, True
    feed = 1500.0 / 60.0                       # mm/s until the first F word
    nozzle_t, bed_t, fan = 0.0, 0.0, 0.0
    layer, layer_z, layer_h = -1, None, 0.0
    moves, warnings, warned = [], [], set()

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
        # A new layer starts at the first extrusion at a higher Z (slicer-agnostic).
        if de > 0 and dist > 1e-9 and (layer_z is None or end[2] > layer_z + 1e-6):
            layer_h = end[2] - (layer_z if layer_z is not None else 0.0)
            layer_z = end[2]
            layer += 1
        moves.append(Move(tuple(pos), tuple(end), de, duration, lineno, layer, layer_h,
                          nozzle_t, bed_t, fan))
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

    return Program(moves, warnings)
