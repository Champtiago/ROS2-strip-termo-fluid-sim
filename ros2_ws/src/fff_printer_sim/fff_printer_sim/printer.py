"""Printer profile for the sim: build volume, axis speed caps, acceleration and diameters.

load() reads any of these, and keeps the DEFAULTS for whatever the file does not set:
  - a hand-written `key = value` file with the keys of DEFAULTS (config/printer_example.cfg),
  - G-code sliced by Bambu Studio, OrcaSlicer or PrusaSlicer (they embed their settings),
  - a Bambu Studio / OrcaSlicer preset .json, or the project_settings.config inside a .3mf.
"""
import json
import re

DEFAULTS = {'bed_x': 250.0, 'bed_y': 250.0, 'bed_z': 250.0,                    # mm
            'max_speed_xy': 500.0, 'max_speed_z': 20.0, 'max_speed_e': 120.0,  # mm/s
            'acceleration': 1000.0, 'max_accel_z': 200.0,                       # mm/s2
            'square_corner_velocity': 5.0,                                      # mm/s
            'nozzle_diameter': 0.4, 'filament_diameter': 1.75}                 # mm

# Slicer setting -> our key (Bambu Studio / OrcaSlicer names, then PrusaSlicer names).
ALIASES = {'printable_height': 'bed_z', 'max_print_height': 'bed_z',
           'machine_max_speed_z': 'max_speed_z', 'machine_max_feedrate_z': 'max_speed_z',
           'machine_max_speed_e': 'max_speed_e', 'machine_max_feedrate_e': 'max_speed_e',
           'default_acceleration': 'acceleration',
           'machine_max_acceleration_z': 'max_accel_z'}
XY_SPEEDS = ('machine_max_speed_x', 'machine_max_speed_y',
             'machine_max_feedrate_x', 'machine_max_feedrate_y')
AREAS = ('printable_area', 'bed_shape')
PLAYER_KEYS = ('max_speed_xy', 'max_speed_z', 'max_speed_e', 'acceleration', 'max_accel_z',
               'square_corner_velocity', 'nozzle_diameter', 'filament_diameter')


def _first(path, key, v):
    """'500,200' or ['500', '200'] (normal, silent mode) -> 500.0"""
    s = (v[0] if isinstance(v, list) else str(v).split(',')[0]).strip()
    try:
        return float(s)
    except ValueError:
        raise ValueError(f'{path}: {key} = {v!r} is not a number') from None


def load(path):
    with open(path, errors='replace') as f:
        text = f.read()
    if text.lstrip().startswith('{'):
        raw = json.loads(text)
    else:   # `key = value` lines; sliced G-code has them as `; key = value` comments
        raw = {k: v.strip() for k, v in
               re.findall(r'^;?[ \t]*(\w+)[ \t]*=[ \t]*([^#;\r\n]*)', text, re.M)}
    p = dict(DEFAULTS)
    for key, v in raw.items():
        ours = ALIASES.get(key, key)
        if ours in p and v not in ('', []):
            p[ours] = _first(path, key, v)
    xy = [_first(path, k, raw[k]) for k in XY_SPEEDS if raw.get(k)]
    if xy:
        p['max_speed_xy'] = min(xy)
    area = next((raw[k] for k in AREAS if raw.get(k)), None)
    if area:   # outline corners 'XxY'; the sim's bed is its bounding box
        pts = area if isinstance(area, list) else area.split(',')
        xs, ys = zip(*(map(float, pt.split('x')) for pt in pts))
        p['bed_x'], p['bed_y'] = max(xs) - min(xs), max(ys) - min(ys)
    return p


def xacro_args(p):
    """URDF arguments [m, m/s]. Joint velocity limits are 10x the speed caps (see the URDF)."""
    return ' '.join([f'bed_{a}:={p["bed_" + a] / 1000}' for a in 'xyz'] +
                    [f'v_{a}:={10 * p["max_speed_" + a] / 1000}' for a in ('xy', 'z', 'e')])


def describe(p):
    return (f'printer: bed {p["bed_x"]:g} x {p["bed_y"]:g} x {p["bed_z"]:g} mm, '
            f'max speed xy {p["max_speed_xy"]:g} z {p["max_speed_z"]:g} '
            f'e {p["max_speed_e"]:g} mm/s, acceleration {p["acceleration"]:g} mm/s2 '
            f'(z {p["max_accel_z"]:g}, corners {p["square_corner_velocity"]:g} mm/s), '
            f'nozzle {p["nozzle_diameter"]:g} mm, '
            f'filament {p["filament_diameter"]:g} mm')
