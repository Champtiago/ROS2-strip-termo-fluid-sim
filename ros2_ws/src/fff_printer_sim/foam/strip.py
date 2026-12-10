#!/usr/bin/env python3
"""Offline truth solver: OpenFOAM CFD of one deposited FFF strand (layer 2).

    ./run.sh foam [--gcode part.gcode] [--printer my.cfg] [key:=value ...]

Simulates the longest extrusion move of the G-code (default: single_strip.gcode) in the
nozzle frame: the nozzle is fixed and the bed moves under it at the print speed. Two-phase
VoF (compressibleVoF, polymer and air) with energy, Cross-WLF viscosity, a heated bed and a
hot nozzle. The melt enters at the hot-end exit temperature from physics.py.

Writes <out>/strand.csv (shape and temperature vs distance behind the nozzle), reports mass
conservation and compares with the real-time strip model, fitting bed_contact.
measured:=file.csv (columns age_s,T_C, e.g. data/vanaei2021_single_filament.csv) adds the
errors of the CFD and of the model against measured data.

coupled:=true couples the case to the ROS 2 printer through preCICE (./run.sh coupled):
the fffPrecice function object reads the commanded flow, speed and melt temperature from
the cfd_bridge node each time window and sends back the strand at probe_mm. The run then
lasts the whole move instead of the time the strand needs to settle.

Options (key:=value): cells_per_d (6), length_mm (6), np (1, MPI ranks), out
(/ws/foam_runs/strip, replaced on rerun), tip_diameter_mm (2.5 x nozzle), mu_max (1e5 Pa s),
sigma (3.5e-4 N/m), air_mass (100), post_only (false), measured, coupled (false), end_s
(simulated time), window_s (0.02, preCICE time window), probe_mm (0.75 x length_mm), plus
any key of physics.PLA or physics.HOTEND. Run time on a 4-thread laptop: default ~1.5 min; cells_per_d:=8
air_mass:=1 ~2 h.
"""
import csv
import math
import os
import re
import shutil
import string
import subprocess
import sys
from pathlib import Path

import numpy as np

from fff_printer_sim import calibrate, gcode, physics, printer

HERE = Path(__file__).resolve().parent
BUILD = HERE.parents[2] / 'build' / 'fffPrecice'     # /ws/build in the container


class Template(string.Template):
    delimiter = '@'          # OpenFOAM files use $ for their own macros


def case_parameters(opt):
    m = {k: float(opt.get(k, v)) for k, v in physics.PLA.items()}
    he = {k: float(opt.get(k, v)) for k, v in physics.HOTEND.items()}
    gpath = opt.get('gcode', str(HERE.parent / 'gcode' / 'single_strip.gcode'))
    prof = printer.load(opt.get('printer') or gpath)
    prog = gcode.parse(open(gpath).read())
    move = max((mv for mv in prog.moves if mv.e > 0), key=lambda mv: math.dist(mv.start, mv.end))
    length = math.dist(move.start, move.end)                           # mm
    fil, d = prof['filament_diameter'], prof['nozzle_diameter']        # mm
    speed = length / move.duration                                     # mm/s
    flow = move.e / move.duration * math.pi * fil ** 2 / 4             # mm^3/s
    h = move.layer_height or move.end[2]
    t_amb = float(opt.get('ambient_temperature', 25.0))
    t_nozzle = move.nozzle_temp or 210.0
    t_bed = move.bed_temp or t_amb
    t_melt = physics.melt_exit_temperature(flow * 1e-9, t_nozzle, t_amb, fil * 1e-3, m, he)

    # Mesh: dx = D / cells_per_d; the gap (= layer height) is a whole number of cells.
    D, g = d * 1e-3, h * 1e-3
    R, Rout = D / 2, float(opt.get('tip_diameter_mm', 2.5 * d)) * 1e-3 / 2
    dx = D / float(opt.get('cells_per_d', 6))
    kz = max(3, round(g / dx))
    dz = g / kz
    nz = kz + math.ceil(2 * D / dz)                                     # bore 2 D above the tip
    W = Rout + D
    x0, xf, x1 = -(Rout + D), Rout + 2 * D, float(opt.get('length_mm', 6.0)) * 1e-3
    nf = math.ceil((xf - x0) / dx)
    nc = max(1, math.ceil((x1 - xf) / (dx * 4 / math.log(5))))         # dx growing to 5 dx
    v, u_in = speed * 1e-3, flow * 1e-9 / (math.pi * R ** 2)
    coupled = opt.get('coupled', 'false').lower() == 'true'
    end = move.duration if coupled else 1.3 * (x1 / v + 2 * (nz * dz - g) / u_in)
    end = float(opt.get('end_s', end))
    case = Path(opt.get('out', '/ws/foam_runs/strip')).resolve()
    probe = float(opt.get('probe_mm', 0.75 * x1 * 1e3)) * 1e-3
    if not xf < probe < x1:
        sys.exit(f'probe_mm must lie between the nozzle edge and the end of the case '
                 f'({xf * 1e3:.2f} to {x1 * 1e3:.2f} mm)')
    k = 273.15
    mu_max = float(opt.get('mu_max', 1e5))
    temps = np.arange(250.0, 701.0, 5.0)
    mu = np.minimum(physics.zero_shear_viscosity(temps - k, m), mu_max)
    air_mass = float(opt.get('air_mass', 100))
    return {
        'x0': x0, 'x1': x1, 'W': W, 'H': nz * dz, 'Htop': nz * dz + dz, 'g': g, 'R': R,
        'Rout': Rout, 'zInlet': nz * dz - dz / 2, 'nx': nf + nc, 'ny': math.ceil(W / dx),
        'nz': nz, 'gradeX': f'(({(xf - x0) / (x1 - x0):.6f} {nf / (nf + nc):.6f} 1) '
                            f'({(x1 - xf) / (x1 - x0):.6f} {nc / (nf + nc):.6f} 5))',
        'V': v, 'Qhalf': flow * 1e-9 / 2,
        'inletU': ('type fixedValue; value uniform (0 0 0);' if coupled      # set by fffPrecice
                   else f'type flowRateInletVelocity; volumetricFlowRate {flow * 1e-9 / 2:.6g}; '
                        'value uniform (0 0 0);'),
        'functions': (f'precice {{ type fffPrecice; libs ("{BUILD}/libfffPrecice.so"); '
                      f'config "{case}/precice-config.xml"; probeX {probe:.6g}; }}'
                      if coupled else ''),
        'case': case, 'window': float(opt.get('window_s', 0.02)), 'endTime': f'{end:.4g}', 'writeInterval': f'{end / 4:.4g}',
        'TambK': t_amb + k, 'TbedK': t_bed + k, 'TnozzleK': t_nozzle + k, 'TmeltK': t_melt + k,
        'rho': m['density'], 'cp': m['specific_heat'], 'k': m['conductivity'],
        'muTable': '(' + ' '.join(f'({t:g} {u:.6g})' for t, u in zip(temps, mu)) + ')',
        'tauStar': m['cross_tau'] / m['density'], 'crossExp': 1 - m['cross_n'],
        'sigma': float(opt.get('sigma', 3.5e-4)), 'np': int(opt.get('np', 1)),   # 1% of PLA's, see README
        # air_mass x denser air with real rho*Cp and conductivity, see README
        'rhoAir': 1.2 * air_mass, 'cpAir': 1007 / air_mass, 'prAir': 0.7 / air_mass,
        # for post-processing and the summary
        '_m': m, '_he': he, '_speed': speed, '_flow': flow, '_h': h, '_d': d, '_tamb': t_amb,
        '_tbed': t_bed, '_tnozzle': t_nozzle, '_tmelt': t_melt, '_gcode': gpath,
        '_line': move.line, '_coupled': coupled, '_dy': W / math.ceil(W / dx), '_dz': dz,
    }


def render(case, par, folders):
    for f in (HERE / 'template').rglob('*'):
        rel = f.relative_to(HERE / 'template')
        if f.is_file() and rel.parts[0] in folders:
            (case / rel).parent.mkdir(parents=True, exist_ok=True)
            (case / rel).write_text(Template(f.read_text()).substitute(par))


def run(case, *cmd, progress_to=None):
    """Run an OpenFOAM command in the case, log to log.<app>; stop the script on failure."""
    log = case / f'log.{Path(cmd[0] if cmd[0] != "mpirun" else cmd[3]).name}'
    with open(log, 'w') as out:
        proc = subprocess.Popen(cmd, cwd=case, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                text=True)
        shown = 0.0
        for line in proc.stdout:
            out.write(line)
            if progress_to and line.startswith('Time = '):
                t = float(line.split()[2].rstrip('s'))
                if t >= shown:
                    print(f'  t = {t:.4g} / {progress_to:.4g} s', flush=True)
                    shown += progress_to / 20
        if proc.wait():
            sys.exit(f'{" ".join(cmd)} failed, see {log}:\n' + ''.join(open(log).readlines()[-25:]))


def build_adapter():
    """Compile the fffPrecice function object into BUILD (wmake skips it if unchanged)."""
    shutil.copytree(HERE / 'fffPrecice', BUILD / 'src', dirs_exist_ok=True)
    os.environ['FOAM_USER_LIBBIN'] = str(BUILD)
    run(BUILD / 'src', 'wmake', 'libso')


def read_field(path):
    """internalField of an ASCII OpenFOAM field as an (n,) or (n, 3) array."""
    txt = path.read_text()
    m = re.search(r'internalField\s+nonuniform\s+List<\w+>\s*(\d+)\s*\(', txt)
    body = txt[m.end():txt.index('\n)', m.end())]
    return np.array(body.replace('(', ' ').replace(')', ' ').split(), float).reshape(int(m[1]), -1).squeeze()


def strand_profile(case, par):
    """Strand shape and temperature per x column of the latest time, behind the nozzle."""
    last = max((p for p in case.iterdir() if re.fullmatch(r'[0-9.e-]+', p.name) and p.name != '0'),
               key=lambda p: float(p.name))
    c, a, t = (read_field(last / f) for f in ('C', 'alpha.polymer', 'T'))
    dy, dz = par['_dy'], par['_dz']
    xs = np.round(c[:, 0], 9)
    rows = []
    for x in np.unique(xs):
        if x < par['Rout']:
            continue                       # under the nozzle tip
        sel = xs == x
        ai, ti, yi, zi = a[sel], t[sel], np.floor(c[sel, 1] / dy), np.floor(c[sel, 2] / dz)  # centres at (j+1/2)d
        if ai.sum() < 1e-6:
            continue
        width = 2 * dy * max(ai[zi == z].sum() for z in np.unique(zi))
        height = dz * max(ai[yi == y].sum() for y in np.unique(yi))
        centre = (yi == yi.min()) & (ai > 0.5)
        rows.append({'x_mm': x * 1e3, 'age_s': x / par['V'], 'area_mm2': 2 * dy * dz * ai.sum() * 1e6,
                     'width_mm': width * 1e3, 'height_mm': height * 1e3,
                     'T_mean_C': float((ai * ti).sum() / ai.sum()) - 273.15,
                     'T_top_C': float(ti[centre][np.argmax(zi[centre])]) - 273.15 if centre.any()
                     else float('nan')})
    return last.name, rows


def rom_curve(par, ages, w, h, bed_contact):
    """Real-time model: one segment of the CFD strand's section on the bed, same temperatures."""
    return physics.strand_on_bed(ages, par['_tmelt'], par['_tbed'], par['_tamb'], w, h,
                                 10.0, par['_m'], dict(par['_he'], bed_contact=bed_contact))


def main(argv):
    opt = dict(a.split(':=', 1) for a in argv if ':=' in a)
    par = case_parameters(opt)
    case = par['case']
    print(f'strand from {par["_gcode"]} line {par["_line"]}: {par["_speed"]:.1f} mm/s, '
          f'{par["_flow"]:.2f} mm3/s, layer {par["_h"]:.2f} mm, nozzle {par["_d"]:.2f} mm\n'
          f'temperatures: melt {par["_tmelt"]:.1f} C (set {par["_tnozzle"]:.0f}), '
          f'bed {par["_tbed"]:.0f} C, air {par["_tamb"]:.0f} C')
    if opt.get('post_only', 'false').lower() != 'true':
        if case.exists():
            shutil.rmtree(case)
        if par['_coupled']:
            build_adapter()
        render(case, par, ('system', 'constant'))
        print(f'mesh: {par["nx"]} x {par["ny"]} x {par["nz"]} cells before cutting the nozzle')
        run(case, 'blockMesh')
        run(case, 'topoSet', '-dict', 'system/topoSetDict.nozzle')
        run(case, 'subsetMesh', 'fluid', '-patch', 'nozzle', '-overwrite')
        run(case, 'topoSet', '-dict', 'system/topoSetDict.inlet')
        run(case, 'createPatch', '-overwrite')
        render(case, par, ('0',))
        run(case, 'setFields')
        end = float(par['endTime'])
        print(f'solving {end:.3g} s of flow (case {case})')
        if par['_coupled']:
            render(case, par, ('precice-config.xml',))     # last: cfd_bridge waits for it
            print('coupled through preCICE: waiting for the ROS 2 printer (cfd_bridge)')
        if par['np'] > 1:
            run(case, 'decomposePar')
            run(case, 'mpirun', '-np', str(par['np']), 'foamRun', '-parallel', progress_to=end)
            run(case, 'reconstructPar', '-latestTime')
        else:
            run(case, 'foamRun', progress_to=end)
    run(case, 'foamPostProcess', '-func', 'writeCellCentres', '-latestTime')
    time, rows = strand_profile(case, par)
    with open(case / 'strand.csv', 'w', newline='') as f:
        wr = csv.DictWriter(f, fieldnames=list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)

    tail = [r for r in rows if 0.6 <= r['x_mm'] * 1e-3 / par['x1'] <= 0.9]   # clear of the outlet
    if not tail:
        print(f'\nt = {time} s: the strand has not reached {0.6 * par["x1"] * 1e3:.1f} mm behind '
              f'the nozzle yet, so there is nothing to compare (simulate longer)')
        return
    area = np.mean([r['area_mm2'] for r in tail])
    w, h = np.mean([r['width_mm'] for r in tail]), np.mean([r['height_mm'] for r in tail])
    print(f'\nt = {time} s, {len(rows)} columns -> {case / "strand.csv"}\n'
          f'strand section far behind the nozzle: width {w:.3f} mm, height {h:.3f} mm, '
          f'area {area:.4f} mm2 (mass conservation: flow / speed = '
          f'{par["_flow"] / par["_speed"]:.4f} mm2, ratio {area * par["_speed"] / par["_flow"]:.3f})')

    ages = np.array([r['age_s'] for r in rows])
    cfd = np.array([r['T_mean_C'] for r in rows])
    w_rom, h_rom = area / par['_h'] * 1e-3, par['_h'] * 1e-3          # same section, rectangle
    rmse = lambda a, b: float(np.sqrt(np.nanmean((a - b) ** 2)))     # noqa: E731
    base = rom_curve(par, ages, w_rom, h_rom, par['_he']['bed_contact'])
    scales = np.geomspace(0.05, 5, 41)
    best = min(scales, key=lambda s: rmse(rom_curve(par, ages, w_rom, h_rom, s), cfd))
    fit = rom_curve(par, ages, w_rom, h_rom, best)
    print(f'\nmean strand temperature, CFD vs real-time model (physics.Strip):\n'
          f'{"age s":>7} {"x mm":>6} {"CFD mean":>9} {"CFD top":>8} {"model":>7} {"fitted":>7}')
    for i in np.unique(np.linspace(0, len(rows) - 1, 10).astype(int)):
        r = rows[i]
        print(f'{r["age_s"]:7.3f} {r["x_mm"]:6.2f} {r["T_mean_C"]:9.1f} {r["T_top_C"]:8.1f} '
              f'{base[i]:7.1f} {fit[i]:7.1f}')
    print(f'RMSE model {rmse(base, cfd):.1f} K; fitted bed_contact:={best:.3g} gives '
          f'{rmse(fit, cfd):.1f} K. The CFD bed is a perfect isothermal wall, so this fit is '
          f'the ideal-contact limit; the default {par["_he"]["bed_contact"]:g} is fitted to a '
          f'measured strand (./run.sh calibrate)')

    if opt.get('measured'):
        a, tm = calibrate.load_curve(opt['measured'])
        at = lambda key: np.interp(a, ages, [r[key] for r in rows], right=np.nan)   # noqa: E731
        print(f'measured ({opt["measured"]}, {len(a)} points up to {a.max():.3g} s), RMSE:\n'
              f'  CFD mean {rmse(at("T_mean_C"), tm):.1f} K, surface {rmse(at("T_top_C"), tm):.1f} K '
              f'(points within the simulated {ages.max():.2g} s only)\n'
              f'  real-time model: default bed_contact '
              f'{rmse(rom_curve(par, a, w_rom, h_rom, par["_he"]["bed_contact"]), tm):.1f} K, '
              f'CFD-fitted {rmse(rom_curve(par, a, w_rom, h_rom, best), tm):.1f} K')


if __name__ == '__main__':
    main(sys.argv[1:])
