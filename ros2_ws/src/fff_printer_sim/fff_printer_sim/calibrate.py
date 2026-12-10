"""Fit the real-time strip model to a measured cooling curve of one strand on the bed.

    ./run.sh calibrate [measured:=file.csv] [key:=value ...]

The CSV has columns age_s,T_C (time since deposition, strand temperature); '#' lines are
comments. The default is data/vanaei2021_single_filament.csv, one PLA filament measured with a
thermocouple at the conditions of single_strip.gcode. The tool fits bed_contact, the bed
conductance factor of physics.Strip, over the first fit_s seconds. The air is not fitted: the
chamber temperature of that test is unknown. To use a fit, set physics.HOTEND['bed_contact'].

Options: measured, nozzle_temperature (210), bed_temperature (60), ambient_temperature (25),
h_air (10 W/m2K), flow (1.8 mm3/s, sets the melt temperature), filament_mm (1.75),
width_mm (0.45), layer_mm (0.2), fit_s (10), plus any key of physics.PLA or physics.HOTEND.
"""
from pathlib import Path
import sys

import numpy as np

from fff_printer_sim import physics

DATA = Path(__file__).resolve().parents[1] / 'data' / 'vanaei2021_single_filament.csv'


def load_curve(path):
    """(age_s, T_C) arrays of a measured curve, sorted by age; '#' lines are comments."""
    with open(path) as f:
        d = np.genfromtxt((line for line in f if not line.startswith('#')), delimiter=',',
                          names=True)
    order = np.argsort(d['age_s'])
    return d['age_s'][order], d['T_C'][order]


def fit_bed_contact(age, temp, t0, t_bed, t_amb, w, h, h_air, m=physics.PLA, he=physics.HOTEND):
    """bed_contact in 0.01..10 that minimises the RMSE against (age, temp), and that RMSE."""
    def rmse(bc):
        model = physics.strand_on_bed(age, t0, t_bed, t_amb, w, h, h_air, m,
                                      dict(he, bed_contact=bc))
        return float(np.sqrt(np.mean((model - temp) ** 2)))
    best = min(np.geomspace(0.01, 10.0, 241), key=rmse)
    return float(best), rmse(best)


def main(argv=None):
    opt = dict(a.split(':=', 1) for a in (sys.argv[1:] if argv is None else argv) if ':=' in a)
    f = lambda key, default: float(opt.get(key, default))   # noqa: E731
    m = {k: f(k, v) for k, v in physics.PLA.items()}
    he = {k: f(k, v) for k, v in physics.HOTEND.items()}
    path = opt.get('measured', str(DATA))
    age, temp = load_curve(path)
    t_amb, t_bed, h_air = f('ambient_temperature', 25), f('bed_temperature', 60), f('h_air', 10)
    w, h = f('width_mm', 0.45) * 1e-3, f('layer_mm', 0.2) * 1e-3
    t0 = physics.melt_exit_temperature(f('flow', 1.8) * 1e-9, f('nozzle_temperature', 210),
                                       t_amb, f('filament_mm', 1.75) * 1e-3, m, he)
    win = age <= f('fit_s', 10)
    best, err = fit_bed_contact(age[win], temp[win], t0, t_bed, t_amb, w, h, h_air, m, he)
    curve = lambda bc: physics.strand_on_bed(age, t0, t_bed, t_amb, w, h, h_air, m,   # noqa: E731
                                             dict(he, bed_contact=bc))
    now, fit = curve(he['bed_contact']), curve(best)
    print(f'{path}: {len(age)} points, fitting the {win.sum()} up to {f("fit_s", 10):g} s\n'
          f'strand {w * 1e3:.2f} x {h * 1e3:.2f} mm laid at {t0:.1f} C on a {t_bed:g} C bed, '
          f'air {t_amb:g} C, h_air {h_air:g} W/m2K\n\n'
          f'{"age s":>7} {"measured":>9} {"default":>8} {"fitted":>7}')
    for i in np.unique(np.linspace(0, win.sum() - 1, 12).astype(int)):
        print(f'{age[i]:7.2f} {temp[i]:9.1f} {now[i]:8.1f} {fit[i]:7.1f}')
    rms = lambda c: float(np.sqrt(np.mean((c[win] - temp[win]) ** 2)))   # noqa: E731
    print(f'\nRMSE: default bed_contact {he["bed_contact"]:g} -> {rms(now):.1f} K; '
          f'fitted bed_contact {best:.3g} -> {err:.1f} K')


if __name__ == '__main__':
    main()
