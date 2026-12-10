import math

import numpy as np
import pytest

from fff_printer_sim import physics as ph


def test_cross_wlf_and_hot_end():
    assert ph.zero_shear_viscosity(210.0) == pytest.approx(2.0e3, rel=0.05)
    rates = np.array([1.0, 100.0, 1e4])
    eta = ph.viscosity(210.0, rates)
    assert np.all(np.diff(eta) < 0)                             # shear thinning
    fil = 1.75e-3
    assert ph.melt_exit_temperature(2e-9, 210, 25, fil) == pytest.approx(210, abs=1)
    assert ph.melt_exit_temperature(15e-9, 210, 25, fil) < 180  # past the flow limit
    p1, p2 = (ph.nozzle_pressure(q, 210.0, 0.4e-3) for q in (2e-9, 8e-9))
    assert 1e5 < p1 < p2 < 4 * p1                               # rises, sublinearly


def test_segment_on_bed_matches_exact_cooling():
    m = dict(ph.PLA, emissivity=0.0, cryst_rate=0.0)
    s = ph.Strip(m)
    w, h = 0.45e-3, 0.2e-3
    s.add([0, 0, h], [1e-3, 0, h], w, h, 200.0)
    for _ in range(10):
        s.step(0.1, 25.0, 60.0, h_air=0.0)
    rate = 2 * m['conductivity'] * w / h / (m['density'] * m['specific_heat'] * w * h)
    assert s.T[0] == pytest.approx(60 + 140 * math.exp(-rate * 1.0), rel=0.02)


def test_new_layer_reheats_and_welds():
    s = ph.Strip()
    w, h = 0.45e-3, 0.2e-3
    s.add([0, 0, h], [1e-3, 0, h], w, h, 200.0)
    s.step(5.0, 25.0, 60.0, h_air=10.0)
    cold = s.T[0]
    s.add([0, 0, 2 * h], [1e-3, 0, 2 * h], w, h, 200.0)
    assert s.below[1] == 0 and s.below[0] == ph.BED
    s.step(0.2, 25.0, 60.0, h_air=10.0)
    assert s.T[0] > cold                                       # reheated from above
    s.step(20.0, 25.0, 60.0, h_air=10.0)
    weld = s.weld()
    assert np.isnan(weld[0]) and 0.0 < weld[1] <= 1.0
    assert 0.0 <= s.crystallinity().max() < 0.4


def test_foam_case_parameters_from_single_strip():
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).parents[1] / 'foam'))
    import strip
    par = strip.case_parameters({})
    assert par['_speed'] == pytest.approx(20.0) and par['_flow'] == pytest.approx(1.80, abs=0.01)
    assert par['g'] / par['_dz'] == pytest.approx(round(par['g'] / par['_dz']))   # gap on cells
    assert par['Qhalf'] == pytest.approx(0.9e-9, rel=0.01)
    assert par['muTable'].count('(') == 92                                       # 91 (T mu) pairs


def test_strand_profile_measures_a_known_section(tmp_path):
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).parents[1] / 'foam'))
    import strip
    d = 0.05e-3                                                  # 10 x 8 cells of 0.05 mm, half strand
    j, k = np.meshgrid(np.arange(10), np.arange(8), indexing='ij')
    c = np.c_[np.full(j.size, 1e-3), (j.ravel() + 0.5) * d, (k.ravel() + 0.5) * d]
    a = ((j.ravel() < 4) & (k.ravel() < 4)).astype(float)       # 0.40 x 0.20 mm (0.20 half width)
    (tmp_path / '1').mkdir()
    for name, v, typ in (('C', c, 'vector'), ('alpha.polymer', a, 'scalar'), ('T', 400 + 0 * a, 'scalar')):
        rows = '\n'.join('(' + ' '.join(map(str, r)) + ')' if typ == 'vector' else str(r) for r in v)
        (tmp_path / '1' / name).write_text(f'internalField nonuniform List<{typ}> {len(v)}\n(\n{rows}\n)\n;\n')
    _, (row,) = strip.strand_profile(tmp_path, {'_dy': d, '_dz': d, 'Rout': 0.5e-3, 'V': 0.02})
    assert row['width_mm'] == pytest.approx(0.40) and row['height_mm'] == pytest.approx(0.20)
    assert row['area_mm2'] == pytest.approx(0.08) and row['T_top_C'] == pytest.approx(126.85)
