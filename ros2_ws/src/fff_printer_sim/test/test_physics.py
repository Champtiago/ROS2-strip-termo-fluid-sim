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
    rate = (ph.HOTEND['bed_contact'] * 2 * m['conductivity'] * w / h
            / (m['density'] * m['specific_heat'] * w * h))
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


def test_line_beside_reheats_and_welds_but_not_the_same_bead():
    w, h = 0.45e-3, 0.2e-3
    temps = []
    for side_contact in (1.0, 0.0):
        s = ph.Strip(he=dict(ph.HOTEND, side_contact=side_contact))
        s.add([0, 0, h], [1e-3, 0, h], w, h, 200.0)
        s.add([1e-3, 0, h], [2e-3, 0, h], w, h, 200.0)        # the same bead goes on
        assert s.side[1] == ph.AIR
        s.step(5.0, 25.0, 60.0, h_air=10.0)
        cold = s.T[0]
        s.add([1e-3, w, h], [0, w, h], w, h, 200.0)           # next line, back alongside
        assert s.side[2] == 0
        s.step(0.5, 25.0, 60.0, h_air=10.0)
        temps.append(s.T[0] - cold)
    assert temps[0] > 5.0 > 0.0 > temps[1]                     # reheated only with contact
    s.step(20.0, 25.0, 60.0, h_air=10.0)
    assert np.isnan(s.weld_side()[0]) and 0.0 < s.weld_side()[2] <= 1.0


def test_turns_of_the_same_bead_are_not_a_line_beside():
    w, h = 0.45e-3, 0.2e-3
    s = ph.Strip()
    s.add([0, 0, h], [0.8e-3, 0, h], w, h, 200.0)
    s.add([0.8e-3, 0, h], [0.8e-3, 0.8e-3, h], w, h, 200.0)            # 90 degree corner
    s.add([0.8e-3, 0.8e-3, h], [1.138e-3, 1.525e-3, h], w, h, 200.0)   # 25 degree turn
    assert s.side[1] == s.side[2] == ph.AIR


def test_crossing_line_rests_on_the_line_below():
    w, h = 0.45e-3, 0.2e-3
    s = ph.Strip()
    s.add([0, 0, h], [0.8e-3, 0, h], w, h, 200.0)
    s.add([0.8e-3, 0, h], [1.6e-3, 0, h], w, h, 200.0)
    s.add([0.8e-3, -0.2e-3, 2 * h], [0.8e-3, 0.2e-3, 2 * h], w, h, 200.0)   # across the joint
    assert s.below[2] in (0, 1)                 # 0.4 mm from both midpoints, on both lines


def test_calibration_to_the_measured_filament():
    from fff_printer_sim import calibrate
    age, temp = calibrate.load_curve(calibrate.DATA)
    assert len(age) == 48 and 190 < temp.max() < 210
    fit = age <= 10
    t0 = ph.melt_exit_temperature(1.8e-9, 210, 25, 1.75e-3)
    best, err = calibrate.fit_bed_contact(age[fit], temp[fit], t0, 60.0, 25.0,
                                          0.45e-3, 0.2e-3, 10.0)
    assert best == pytest.approx(ph.HOTEND['bed_contact'], rel=0.05) and err < 6.0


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
    assert par['functions'] == '' and 'flowRateInletVelocity' in par['inletU']
    cpl = strip.case_parameters({'coupled': 'true'})         # whole 60 mm move, fffPrecice on
    assert float(cpl['endTime']) == pytest.approx(3.0)
    assert 'probeX 0.0045;' in cpl['functions'] and 'fixedValue' in cpl['inletU']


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


def test_rod_heats_where_the_source_is_and_hardens_after():
    r = ph.Rod(40, 0.02, 0.4e-3, 25.0)
    near = np.exp(-((np.arange(40) - 30) / 3.0) ** 2)            # heat source around segment 30
    for _ in range(300):
        r.step(0.1, 10 + 300 * near, (10 * 25 + 300 * near * 250) / (10 + 300 * near), 25.0)
    assert r.state()[30] == 2 and r.state()[0] == 0              # liquid at the source, glassy far off
    assert r.T[30] > r.T[25] > r.T[20] > r.T[5]                  # conduction spreads it along the rod
    r.theta[:] = 1.0
    r.step(0.1, 10 + 300 * near, (10 * 25 + 300 * near * 250) / (10 + 300 * near), 25.0)
    assert r.theta[30] == 0.0 and r.theta[0] == pytest.approx(1.0)   # crystals melt only where liquid
    for _ in range(600):
        r.step(0.1, np.full(40, 50.0), np.full(40, 25.0), 25.0)  # cooling jet everywhere
    assert (r.state() == 0).all()                                # all hardened again


def test_rod_uniform_cooling_matches_lumped_solution():
    m = dict(ph.PLA, emissivity=0.0)
    r = ph.Rod(5, 0.01, 0.4e-3, 200.0, m)
    for _ in range(60):                                            # 20 Hz, as in the node
        r.step(0.05, np.full(5, 40.0), np.full(5, 25.0), 25.0)
    tau = m['density'] * m['specific_heat'] * 0.4e-3 / (4 * 40.0)  # rho c d / (4 h)
    assert r.T == pytest.approx(25 + 175 * np.exp(-3.0 / tau), rel=2e-3)   # no flux when uniform
