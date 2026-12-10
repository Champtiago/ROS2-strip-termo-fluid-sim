import math

import pytest

from fff_printer_sim import gcode

FIL_AREA = math.pi * 1.75 ** 2 / 4


def test_line_timing_flow_and_layers():
    prog = gcode.parse('\n'.join([
        'G28',
        'M104 S215',
        'M106 S127.5',
        'G1 Z0.2 F600',           # 0.2 mm at 10 mm/s
        'G1 X10 E1 F1200',        # 10 mm at 20 mm/s -> 0.5 s, 2 mm/s filament
        'G1 Z0.4',
        'G1 X0 E2',
    ]))
    extr = [m for m in prog.moves if m.e > 0]
    assert [m.layer for m in extr] == [0, 1]
    assert extr[0].layer_height == pytest.approx(0.2)
    assert extr[1].layer_height == pytest.approx(0.2)
    assert extr[0].duration == pytest.approx(0.5)
    assert extr[0].nozzle_temp == 215 and extr[0].fan == pytest.approx(0.5)

    move, pos, vel, e_rate, e_total = prog.sample(extr[0].t0 + 0.25)
    assert pos == pytest.approx((5.0, 0.0, 0.2))
    assert e_total == pytest.approx(0.5)
    assert vel == pytest.approx((20.0, 0.0, 0.0))
    assert e_rate == pytest.approx(2.0)
    assert e_rate * FIL_AREA == pytest.approx(4.81, abs=0.01)   # mm^3/s


def test_feed_edges_mark_extrusion_on_and_off():
    prog = gcode.parse('G1 Z0.2 F600\nG1 X10 E1 F1200\nG1 X20 E2\nG1 Z1 F600\nG1 X0 F6000')
    z_up, line1, line2, lift, travel = prog.moves
    assert prog.feed_edges == pytest.approx([line1.t0, lift.t0])


def test_only_the_part_fan_counts():
    prog = gcode.parse('M106 P2 S255\nG1 X1 E1\nM106 P1 S51\nG1 X2 E2')
    assert [m.fan for m in prog.moves] == pytest.approx([0.0, 0.2])


def test_relative_extrusion_retract_and_end():
    prog = gcode.parse('M83\nG1 X5 E0.5 F600\nG1 E-1 F1800\nG92 E0\nG1 X0 E0.5')
    assert [m.e for m in prog.moves] == pytest.approx([0.5, -1.0, 0.5])
    move, pos, vel, e_rate, e_total = prog.sample(prog.duration + 1.0)
    assert pos == (0.0, 0.0, 0.0) and e_rate == 0.0
    assert e_total == pytest.approx(0.0)   # 0.5 out, 1 back, 0.5 out: net filament fed


def test_axis_speed_limit():
    prog = gcode.parse('G1 Z10 F6000', max_speed_z=5.0)   # asks 100 mm/s, capped at 5
    assert prog.duration == pytest.approx(2.0)


def test_arc_is_split_and_ends_exactly():
    prog = gcode.parse('G1 X10 Y0 F600\nG3 X-10 Y0 I-10 J0 E3')   # half circle, r = 10
    arc = prog.moves[1:]
    assert len(arc) > 10
    assert arc[-1].end == pytest.approx((-10.0, 0.0, 0.0))
    assert sum(m.e for m in arc) == pytest.approx(3.0)
    assert all(abs(math.hypot(m.end[0], m.end[1]) - 10.0) < 1e-6 for m in arc)
    assert max(m.end[1] for m in arc) == pytest.approx(10.0, abs=0.01)   # CCW goes via +Y


def test_acceleration_gives_trapezoids_and_the_flow_follows_the_speed():
    prog = gcode.parse('G1 X10 E1 F1200', acceleration=1000.0)   # 20 mm/s, rest to rest
    m = prog.moves[0]
    assert m.duration == pytest.approx(0.5 + 20.0 / 1000.0)     # v/a lost speeding up + slowing
    _, pos, vel, e_rate, _ = prog.sample(0.01)
    assert pos[0] == pytest.approx(0.5 * 1000.0 * 0.01 ** 2)
    assert vel[0] == pytest.approx(10.0) and e_rate == pytest.approx(1.0)   # half speed, half flow
    _, pos, vel, _, e_total = prog.sample(m.duration)
    assert pos[0] == pytest.approx(10.0) and e_total == pytest.approx(1.0)
    short = gcode.parse('G1 X0.1 F1200', acceleration=1000.0).moves[0]       # never at 20 mm/s
    assert short.vp == pytest.approx(10.0) and short.duration == pytest.approx(0.02)


def test_lookahead_keeps_speed_on_straight_joins_and_slows_for_corners():
    assert gcode.parse('G1 X5 F1200\nG1 X10', acceleration=1000.0).duration == pytest.approx(0.52)
    corner = gcode.parse('G1 X10 F1200\nG1 Y10', acceleration=1000.0, square_corner_velocity=5.0)
    assert corner.moves[0].v1 == pytest.approx(5.0) == corner.moves[1].v0
    reverse = gcode.parse('G1 X10 F1200\nG1 X0', acceleration=1000.0)
    assert reverse.moves[0].v1 == 0.0
    assert gcode.parse('M204 S4000\nG1 X10 F1200', acceleration=1000.0).moves[0].accel == 4000.0
    assert gcode.parse('M204 S4000\nG1 X10 F1200').moves[0].accel == 0.0   # constant speed
