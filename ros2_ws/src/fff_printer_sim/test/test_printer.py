from pathlib import Path

from fff_printer_sim import printer


def test_profiles_from_slicer_gcode_preset_and_custom_file(tmp_path):
    bambu = tmp_path / 'part.gcode'   # Bambu Studio / Orca config block, A1 mini-like
    bambu.write_text('; filament_diameter: 1.75\n; CONFIG_BLOCK_START\n'
                     '; printable_area = 0x0,180x0,180x180,0x180\n; printable_height = 180\n'
                     '; machine_max_speed_x = 500,200\n; machine_max_speed_y = 400,200\n'
                     '; nozzle_diameter = 0.2\n; filament_colour = #FFFFFF\n'
                     '; default_acceleration = 6000\n; machine_max_acceleration_z = 1500,1500\n'
                     '; CONFIG_BLOCK_END\nG1 X10 Y10 E.5\n')
    p = printer.load(str(bambu))
    assert (p['bed_x'], p['bed_y'], p['bed_z']) == (180, 180, 180)
    assert (p['max_speed_xy'], p['nozzle_diameter']) == (400, 0.2)
    assert p['max_speed_e'] == printer.DEFAULTS['max_speed_e']
    assert (p['acceleration'], p['max_accel_z']) == (6000, 1500)

    preset = tmp_path / 'machine.json'   # slicer preset: values are lists of strings
    preset.write_text('{"printable_area": ["0x0", "350x0", "350x320", "0x320"], '
                      '"machine_max_feedrate_z": ["12", "12"], "printable_height": "325"}')
    p = printer.load(str(preset))
    assert (p['bed_x'], p['bed_y'], p['bed_z'], p['max_speed_z']) == (350, 320, 325, 12)

    custom = tmp_path / 'my.cfg'
    custom.write_text('# bed_x = 999\nbed_x = 220   # mm\nmax_speed_z = 8\n')
    p = printer.load(str(custom))
    assert (p['bed_x'], p['bed_y'], p['max_speed_z']) == (220, 250, 8)

    example = Path(__file__).parents[1] / 'config' / 'printer_example.cfg'
    assert printer.load(str(example)) == printer.DEFAULTS
    assert printer.xacro_args(printer.DEFAULTS) == (
        'bed_x:=0.25 bed_y:=0.25 bed_z:=0.25 v_xy:=5.0 v_z:=0.2 v_e:=1.2')
