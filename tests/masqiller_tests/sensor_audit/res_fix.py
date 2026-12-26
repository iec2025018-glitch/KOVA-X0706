import pathlib, shutil, os
B = pathlib.Path.home() / 'swerve_metrics/masqiller_tests/sensor_audit'
def edit(path, pairs):
    p = pathlib.Path(path); s = p.read_text(); shutil.copy2(p, B / (p.name + '.pre'))
    for a, b, n in pairs:
        assert s.count(a) == n, (path, a, s.count(a)); s = s.replace(a, b)
    t = p.with_name('.' + p.name + '.tmp'); t.write_text(s); shutil.copymode(p, t); os.replace(t, p)
D = '<horizontal_fov>1.5184</horizontal_fov><image><width>640</width>'
edit('masqiller_description/urdf/masqiller_gazebo.xacro', [
    (D, D.replace('640', '848'), 1),
    ('        <image><width>640</width><height>480</height><format>R8G8B8</format></image>', '        <image><width>640</width><height>360</height><format>R8G8B8</format></image>', 1)])
edit('masqiller_description/tools/gen.py', [
    (D, D.replace('640', '848'), 1),
    ("a('        <image><width>640</width><height>480</height><format>R8G8B8</format></image>')", "a('        <image><width>640</width><height>360</height><format>R8G8B8</format></image>')", 1)])
edit('masqiller_bringup/config/sensors/realsense_d435i.yaml', [
    ('color_profile: 640,480,30          # sim: 640 x 480 @ 30 Hz', 'color_profile: 640,360,30          # sim: 640 x 360 @ 30 Hz (16:9, 69 x 42 deg)', 1),
    ('depth_module.depth_profile: 640,480,30', 'depth_module.depth_profile: 848,480,30', 1)])
edit('swerve_sim_env/config/masqiller_models/sensor_noise.yaml', [
    ('sim camera 640 px, hfov 87 deg -> f_px = 337.2', 'sim camera 848 px, hfov 87 deg -> f_px = 446.9', 1),
    ('value: 0.00474, unit: 1/m', 'value: 0.00358, unit: 1/m', 1),
    ('(sigma = 4.7 mm @1 m, 19 mm @2 m (spec bound 40 mm), 76 mm @4 m)', '(sigma = 3.6 mm @1 m, 14 mm @2 m (spec bound 40 mm), 57 mm @4 m)', 1),
    ('value: 0.0107, unit: m', 'value: 0.0081, unit: m', 1)])
