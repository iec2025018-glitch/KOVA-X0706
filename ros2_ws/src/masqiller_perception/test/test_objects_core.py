from masqiller_perception import objects_core as oc


def obj(name, x, y0=-0.2, y1=0.2, **kw):
    return dict(name=name, x=x, y_min=y0, y_max=y1, **kw)


def test_person_in_lane_stops_but_not_beside_it_or_far():
    assert oc.decide([obj('person', 1.5)], 0.24)[0] == 0.0
    assert oc.decide([obj('dog', 1.0)], 0.24)[0] == 0.0
    assert oc.decide([obj('person', 1.5, 0.8, 1.2)], 0.24)[0] is None
    assert oc.decide([obj('person', 3.0)], 0.24)[0] is None


def test_vehicle_slows_then_stops_and_other_objects_change_nothing():
    assert oc.decide([obj('car', 3.0)], 0.24)[0] == 0.15
    assert oc.decide([obj('car', 1.2)], 0.24)[0] == 0.0
    assert oc.decide([obj('chair', 2.0, top=0.8)], 0.24)[0] is None


def test_unknown_distance_only_stops_when_big_and_centred():
    assert oc.decide([obj('person', None, box_frac_h=0.6, centred=True)], 0.24)[0] == 0.0
    assert oc.decide([obj('person', None, box_frac_h=0.1, centred=True)], 0.24)[0] is None


def test_filter_only_reduces_and_lets_reverse_pass():
    assert oc.filter_twist(0.5, 0.0, 0.2, None) == (0.5, 0.0, 0.2)
    assert oc.filter_twist(0.5, 0.0, 0.2, 0.0) == (0.0, 0.0, 0.0)
    assert oc.filter_twist(-0.3, 0.0, 0.0, 0.0) == (-0.3, 0.0, 0.0)
    vx, vy, wz = oc.filter_twist(0.6, 0.0, 0.4, 0.15)
    assert abs(vx - 0.15) < 1e-9 and abs(wz - 0.1) < 1e-9
    assert oc.filter_twist(0.05, 0.0, 0.0, 0.15)[0] == 0.05


def test_passability_from_size_and_lift():
    half = 0.238
    pipe = dict(name='pipe', x=0.5, y_min=-0.1, y_max=0.1, top=0.025)
    assert oc.decide([pipe], half)[0] is None and pipe['verdict'] == 'roll_over'
    box = dict(name='box', x=0.5, y_min=-0.1, y_max=0.1, top=0.09)
    assert oc.decide([box], half, lift=0.0)[0] == 0.0 and box['verdict'] == 'blocked'
    assert oc.decide([box], half, lift=0.08)[0] is None and box['verdict'] == 'straddle'
    wide = dict(name='pipe', x=0.5, y_min=-0.5, y_max=0.5, top=0.09)
    assert oc.decide([wide], half, lift=0.08)[0] == 0.0


def test_grass_never_stops_and_far_blocked_does_not_stop_yet():
    g = dict(name='grass', x=0.3, y_min=-0.5, y_max=0.5, top=0.3)
    assert oc.decide([g], 0.238)[0] is None and g['verdict'] == 'drive_through'
    c = dict(name='chair', x=2.0, y_min=-0.2, y_max=0.2, top=0.8)
    assert oc.decide([c], 0.238)[0] is None and c['verdict'] == 'blocked'


def test_close_stop_stays_until_backed_off_or_seen_far():
    h = oc.Hold(hold_s=1.5)
    assert h.update(0.0, 'chair', 0.4, 0.0) == 0.0
    assert h.update(None, '', None, 10.0) == 0.0          # out of view up close: still stopped
    h.reversed_by(0.35)
    assert h.update(None, '', None, 11.0) is None
    h = oc.Hold(hold_s=1.5)
    assert h.update(0.0, 'person', 1.8, 0.0) == 0.0
    assert h.update(None, '', None, 1.0) == 0.0           # short flicker
    assert h.update(None, '', None, 2.0) is None          # walked away


def test_level_camera_ground_locate():
    K = [530.5, 0, 320.0, 0, 530.5, 240.0, 0, 0, 1]
    g = oc.ground_locate((300, 100, 340, 240 + 530.5 * 0.42 / 2.0), K, 0.214, 0.42, 480)
    assert abs(g['x'] - 2.214) < 0.01 and not g['clipped'] and g['top'] > 0.9
    assert g['y_min'] < 0 < g['y_max']
    assert oc.ground_locate((0, 10, 50, 200), K, 0.214, 0.42, 480)['x'] is None     # off the ground
    g = oc.ground_locate((300, 300, 340, 480), K, 0.214, 0.42, 480)                # foot below the picture, low thing
    assert g['clipped'] and g['x'] < 1.2 and g['top'] is None


def test_combine():
    assert oc.combine([(None, '', None), (0.0, 'chair', 1.1)]) == (0.0, 'chair', 1.1)
    assert oc.combine([(0.15, 'car', None), (None, '', None)]) == (0.15, 'car', None)
    assert oc.combine([(None, '', None)]) == (None, '', None)
