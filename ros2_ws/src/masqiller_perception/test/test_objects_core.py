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
    assert oc.decide([obj('chair', 0.5)], 0.24)[0] is None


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
