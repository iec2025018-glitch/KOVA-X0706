from battery_watch_core import BatteryWatch, CRITICAL, LOW, OK, WARN


def run(w, v, secs):
    out = (w.level, False)
    for _ in range(int(secs * 10)):
        out = w.step(v, 0.1)
    return out


def test_levels_and_hysteresis():
    w = BatteryWatch()
    assert run(w, 11.5, 5)[0] == OK
    assert run(w, 10.4, 1)[0] == OK          # short sag ignored
    assert run(w, 11.5, 1)[0] == OK
    assert run(w, 10.4, 4)[0] == WARN        # 3.47 V/cell
    assert run(w, 10.55, 4)[0] == WARN       # inside hysteresis
    assert run(w, 10.8, 1)[0] == OK
    assert run(w, 10.1, 4)[0] == LOW


def test_critical_latches_then_shutdown():
    w = BatteryWatch()
    assert run(w, 9.6, 4) == (CRITICAL, False)
    assert run(w, 12.0, 1)[0] == CRITICAL    # voltage recovers without load: stays
    assert run(w, 9.6, 35) == (CRITICAL, True)
