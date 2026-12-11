#!/usr/bin/env python3
"""Offline tests of mission_bt's no-progress trigger (no ROS graph, no sim): python3 test/test_mission_bt_progress.py

11 Dec mix1 (reconfig_bt/traces): after every extraction (reverse 0.3 m at 0.2 m/s) the cautious resume drove forward
at 0.1 m/s and 'no_progress' fired ~3 s later, because the 4 s window still held the reverse samples and the robot
was back near where it had been 4 s earlier. 5 recoveries -> mission_failed in all four modes.
The node's own methods (send, stuck_check, nav_resume, Resume) run on a stub with a fake clock.
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
import mission_bt as M  # noqa: E402  (imports rclpy / tf2_ros, but creates no node)

DT = 0.1


class Pub:
    def publish(self, _):
        pass


class Stub:
    """the attributes of MissionBT that send / stuck_check / nav_resume / nav_pause / Resume use."""
    def __init__(self):
        self.clock = 0.0
        self.x = 0.0
        self.bb = {}
        self.prog = []
        self.nav_active = False
        self.no_progress_s = 4.0
        self.no_progress_m = 0.04
        self.blocked_s = 0.6
        self.t_blocked = None
        self.cautious_s = 8.0
        self.max_recoveries = 4
        self.backend = 'follow'
        self.pub_cmd = Pub()
        self.events = []
        self.ws = {'states': ['OK'] * 4}

    def t(self):
        return self.clock

    def xy(self):
        return (self.x, 0.0)

    def wheel_states(self):
        return self.ws['states']

    def event(self, kind, data=None):
        self.events.append((round(self.clock, 2), kind, data))

    def policy(self, _):
        pass

    send = M.MissionBT.send
    stop = M.MissionBT.stop
    stuck_check = M.MissionBT.stuck_check
    nav_resume = M.MissionBT.nav_resume
    nav_pause = M.MissionBT.nav_pause


def drive(n, v, secs, move=True, check=True):
    """command v for secs; the body follows (move) or stays (stuck). Returns the first trigger time or None."""
    for _ in range(int(round(secs / DT))):
        n.clock += DT
        if move:
            n.x += v * DT
        n.send(v, 0.0, 0.0)
        if check and n.stuck_check():
            return n.clock
    return None


def extraction_cycle(n, clear_on_resume=True):
    """drive to x 0.2 (navigation), reverse 0.3 m (extraction), Resume, cautious forward at 0.1 m/s for 6 s."""
    n.nav_resume()
    drive(n, 0.2, 1.0)
    n.nav_pause()                                  # StopRobot / Extract: navigation paused
    n.bb['recovering'] = True
    drive(n, -0.2, 1.5, check=False)               # reverse extraction: send() still records samples
    r = M.Resume('resume', n)
    r.bb = n.bb
    saved = list(n.prog)
    r.update()
    n.nav_resume()                                 # Navigate.on_start
    if not clear_on_resume:
        n.prog = saved                             # the pre-fix behaviour: window keeps the reverse samples
    return drive(n, 0.1, 6.0)


def test_resume_after_reverse_no_false_trigger():
    n = Stub()
    t = extraction_cycle(n)
    assert t is None, f'no_progress at {t} s while driving forward at 0.1 m/s: {n.events}'


def test_old_window_triggers():
    """test power: keeping the reverse samples reproduces the mix1 false trigger"""
    n = Stub()
    t = extraction_cycle(n, clear_on_resume=False)
    assert t is not None and any(e[1] == 'stuck' and e[2]['trigger'] == 'no_progress' for e in n.events), n.events


def test_resume_after_config_wait():
    """drive, stop for a config wait (navigation paused, no samples), restart: no trigger while accelerating away"""
    n = Stub()
    n.nav_resume()
    drive(n, 0.2, 3.0)
    n.nav_pause()
    for _ in range(30):                            # 3 s config wait: nothing sent by navigation
        n.clock += DT
    n.nav_resume()
    t = drive(n, 0.1, 5.0)
    assert t is None, n.events


def test_real_no_progress_still_caught():
    """after a resume, wheels driven but the body does not move: no_progress after ~no_progress_s"""
    n = Stub()
    n.nav_resume()
    t0 = n.clock
    t = drive(n, 0.1, 8.0, move=False)
    assert t is not None and t - t0 <= n.no_progress_s + 0.3, (t, n.events)


if __name__ == '__main__':
    fails = 0
    for k, f in sorted(globals().items()):
        if k.startswith('test_') and callable(f):
            try:
                f()
                print(f'PASS {k}')
            except AssertionError as e:
                fails += 1
                print(f'FAIL {k}: {e}')
    sys.exit(1 if fails else 0)
