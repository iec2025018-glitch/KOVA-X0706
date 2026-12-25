"""masqiller safety supervisor core: pure Python (no ROS), unit-tested in test/test_safety_core.py.

The same rules as the Teensy firmware core (masqiller_hardware/firmware/teensy_drive/lib/masq_safety), one layer up:
the firmware protects the motors even when the Jetson is gone; this layer stops the robot through swerve_driver's
hard-stop path, limits its speed, and is what the operator sees and resets.

E-STOP IS HARDWARE FIRST (stop category 0): the mushroom's normally-closed contact drops a relay / contactor that breaks
MOTOR power only (VNH5019 VIN, stepper VMOT); a broken wire = E-stop; logic power (Teensy, Jetson, sensors) stays on.
The Teensy only SENSES the loop (pin 21) and reports it (STATUS_HW_ESTOP in the heartbeat). This node and the firmware
latch it and stop commanding; neither ever switches motor power.

Stop causes (any one -> hard stop; `latched` ones need an explicit reset):
  cmd_stale        no /cmd_vel for cmd_timeout (0.25 s)                       auto-clears (state IDLE)
  heartbeat_stale  no board heartbeat for heartbeat_timeout (0.1 s)           auto-clears
  input_stale      battery / current data older than input_timeout            auto-clears
  estop            /estop true, /safety/estop service, dashboard button, board HW E-stop loop      latched
  board_fault      VNH5019 EN/DIAG fault reported by the board (chip thermal shutdown, short)       latched
  overcurrent      per channel: |I| > i_peak for peak_s, or I^2t above i_cont^2 > i2t_max         latched
  overtemp         motor winding / driver junction estimate (first-order I^2 R model) >= t_stop   latched
  battery_stop     sag-filtered loaded cell voltage < v_stop (3.3 V) or below the floor            latched
Speed limits (speed_scale < 1, robot keeps driving): battery < v_limit (3.4 V), temperature >= t_limit.
Warnings only: battery < v_warn (3.5 V), temperature >= t_warn.
Controlled vs immediate: battery_stop and overtemp first ramp the speed to 0 (speed_scale 0, swerve_driver
decelerates at max_accel) and assert the hard stop soft_stop_s later; everything else stops at once.

Board-reported latches (11 Dec 2026, board_faults: true). The drive board latches faults of its own (teensy_drive
safety_core.cpp; the robot's Stage F links the same core) and brakes / disables its outputs itself. It reports them
in every STATE frame, which masqiller_hardware republishes unchanged on the heartbeat ('status' = OR of the board
STATUS bits, '<axis>.flags' = AX_* per axis; masqiller_system.cpp publish_heartbeat); teensy_sim.py fills the same
keys from its board model. These are latched here as well, so the operator sees them and resets them:
  AX_FAULT 0x10 / STATUS_FAULT 0x08          board_fault   (VNH EN/DIAG, Stage F encoder polarity)
  AX_OVERCURRENT 0x40 / STATUS_OVERCURRENT   overcurrent   (board I2t / peak: it may trip before this node's own)
  STATUS_UNDERVOLT 0x04                      battery_stop  (board LV stop)
  STATUS_LATCHED + (STATUS_OVERTEMP or AX_OVERTEMP 0x80)    overtemp (board winding / driver estimate)
  STATUS_LATCHED with none of the above      board_latched (e.g. the board's E-stop latch when this node has none)
STATUS_OVERTEMP / AX_OVERTEMP alone are not latches (they include the t_limit stage). Reset ordering: a board latch
is released only by CLEAR_FAULTS, which the node sends on an accepted (or partial) reset. reset() therefore judges
only this node's own conditions (a board flag never blocks it: that would deadlock), asks for CLEAR_FAULTS
(clear_request) and holds off board-reported latches for board_clear_grace (0.5 s), the time CLEAR_FAULTS needs to reach
the board and the next STATE to come back (only the bits it reported at the reset are masked; a new one latches at
once, and a masked bit leaves the mask as soon as it reads clear). A cause the board still holds after that (its own I2t still above the
re-arm level, chip fault still present, ...) latches again here. Replaces the 11 Dec do_reset retry (CLEAR_FAULTS
first, re-evaluate 0.3 s later) for every board-held cause, board_fault included.
"""
import math

LEVEL_OK, LEVEL_WARN, LEVEL_ERROR = 0, 1, 2
CORNERS = ('front_left', 'front_right', 'rear_left', 'rear_right')
# board STATUS bits and per-axis flags (masqiller_hardware protocol.hpp)
ST_HW_ESTOP, ST_WATCHDOG, ST_UNDERVOLT, ST_FAULT, ST_LATCHED, ST_OVERCURRENT, ST_OVERTEMP, ST_LOWBATT = \
    0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80
AX_FAULT, AX_OVERCURRENT, AX_OVERTEMP = 0x10, 0x40, 0x80

DEFAULTS = dict(
    cmd_timeout=0.25, heartbeat_timeout=0.10, input_timeout=1.0,
    require_heartbeat=True, require_battery=True, require_currents=True,
    # battery (3S LiPo), per cell, on the sag-filtered loaded voltage
    cells=3, v_warn=3.50, v_limit=3.40, v_stop=3.30, v_hyst=0.05, v_confirm_s=0.5,
    r_pack_ohm=0.09, v_filter_tau_s=2.0, v_floor_cell=3.0, v_floor_s=0.3, lv_limit_scale=0.5,
    # over-current per VNH5019 channel
    i_cont_a=0.8, i2t_max=2.0, i_peak_a=5.0, i_peak_s=0.02, i2t_rearm_frac=0.5,
    # thermal (uncalibrated: datasheet / placeholder), first-order: C dT/dt = I^2 R(T) - (T - Ta) / Rth
    ambient_c=25.0,
    motor_r25_ohm=10.0, motor_tempco=0.00393, motor_rth=15.0, motor_cth=15.0,
    motor_t_warn=100.0, motor_t_limit=110.0, motor_t_stop=120.0,
    driver_r25_ohm=0.036, driver_tempco=0.006, driver_rth=40.0, driver_cth=2.0,
    driver_t_warn=110.0, driver_t_limit=125.0, driver_t_stop=140.0,
    ot_limit_scale=0.5,
    soft_stop_s=1.0,            # battery_stop / overtemp: ramp down for this long, then hard stop
    estop_reset_holdoff=0.5,    # a reset is refused this long after the last E-stop request
    board_faults=True,          # latch the board's own reported faults (see the module doc)
    board_clear_grace=0.5,      # s after a reset's CLEAR_FAULTS during which board-reported latches are not re-latched
)


# Per-motor channel profiles (25 Dec codefix, risk suite m2). The keys above (i_cont_a .. motor_r25_ohm) are the
# JGB37-520 values; the sim's motor is the GM37-555PM 1:19 (motor_model variant gm37_555pm_12v_250rpm_enc) since
# 24 Dec. Selected by motor variant (profile_for_variant); an explicit config value still wins in the callers that say
# so (teensy_sim BoardModel cfg=, safety_supervisor only when motor_variant is set).
#   gm37_555 -- ALL ASSUMED, need a 555 bench test (motor on the VNH5019 with the firmware limiter, locked rotor + slope
#   hold currents, winding temperature rise) before the real firmware uses them:
#     i_peak_a 7.0      above the ~6.5 A firmware current limit (limiter, not the peak trip, governs a stall); < the
#                       8.5 A datasheet stall current
#     i_cont_a 3.5      above a legitimate worst-case hold / climb: 25 deg, 16.31 kg: m g r sin 25 / 4 = 0.676 N m ->
#                       I0 + tau / (Ko eta) = 3.19 A (model 2.7 A at the yaml's 14.96 kg). 2.5 x the 1.4 A datasheet
#                       rated current: this I2t is a STALL detector; winding heating is the thermal model's job
#     i2t_max 30        A^2 s above i_cont^2: a stall at the 6.5 A limit trips in 30 / (6.5^2 - 3.5^2) = 1.0 s; re-arm
#                       (half) after 15 / 3.5^2 = 1.2 s at 0 A
#     motor_r25_ohm 1.41  datasheet 12 V / 8.5 A stall (thermal rth / cth stay the 520-can placeholders: pessimistic
#                       for the larger 555 can; a 25 deg hold at 3.2 A reaches motor_t_stop after ~2 min)
MOTOR_PROFILES = {
    'jgb37_520': dict(i_cont_a=0.8, i2t_max=2.0, i_peak_a=5.0, i_peak_s=0.02, motor_r25_ohm=10.0),
    'gm37_555': dict(i_cont_a=3.5, i2t_max=30.0, i_peak_a=7.0, i_peak_s=0.02, motor_r25_ohm=1.41),
}


def profile_for_variant(variant):
    """motor_model variant name -> MOTOR_PROFILES key, or None (unknown / empty: keep the configured values)"""
    v = str(variant or '').strip().lower()
    for key in MOTOR_PROFILES:
        if v.startswith(key):
            return key
    return None


class Battery:
    """Sag-aware staged monitor: v_eff = LP(v + i R) - LP(i) R, i.e. the loaded voltage at the AVERAGE load."""

    def __init__(self, c):
        self.c = c; self.init = False; self.v_oc_f = 0.0; self.i_f = 0.0; self.v_eff = float('nan')
        self.stage = 0; self.pending = 0; self.t_pending = 0.0; self.t_floor = 0.0; self.floor_trip = False

    def step(self, dt, v_pack, i_pack, cells):
        c = self.c; ns = max(int(cells), 1)
        v_oc = v_pack + i_pack * c['r_pack_ohm']
        if not self.init:
            self.v_oc_f, self.i_f, self.init = v_oc, i_pack, True
        a = dt / (c['v_filter_tau_s'] + dt) if dt > 0 else 0.0
        self.v_oc_f += a * (v_oc - self.v_oc_f)
        self.i_f += a * (i_pack - self.i_f)
        self.v_eff = (self.v_oc_f - self.i_f * c['r_pack_ohm']) / ns
        self.t_floor = self.t_floor + dt if v_pack / ns < c['v_floor_cell'] else 0.0
        if self.t_floor >= c['v_floor_s']:
            self.floor_trip = True
        th = (0.0, c['v_warn'], c['v_limit'], c['v_stop'])
        up = max([k for k in (1, 2, 3) if self.v_eff < th[k]] + [0])
        keep = self.stage
        while 0 < keep < 3 and self.v_eff >= th[keep] + c['v_hyst']:
            keep -= 1
        cand = 3 if self.floor_trip else max(up, keep)
        if cand == self.stage:
            self.pending, self.t_pending = self.stage, 0.0
        else:
            self.t_pending = self.t_pending + dt if cand == self.pending else dt
            self.pending = cand
            if self.t_pending >= c['v_confirm_s'] or self.floor_trip:
                self.stage, self.t_pending = cand, 0.0
        return self.stage

    def clear(self):
        c = self.c
        if self.stage < 3:
            return True
        if not (self.v_eff >= c['v_stop'] + c['v_hyst']):
            return False
        self.floor_trip = False; self.t_floor = 0.0
        self.stage = 2 if self.v_eff < c['v_limit'] + c['v_hyst'] else 1 if self.v_eff < c['v_warn'] + c['v_hyst'] else 0
        self.pending, self.t_pending = self.stage, 0.0
        return True


class I2t:
    def __init__(self, c):
        self.c = c; self.e = 0.0; self.t_peak = 0.0; self.trip = False; self.why = ''

    def step(self, dt, i):
        c = self.c; i = abs(i)
        self.e = max(0.0, self.e + (i * i - c['i_cont_a'] ** 2) * dt)
        self.t_peak = self.t_peak + dt if i > c['i_peak_a'] else 0.0
        if not self.trip:
            if self.e > c['i2t_max']:
                self.trip, self.why = True, f"I2t {self.e:.2f} > {c['i2t_max']:.2f} A^2s"
            elif self.t_peak >= c['i_peak_s']:
                self.trip, self.why = True, f"peak {i:.1f} A > {c['i_peak_a']:.1f} A"
        return self.trip

    def clear(self):
        if self.trip and self.e <= self.c['i2t_rearm_frac'] * self.c['i2t_max']:
            self.trip, self.t_peak, self.why = False, 0.0, ''
        return not self.trip


class Thermal:
    def __init__(self, c, pre):
        self.c = c; self.p = pre; self.t = c['ambient_c']

    def step(self, dt, i):
        c, p = self.c, self.p
        r = c[p + 'r25_ohm'] * (1.0 + c[p + 'tempco'] * (self.t - 25.0))
        self.t += dt * (i * i * r - (self.t - c['ambient_c']) / c[p + 'rth']) / c[p + 'cth']
        return self.t


class SafetyCore:
    def __init__(self, **cfg):
        self.c = dict(DEFAULTS); self.c.update({k: v for k, v in cfg.items() if v is not None})
        c = self.c
        self.bat = Battery(c)
        self.i2t = [I2t(c) for _ in range(4)]
        self.tm = [Thermal(c, 'motor_') for _ in range(4)]
        self.td = [Thermal(c, 'driver_') for _ in range(4)]
        self.t_prev = None
        self.t_cmd = None; self.t_hb = None; self.t_bat = None; self.t_cur = None
        self.cmd_nonzero = False
        self.v = float('nan'); self.i_pack = 0.0; self.cells = c['cells']; self.soc = float('nan')
        self.cur = [0.0] * 4
        self.board_status = 0; self.board_flags = [0] * 4
        self.latched = {}            # cause -> detail text
        self.estop_source = ''; self.t_estop_req = None
        self.t_board_grace = None    # until then the board bits reported at the reset are masked (CLEAR_FAULTS in flight)
        self.grace_status = 0; self.grace_flags = [0] * 4
        self.clear_request = False   # set by reset(): the node sends CLEAR_FAULTS (/safety/hw_reset) to the boards
        self.t_soft = None           # when the current soft-stop cause appeared
        self.events = []             # (level, text) for the node to log
        self.out = {}

    # ---------------------------------------------------------------- inputs
    def on_cmd(self, t, vx=0.0, vy=0.0, wz=0.0):
        self.t_cmd = t
        self.cmd_nonzero = max(abs(vx), abs(vy), abs(wz)) > 1e-3

    def on_battery(self, t, v, i_discharge, cells=None, soc=None):
        if v is None or not math.isfinite(v):
            return
        self.t_bat, self.v = t, float(v)
        self.i_pack = float(i_discharge) if i_discharge is not None and math.isfinite(i_discharge) else 0.0
        if cells:
            self.cells = int(cells)
        if soc is not None and math.isfinite(soc):
            self.soc = float(soc)

    def on_currents(self, t, amps):
        if amps is None or len(amps) != 4:
            return
        self.t_cur = t
        self.cur = [abs(float(a)) if math.isfinite(a) else 0.0 for a in amps]

    def on_heartbeat(self, t, status=0, axis_flags=None):
        """status: board STATUS bits (protocol.hpp), axis_flags: 4 wheel AX_* flag bytes (FL FR RL RR)."""
        self.t_hb = t
        self.board_status = int(status)
        if axis_flags is not None and len(axis_flags) == 4:
            self.board_flags = [int(f) for f in axis_flags]
        st, fl = self.board_status, list(self.board_flags)
        if st & ST_HW_ESTOP:                                          # loop open NOW: never held off
            self.estop(t, 'board E-stop loop (hardware button)')
        if self.t_board_grace is not None:
            if t < self.t_board_grace:
                # CLEAR_FAULTS in flight: mask the bits the board reported at the reset (a bit seen clear leaves the
                # mask); anything new latches at once
                self.grace_status &= st
                self.grace_flags = [g & f for g, f in zip(self.grace_flags, fl)]
                st &= ~self.grace_status
                fl = [f & ~g for f, g in zip(fl, self.grace_flags)]
            else:
                self.t_board_grace = None
        for k, f in enumerate(fl):
            if f & AX_FAULT:                                          # AX_FAULT: VNH EN/DIAG low
                self.latch('board_fault', f'{CORNERS[k]}: VNH5019 DIAG fault (thermal shutdown / short)')
        if not self.c['board_faults']:
            return
        if st & ST_FAULT and not any(f & AX_FAULT for f in fl):
            self.latch('board_fault', 'board STATUS_FAULT (VNH DIAG / encoder polarity)')
        oc = [CORNERS[k] for k, f in enumerate(fl) if f & AX_OVERCURRENT]
        if oc or st & ST_OVERCURRENT:
            self.latch('overcurrent', f"board latch: {', '.join(oc) or 'a channel'} over-current (board I2t / peak)")
        if st & ST_UNDERVOLT:
            self.latch('battery_stop', 'board latch: LV stop (STATUS_UNDERVOLT)')
        if st & ST_LATCHED:
            ot = [CORNERS[k] for k, f in enumerate(fl) if f & AX_OVERTEMP]
            if ot or st & ST_OVERTEMP:
                self.latch('overtemp', f"board latch: {', '.join(ot) or 'a channel'} over-temperature")
            explained = (st & (ST_HW_ESTOP | ST_UNDERVOLT | ST_FAULT | ST_OVERCURRENT | ST_OVERTEMP)) or \
                any(f & (AX_FAULT | AX_OVERCURRENT | AX_OVERTEMP) for f in fl)
            if not explained and 'estop' not in self.latched:
                self.latch('board_latched', 'board outputs latched off (STATUS_LATCHED; cause not in STATUS, '
                           'e.g. its E-stop latch): reset sends CLEAR_FAULTS')

    def estop(self, t, source):
        self.t_estop_req = t
        if 'estop' not in self.latched:
            self.estop_source = source
            self.events.append((LEVEL_ERROR, f'E-STOP latched ({source})'))
        self.latched.setdefault('estop', source)

    def latch(self, cause, detail):
        if cause not in self.latched:
            self.events.append((LEVEL_ERROR, f'{cause} latched: {detail}'))
            self.latched[cause] = detail

    def reset(self, t):
        """Explicit reset. Returns (accepted, message). Clears every latched cause whose condition is gone."""
        if not self.latched:
            self.clear_request = True                                 # a latched board alone: CLEAR_FAULTS too
            self.start_grace(t)
            return True, 'nothing latched'
        if self.cmd_nonzero and self.t_cmd is not None and t - self.t_cmd <= self.c['cmd_timeout']:
            return False, 'refused: command the robot to zero first (/cmd_vel is not zero)'
        keep = {}
        if 'estop' in self.latched:
            if self.board_status & 0x01:
                keep['estop'] = 'hardware E-stop loop still open (release the mushroom)'
            elif self.t_estop_req is not None and t - self.t_estop_req < self.c['estop_reset_holdoff']:
                keep['estop'] = 'E-stop requested less than %.1f s ago' % self.c['estop_reset_holdoff']
        # board_fault / board_latched and the board's share of the others: held by the board, released by the
        # CLEAR_FAULTS this reset sends (never a reason to refuse: that would deadlock); re-latched after the grace
        # time if the board still reports them
        if 'overcurrent' in self.latched:
            if not all(ch.clear() for ch in self.i2t):
                keep['overcurrent'] = 'I2t still above the re-arm level, wait for it to decay'
        if 'overtemp' in self.latched:
            hot = [k for k in range(4) if self.tm[k].t >= self.c['motor_t_limit'] or self.td[k].t >= self.c['driver_t_limit']]
            if hot:
                keep['overtemp'] = 'still hot: ' + ', '.join(CORNERS[k] for k in hot)
        if 'battery_stop' in self.latched and not self.bat.clear():
            keep['battery_stop'] = 'battery still below %.2f V/cell' % (self.c['v_stop'] + self.c['v_hyst'])
        cleared = [k for k in self.latched if k not in keep]
        self.latched = {k: v for k, v in self.latched.items() if k in keep}
        if cleared:
            self.clear_request = True
            self.start_grace(t)
        if 'estop' not in self.latched:
            self.estop_source = ''
        msg = ('cleared: ' + ', '.join(cleared) if cleared else 'nothing cleared') + \
              ('; still latched: ' + '; '.join(f'{k} ({v})' for k, v in keep.items()) if keep else '')
        return not keep, msg

    def start_grace(self, t):
        self.t_board_grace = t + self.c['board_clear_grace']
        self.grace_status = self.board_status & ~ST_HW_ESTOP
        self.grace_flags = list(self.board_flags)

    # ---------------------------------------------------------------- step
    def step(self, t):
        c = self.c
        dt = 0.0 if self.t_prev is None else min(max(t - self.t_prev, 0.0), 0.1)
        self.t_prev = t
        age = lambda x: float('inf') if x is None else t - x  # noqa: E731
        stops, limits, warns = [], [], []
        # ---- watchdogs
        cmd_stale = age(self.t_cmd) > c['cmd_timeout']
        hb_stale = c['require_heartbeat'] and age(self.t_hb) > c['heartbeat_timeout']
        bat_stale = c['require_battery'] and age(self.t_bat) > c['input_timeout']
        cur_stale = c['require_currents'] and age(self.t_cur) > c['input_timeout']
        if hb_stale:
            stops.append('heartbeat_stale')
        if bat_stale or cur_stale:
            stops.append('input_stale')
        # ---- currents: I2t, thermal (only integrate fresh data; stale data already stops)
        cur = self.cur if not cur_stale else [0.0] * 4
        for k in range(4):
            if self.i2t[k].step(dt, cur[k]):
                self.latch('overcurrent', f'{CORNERS[k]}: {self.i2t[k].why}')
            tm, td = self.tm[k].step(dt, cur[k]), self.td[k].step(dt, cur[k])
            if tm >= c['motor_t_stop'] or td >= c['driver_t_stop']:
                self.latch('overtemp', f'{CORNERS[k]}: motor {tm:.0f} C, driver {td:.0f} C')
            elif tm >= c['motor_t_limit'] or td >= c['driver_t_limit']:
                limits.append(f'temp {CORNERS[k]}')
            elif tm >= c['motor_t_warn'] or td >= c['driver_t_warn']:
                warns.append(f'temp {CORNERS[k]}')
        # ---- battery
        stage = 0
        if math.isfinite(self.v) and not bat_stale:
            i_tot = self.i_pack
            stage = self.bat.step(dt, self.v, i_tot, self.cells)
            if stage >= 3:
                self.latch('battery_stop', f'{self.bat.v_eff:.3f} V/cell < {c["v_stop"]:.2f}'
                           + (' (floor)' if self.bat.floor_trip else ''))
            elif stage == 2:
                limits.append('battery')
            elif stage == 1:
                warns.append('battery')
        else:
            stage = self.bat.stage
        # ---- decide
        latched = dict(self.latched)
        soft = {'battery_stop', 'overtemp'}
        hard_causes = [k for k in latched if k not in soft] + stops
        soft_causes = [k for k in latched if k in soft]
        if soft_causes and self.t_soft is None:
            self.t_soft = t
        if not soft_causes:
            self.t_soft = None
        scale = 1.0
        if 'battery' in limits:
            scale = min(scale, c['lv_limit_scale'])
        if any(l.startswith('temp') for l in limits):
            scale = min(scale, c['ot_limit_scale'])
        hard = bool(hard_causes) or cmd_stale
        if soft_causes:
            scale = 0.0
            if t - self.t_soft >= c['soft_stop_s']:
                hard = True
        if hard:
            scale = 0.0
        if latched.get('estop') is not None:
            state = 'ESTOP'
        elif latched:
            state = 'FAULT'
        elif stops:
            state = 'STOPPED'
        elif cmd_stale:
            state = 'IDLE'
        elif limits:
            state = 'LIMITED'
        elif warns:
            state = 'WARN'
        else:
            state = 'OK'
        level = LEVEL_ERROR if state in ('ESTOP', 'FAULT', 'STOPPED') else \
            LEVEL_WARN if state in ('LIMITED', 'WARN') else LEVEL_OK
        reasons = [f'{k}: {v}' for k, v in latched.items()] + stops + \
            [f'limit: {x}' for x in limits] + [f'warn: {x}' for x in warns]
        self.out = dict(
            t=round(t, 3), state=state, level=level, hard_stop=hard, speed_scale=round(scale, 3),
            estop=dict(latched='estop' in latched, source=self.estop_source),
            latched=latched, reasons=reasons,
            watchdog=dict(cmd_age=round(min(age(self.t_cmd), 1e6), 3), hb_age=round(min(age(self.t_hb), 1e6), 3),
                          battery_age=round(min(age(self.t_bat), 1e6), 3), current_age=round(min(age(self.t_cur), 1e6), 3),
                          cmd_stale=cmd_stale, heartbeat_stale=bool(hb_stale), input_stale=bool(bat_stale or cur_stale)),
            battery=dict(v=round(self.v, 3) if math.isfinite(self.v) else None, i=round(self.i_pack, 3),
                         cells=self.cells, v_cell=round(self.v / max(self.cells, 1), 3) if math.isfinite(self.v) else None,
                         v_cell_filtered=round(self.bat.v_eff, 3) if math.isfinite(self.bat.v_eff) else None,
                         stage=['ok', 'warn', 'limit', 'stop'][stage],
                         soc=round(self.soc, 4) if math.isfinite(self.soc) else None),
            channels=[dict(name=CORNERS[k], i=round(cur[k], 3), i2t=round(self.i2t[k].e, 3), oc=self.i2t[k].trip,
                           t_motor=round(self.tm[k].t, 2), t_driver=round(self.td[k].t, 2),
                           diag_fault=bool(self.board_flags[k] & 0x10), board_flags=self.board_flags[k])
                      for k in range(4)],
            board_status=self.board_status)
        return self.out
