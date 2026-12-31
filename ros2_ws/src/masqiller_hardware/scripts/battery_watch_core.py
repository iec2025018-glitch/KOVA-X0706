"""Battery alarm logic (no ROS). Thresholds are per cell and match the Teensy safety core (3.50 / 3.40 / 3.30 V)."""
OK, WARN, LOW, CRITICAL = 0, 1, 2, 3
NAMES = ['OK', 'WARN', 'LOW', 'CRITICAL']


class BatteryWatch:
    def __init__(self, cells=3, warn=3.5, low=3.4, critical=3.3, hyst=0.05, confirm_s=3.0, shutdown_s=30.0):
        self.cells, self.th = cells, (warn, low, critical)
        self.hyst, self.confirm_s, self.shutdown_s = hyst, confirm_s, shutdown_s
        self.level, self._pend, self._t_pend, self._t_crit = OK, OK, 0.0, 0.0

    def step(self, volts, dt):
        """Returns (level, shutdown_due)."""
        cell = volts / self.cells
        raw = sum(cell < t for t in self.th)
        down = sum(cell < t + self.hyst for t in self.th)
        if raw > self.level:
            # the candidate is the lowest level seen during the confirmation window
            self._pend = raw if self._t_pend == 0.0 else min(self._pend, raw)
            self._t_pend += dt
            if self._t_pend >= self.confirm_s:
                self.level, self._t_pend = self._pend, 0.0
        else:
            self._t_pend = 0.0
            if down < self.level and self.level < CRITICAL:  # critical latches until restart
                self.level = down
        self._t_crit = self._t_crit + dt if self.level == CRITICAL else 0.0
        return self.level, self._t_crit >= self.shutdown_s
