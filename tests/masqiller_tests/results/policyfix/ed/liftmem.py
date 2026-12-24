import sys, os, subprocess, tempfile
live = sys.argv[1]; src = open(live).read(); s = src
def rep(old, new):
    global s
    assert s.count(old) == 1, old[:90]; s = s.replace(old, new)
rep("""    width_dwell_s=3.0,                # stationary width gate""", """    lift_mem=True,                    # lift memory (lift_memory): the lift the terrain needed, stored on an odom grid
    lift_mem_res=0.20,                # m cell; while the travel direction is blind (reversing without a rear map, no
    lift_mem_keep_s=900.0,            # map) the stored lift along the corridor applies and the lift is never lowered;
    lift_mem_reach=1.5,               # m beyond the footprint edge. A wheel STUCK with the body low stores H_MAX there
    width_dwell_s=3.0,                # stationary width gate""")
rep("""        R += veg_requirements(P, st.get('veg'))   # vegetation speed governor / motor limit (grass fix, see below)
""", """        R += veg_requirements(P, st.get('veg'))   # vegetation speed governor / motor limit (grass fix, see below)
        blind = (cl.get('seen') is not None and cl['seen'] < P['blind_min_seen']) or not bins
        R += self.lift_memory(R, st, blind)
""")
rep("""    def _out(self, w, h, active, st, flags, reasons, R):
""", '''    def lift_memory(self, R, st, blind):
        """odom-grid memory of the lift the terrain asked for (24 Dec, Yosemite Y3: reversing over the rocks mapped on
        the way out, no rear map -> lift target 0, body on the 90 mm rocks, 4 x stuck / recovery / retry). Records the
        confirmed lift requirements (h_min of step / rough / protrude / ditch) at their odom spot, and H_MAX under the
        footprint when a wheel is STUCK with the body low (proprioceptive latch). Blind (corridor seen < blind_min_seen
        or no map): the stored lifts along the corridor (footprint .. + lift_mem_reach) are requirements again and the
        lift target is held (never lowered while blind). Not blind: only the STUCK latches apply (the map rules)."""
        P = self.P
        pose = st.get('pose_odom', st.get('pose'))
        hd, t = st.get('heading_odom', st.get('heading')), st.get('t')
        if not P.get('lift_mem') or pose is None or hd is None or t is None:
            return []
        mem = self.__dict__.setdefault('hprof', {})
        c, s, res = math.cos(hd), math.sin(hd), P['lift_mem_res']
        key = lambda x, y: (int(round(x / res)), int(round(y / res)))                  # noqa: E731
        for r in R:
            if r.get('h_min', 0.0) > 0.0 and r['kind'] in ('step_up', 'step_down', 'rough', 'protrude', 'ditch'):
                k = key(pose[0] + r['u'] * c, pose[1] + r['u'] * s)
                old = mem.get(k)
                keep = old is not None and (old[2] or t - old[1] < 5.0) and old[0] >= r['h_min']
                mem[k] = old if keep else (r['h_min'], t, False)
        along, across = footprint_extent(P, P.get('travel_body', 0.0), st.get('w', 0.0))
        if st.get('stuck') and st.get('h', 0.0) < H_MAX - 0.01:
            for a in np.arange(-along, along + 1e-9, res):
                mem[key(pose[0] + a * c, pose[1] + a * s)] = (H_MAX, t, True)
        if len(mem) > 4000:
            for k in [k for k, e in mem.items() if t - e[1] > P['lift_mem_keep_s']]:
                del mem[k]
        out = []
        for (i, j), (h, tt, latch) in mem.items():
            if t - tt > P['lift_mem_keep_s'] or not (blind or latch):
                continue
            dx, dy = i * res - pose[0], j * res - pose[1]
            u, v = dx * c + dy * s, -dx * s + dy * c
            if -along - res <= u <= along + P['lift_mem_reach'] and abs(v) <= across + res:
                out.append(dict(u=round(max(0.0, u - along), 3), kind='lift_memory', val=round(h, 3), h_min=h))
        if blind and st.get('h_target') is not None and st['h_target'] > H_MIN:
            out.append(dict(u=0.0, kind='blind_hold', val=st['h_target'], h_min=st['h_target'], no_wait=True))
        return out

    def _out(self, w, h, active, st, flags, reasons, R):
''')
compile(s, live, 'exec')
fd, t = tempfile.mkstemp(dir=os.path.dirname(live)); os.close(fd); open(t, 'w').write(s)
subprocess.run(['chmod', '--reference', live, t], check=True)
if open(live).read() != src: os.remove(t); sys.exit('changed meanwhile')
os.replace(t, live); print('written')
