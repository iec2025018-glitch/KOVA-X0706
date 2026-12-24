#!/usr/bin/env python3
"""PPO (torch, CPU) for the multi-task MuJoCo masqiller (tasks_env.MultiTaskEnv), worker processes, 24 Dec 2026.

    python ppo_mt.py --hours 9 --workers 4 --envs 30 [--resume]

Same PPO core as fastsim/rl/ppo_masq.py (policy input [obs_t, obs_t-1, a_t-1], running mean/std normalisation, tanh
MLP actor / critic, GAE, clipped surrogate, KL early stop, return-std reward scaling, timeout bootstrapping), with
* simulation in `--workers` processes (MuJoCo + controller per process; threads only gave 2x because of the GIL);
* 256-256 networks (7 tasks), 14-D actions;
* curriculum: per task level d (tasks_env): every 10 updates, from the last 150 training episodes of that task:
  success > 0.7 -> d + 0.1, < 0.25 -> d - 0.05 (0..1), broadcast to the workers;
* eval every --eval-every updates on the fixed scenario set of tasks_env.evaluate (12 episodes per task at full
  difficulty, 555-weighted motors), split by task over the workers; the scripted Baseline is scored first.
Outputs: fastsim/rl/mt_train.csv, mt_eval.csv, mt_baseline.json, mt_summary.json, stuck_eval.csv (stuck subset);
checkpoints in <root>/rl_runs/mt/ (latest.pt, best.pt, best_policy.npz numpy actor, snap every 2 h).
"""
import argparse
import csv
import json
import math
import multiprocessing as mp
import os
import sys
import time
from collections import deque

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FS = os.path.dirname(HERE)
ROOT = os.path.dirname(FS)
sys.path.insert(0, HERE)


# ------------------------------------------------------------------------------------------------- worker
def np_actor(W):
    ks = sorted({int(k.split('_')[1]) for k in W if k.startswith('pi_') and k.endswith('_weight')})
    def f(x):
        h = np.clip((x - W['obs_mean']) / np.sqrt(W['obs_var'] + 1e-8), -10, 10)
        for j, k in enumerate(ks):
            h = h @ W['pi_%d_weight' % k].T + W['pi_%d_bias' % k]
            if j < len(ks) - 1: h = np.tanh(h)
        return np.clip(h, -1, 1)
    return f


def worker(remote, n, seed, k):
    os.environ.setdefault('OMP_NUM_THREADS', '1'); below_normal()
    import tasks_env as T
    env = T.MultiTaskEnv(n, seed=seed); evals = {}
    while True:
        cmd, arg = remote.recv()
        if cmd == 'reset':
            remote.send(env.reset())
        elif cmd == 'step':
            obs, r, d, info = env.step(arg)
            out = {key: info[key] for key in ('success', 'tipped', 'timeout', 'task', 'motor_id', 'episode_return', 'episode_length')}
            out['final_obs'] = info.get('final_obs')
            remote.send((obs, r, d, out))
        elif cmd == 'levels':
            env.levels.update(arg); remote.send(True)
        elif cmd == 'eval':
            task, npt, sd, W = arg
            if task not in evals:
                mot = (['m555', 'm555', 'm330', 'm555', 'm555', 'm107enc'] * npt)[:npt]
                evals[task] = T.MultiTaskEnv(npt, seed=sd, randomize=True, motor_class=mot, auto_reset=False, fixed=[task])
            e = evals[task]
            if W == 'baseline':
                bl = T.Baseline(e); pol = lambda env_, o: bl(o)
            elif W == 'zero':
                pol = lambda env_, o: np.zeros((env_.N, T.ACT_DIM))
            else:
                act = np_actor(W); st = {'prev': None, 'a': None}
                def pol(env_, o):
                    if st['prev'] is None: st['prev'] = o; st['a'] = np.zeros((env_.N, T.ACT_DIM))
                    a = act(np.concatenate([o, st['prev'], st['a']], 1)); st['prev'] = o; st['a'] = a
                    return a
            res = T.evaluate(pol, npt, seed=sd, tasks=(task,), env=e)
            remote.send(res)
        elif cmd == 'close':
            remote.close(); break


class Vec:
    def __init__(self, nw, n, seed):
        ctx = mp.get_context('spawn'); self.remotes = []; self.procs = []
        for k in range(nw):
            a, b = ctx.Pipe()
            p = ctx.Process(target=worker, args=(b, n, seed + 1000 * k, k), daemon=True); p.start()
            self.remotes.append(a); self.procs.append(p)
        self.nw, self.n = nw, n

    def reset(self):
        for r in self.remotes: r.send(('reset', None))
        return np.concatenate([r.recv() for r in self.remotes])

    def step(self, a):
        for k, r in enumerate(self.remotes): r.send(('step', a[k * self.n:(k + 1) * self.n]))
        res = [r.recv() for r in self.remotes]
        obs = np.concatenate([x[0] for x in res]); rew = np.concatenate([x[1] for x in res]); d = np.concatenate([x[2] for x in res])
        info = {key: np.concatenate([x[3][key] for x in res]) for key in res[0][3] if key != 'final_obs'}
        fo = [x[3]['final_obs'] if x[3]['final_obs'] is not None else x[0] for x in res]
        info['final_obs'] = np.concatenate(fo)
        return obs, rew, d, info

    def levels(self, lv):
        for r in self.remotes: r.send(('levels', lv))
        for r in self.remotes: r.recv()

    def evaluate(self, W, tasks, npt, seed=777):
        out = {}; pending = list(tasks)
        while pending:
            batch = pending[:self.nw]; pending = pending[self.nw:]
            for r, t in zip(self.remotes, batch): r.send(('eval', (t, npt, seed + tasks.index(t), W)))
            for r, t in zip(self.remotes, batch): out[t] = r.recv()
        tot = dict(success=float(np.mean([out[t]['success'] for t in tasks])), ret=float(np.mean([out[t]['ret'] for t in tasks])),
                   tipped=float(np.mean([out[t]['tipped'] for t in tasks])))
        for t in tasks:
            tot['succ_' + t] = out[t]['success']; tot['ret_' + t] = out[t]['ret']
            for mc in ('m555', 'm330', 'm107enc'):
                if 'succ_' + mc in out[t]: tot['%s_%s' % (t, mc)] = out[t]['succ_' + mc]
        for mc in ('m555', 'm330', 'm107enc'):
            v = [out[t]['succ_' + mc] for t in tasks if 'succ_' + mc in out[t]]
            if v: tot['succ_' + mc] = float(np.mean(v))
        for t in tasks:
            for k_, v_ in out[t].items():
                if k_.startswith('ditch_') or k_.endswith('_yos') or k_.endswith('_flat'): tot[k_] = v_
        return tot

    def close(self):
        for r in self.remotes:
            try: r.send(('close', None))
            except Exception: pass


# ------------------------------------------------------------------------------------------------- main
def below_normal():
    """Windows: run at BelowNormal priority (the laptop is shared; child processes inherit it)."""
    if os.name == 'nt':
        try:
            import ctypes; ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(), 0x4000)
        except Exception:
            pass


def rss_of(pid):
    """resident memory of one process in bytes (psutil, or Win32 K32GetProcessMemoryInfo / Linux /proc)."""
    try:
        import psutil
        return psutil.Process(pid).memory_info().rss
    except ImportError:
        pass
    except Exception:
        return 0
    if os.name == 'nt':
        import ctypes
        from ctypes import wintypes

        class PMC(ctypes.Structure):
            _fields_ = [('cb', wintypes.DWORD), ('PageFaultCount', wintypes.DWORD)] + [
                (n, ctypes.c_size_t) for n in ('PeakWorkingSetSize', 'WorkingSetSize', 'QuotaPeakPagedPoolUsage',
                                               'QuotaPagedPoolUsage', 'QuotaPeakNonPagedPoolUsage', 'QuotaNonPagedPoolUsage',
                                               'PagefileUsage', 'PeakPagefileUsage')]
        h = ctypes.windll.kernel32.OpenProcess(0x1000 | 0x0010, False, pid)
        if not h: return 0
        c = PMC(); c.cb = ctypes.sizeof(PMC)
        ok = ctypes.windll.kernel32.K32GetProcessMemoryInfo(h, ctypes.byref(c), c.cb); ctypes.windll.kernel32.CloseHandle(h)
        return int(c.WorkingSetSize) if ok else 0
    try:
        return int(open('/proc/%d/statm' % pid).read().split()[1]) * os.sysconf('SC_PAGE_SIZE')
    except Exception:
        return 0


PIDS = []      # worker PIDs (set by main)


def ram_gb():
    return sum(rss_of(p) for p in [os.getpid()] + PIDS) / 1e9


def guard(path, min_free_gb=40.0, max_ram_gb=6.0):
    """laptop safety (shared Windows laptop): stop if the disk holding the checkpoints has < 40 GB free, or our
    processes (trainer + workers) use > 6 GB RAM. -> reason string or ''"""
    import shutil
    free = shutil.disk_usage(os.path.abspath(path)).free / 1e9
    if free < min_free_gb: return 'disk free %.1f GB < %.0f GB' % (free, min_free_gb)
    r = ram_gb()
    if r > max_ram_gb: return 'RAM %.2f GB > %.1f GB' % (r, max_ram_gb)
    return ''


def pid_alive(pid):
    try:
        import psutil
        return psutil.pid_exists(pid) and 'python' in psutil.Process(pid).name().lower()
    except ImportError:
        if os.name == 'nt':
            import ctypes
            h = ctypes.windll.kernel32.OpenProcess(0x1000, False, pid)
            if not h: return False
            code = ctypes.c_ulong(); ctypes.windll.kernel32.GetExitCodeProcess(h, ctypes.byref(code)); ctypes.windll.kernel32.CloseHandle(h)
            return code.value == 259
        try:
            os.kill(pid, 0); return True
        except OSError:
            return False
    except Exception:
        return False


def single_instance(ck):
    """refuse to start a second trainer on the same checkpoint folder (after a reboot the autostart .bat and a manual
    start could otherwise both run)."""
    lk = os.path.join(ck, 'train.lock')
    try:
        old = int(open(lk).read().split()[0])
        if old != os.getpid() and pid_alive(old):
            print('another trainer (PID %d) is already running on %s: not starting a second one' % (old, ck), flush=True)
            time.sleep(20); sys.exit(0)
    except (OSError, ValueError, IndexError):
        pass
    open(lk, 'w').write('%d %s\n' % (os.getpid(), time.strftime('%Y-%m-%d %H:%M:%S')))


def main():
    below_normal()
    ap = argparse.ArgumentParser()
    ap.add_argument('--hours', type=float, default=9.0); ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--envs', type=int, default=30); ap.add_argument('--steps', type=int, default=128)
    ap.add_argument('--threads', type=int, default=1); ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--lr', type=float, default=3e-4); ap.add_argument('--eval-every', type=int, default=60)
    ap.add_argument('--eval-n', type=int, default=8); ap.add_argument('--resume', action='store_true')
    ap.add_argument('--out', default=os.path.join(FS, 'rl')); ap.add_argument('--ckdir', default=os.path.join(ROOT, 'rl_runs', 'mt'))
    args = ap.parse_args()
    import torch
    sys.path.insert(0, os.path.join(FS, 'rl'))
    from ppo_masq import RunningMeanStd, Stack
    import tasks_env as T
    torch.set_num_threads(args.threads); torch.manual_seed(args.seed)
    os.makedirs(args.ckdir, exist_ok=True); os.makedirs(args.out, exist_ok=True); single_instance(args.ckdir)
    flog = open(os.path.join(args.out, 'mt_log.txt'), 'a')

    def log(*a):        # the on-screen window + fastsim/rl/mt_log.txt (readable remotely)
        line = ' '.join([time.strftime('%H:%M:%S')] + [str(x) for x in a]); print(line, flush=True)
        flog.write(line + '\n'); flog.flush()
    TASKS = list(T.TASKS); ACT = list(T.ACTIVE)          # all one-hot slots / the tasks trained + evaluated tonight
    import hashlib
    CODE = hashlib.sha1(b''.join(open(os.path.join(HERE, f_), 'rb').read() for f_ in ('masq_mj.py', 'tasks_env.py', 'ppo_mt.py'))).hexdigest()[:10]
    log('code version %s, obs %s (%d), active tasks %s' % (CODE, T.OBS_VERSION, T.OBS_DIM, ACT))
    vec = Vec(args.workers, args.envs, args.seed + 1); PIDS[:] = [p.pid for p in vec.procs]
    log('trainer PID %d, worker PIDs %s, RAM %.2f GB' % (os.getpid(), PIDS, ram_gb()))
    f_base = os.path.join(args.out, 'mt_baseline.json')
    if os.path.exists(f_base):
        base = json.load(open(f_base))
    else:
        t0 = time.time(); base = dict(baseline=vec.evaluate('baseline', ACT, args.eval_n), zero=vec.evaluate('zero', ACT, args.eval_n), code=CODE)
        base['eval_s'] = round(time.time() - t0, 1); json.dump(base, open(f_base, 'w'), indent=1)
        log('baselines', json.dumps(base))
    log('scripted baseline success %.2f: %s' % (base['baseline']['success'], '  '.join('%s %.2f' % (t, base['baseline'].get('succ_' + t, float('nan'))) for t in ACT)))

    N = args.workers * args.envs; Tn = args.steps; gamma, lam = 0.995, 0.95; na = T.ACT_DIM
    obs = vec.reset(); od1 = obs.shape[1]; od = 2 * od1 + na
    st = Stack(N, od1, na); x = st.reset(obs)
    nn = torch.nn
    def mlp(i, h, o, gain):
        layers, last = [], i
        for k in h:
            l = nn.Linear(last, k); nn.init.orthogonal_(l.weight, math.sqrt(2)); nn.init.zeros_(l.bias); layers += [l, nn.Tanh()]; last = k
        l = nn.Linear(last, o); nn.init.orthogonal_(l.weight, gain); nn.init.zeros_(l.bias); layers.append(l)
        return nn.Sequential(*layers)
    class AC(nn.Module):
        def __init__(self):
            super().__init__(); self.pi = mlp(od, (256, 256), na, 0.01); self.v = mlp(od, (256, 256), 1, 1.0)
            self.log_std = nn.Parameter(torch.full((na,), -0.7))
    ac = AC(); opt = torch.optim.Adam(ac.parameters(), lr=args.lr, eps=1e-5)
    orms = RunningMeanStd((od,)); rrms = RunningMeanStd(()); ret_acc = np.zeros(N)
    upd = 0; steps = 0; wall0 = 0.0; best = -1e9; last_snap = 0.0
    levels = {t: 0.0 for t in TASKS}; hist = {t: deque(maxlen=150) for t in TASKS}
    ck = args.ckdir
    if args.resume and os.path.exists(os.path.join(ck, 'latest.pt')):
        d = torch.load(os.path.join(ck, 'latest.pt'), weights_only=False)
        ac.load_state_dict(d['model']); opt.load_state_dict(d['opt']); orms.load(d['orms']); rrms.load(d['rrms'])
        upd, steps, wall0, best, last_snap, levels = d['upd'], d['steps'], d['wall'], d['best'], d.get('last_snap', 0.0), d['levels']
        log('resumed at update %d, %.1fM steps' % (upd, steps / 1e6))
    vec.levels(levels)
    tstart = time.time() - wall0; budget = args.hours * 3600.0

    def norm(z): return np.clip((z - orms.mean) / np.sqrt(orms.var + 1e-8), -10, 10).astype(np.float32)

    def save(path, extra=None):
        d = dict(model=ac.state_dict(), opt=opt.state_dict(), orms=orms.state(), rrms=rrms.state(), upd=upd, steps=steps,
                 wall=time.time() - tstart, best=best, last_snap=last_snap, levels=levels, od=od, obs_dim_env=od1, tasks=TASKS)
        if extra: d.update(extra)
        torch.save(d, path + '.tmp'); os.replace(path + '.tmp', path)

    def weights():
        W = {'pi_' + k.replace('.', '_'): v.detach().numpy().copy() for k, v in ac.pi.state_dict().items()}
        W['obs_mean'] = orms.mean.copy(); W['obs_var'] = orms.var.copy(); return W

    def export_npz(path):
        W = weights()
        np.savez(path + '.tmp.npz', log_std=ac.log_std.detach().numpy(), tasks=np.array(TASKS), spec=np.array(T.obs_spec()), contract=np.array(T.contract_json(CODE)),
                 code=np.array(CODE), **W,
                 layout=np.array('input [obs_t(%d), obs_t-1(%d), a_t-1(%d)] -> clip((x-mean)/sqrt(var+1e-8),-10,10) -> pi_0 tanh '
                                 'pi_2 tanh pi_4 -> clip(-1,1) -> tasks_env action (steer x pi/2, wheel x 10 rad/s, lift 0.04+0.04a, '
                                 'width 0.006+0.114a)' % (od1, od1, na)))
        os.replace(path + '.tmp.npz', path)

    f_tr = os.path.join(args.out, 'mt_train.csv'); f_ev = os.path.join(args.out, 'mt_eval.csv'); f_st = os.path.join(args.out, 'stuck_eval.csv')
    new = not (args.resume and os.path.exists(f_tr))
    ftr = open(f_tr, 'w' if new else 'a', newline=''); wtr = csv.writer(ftr)
    if new: wtr.writerow(['update', 'env_steps', 'wall_h', 'sps', 'ep_return', 'ep_success', 'ep_tipped', 'episodes', 'kl', 'std', 'lr']
                         + ['succ_' + t for t in TASKS] + ['level_' + t for t in TASKS])
    fev = open(f_ev, 'w' if new else 'a', newline=''); wev = None
    fst = open(f_st, 'w' if new else 'a', newline=''); wst = csv.writer(fst)
    if new: wst.writerow(['update', 'env_steps', 'wall_h', 'success', 'succ_m555', 'succ_m330', 'succ_m107enc', 'ret', 'level',
                          'baseline_success'])
    buf_x = np.zeros((Tn, N, od), np.float32); buf_a = np.zeros((Tn, N, na), np.float32); buf_lp = np.zeros((Tn, N), np.float32)
    buf_r = np.zeros((Tn, N), np.float32); buf_d = np.zeros((Tn, N), np.float32); buf_v = np.zeros((Tn + 1, N), np.float32)
    win = dict(ret=[], succ=[], tip=[])
    log('start N=%d (%d workers x %d) T=%d od=%d budget %.1f h' % (N, args.workers, args.envs, Tn, od, args.hours))
    try:
        while time.time() - tstart < budget:
            frac = min(1.0, (time.time() - tstart) / budget); lr = args.lr * max(0.3, 1.0 - 0.7 * frac)
            for g in opt.param_groups: g['lr'] = lr
            for t in range(Tn):
                orms.update(x); xn = norm(x)
                with torch.no_grad():
                    xt = torch.from_numpy(xn); mu = ac.pi(xt); v = ac.v(xt)[:, 0]; std = torch.exp(ac.log_std)
                    a = mu + std * torch.randn_like(mu)
                    lp = (-0.5 * ((a - mu) / std) ** 2 - ac.log_std - 0.5 * math.log(2 * math.pi)).sum(1)
                a_np = a.numpy(); ae = np.clip(a_np, -1, 1)
                obs, r, d, info = vec.step(ae)
                if not np.isfinite(obs).all() or not np.isfinite(r).all(): obs = np.nan_to_num(obs); r = np.nan_to_num(r)
                r = r.astype(np.float64)
                to = info['timeout'] & d
                if to.any():
                    fx = st.final(info['final_obs'], ae)[to]
                    with torch.no_grad(): vf = ac.v(torch.from_numpy(norm(fx)))[:, 0].numpy()
                ret_acc = ret_acc * gamma + r; rrms.update(ret_acc); ret_acc[d] = 0
                rs = r / math.sqrt(rrms.var + 1e-8)
                if to.any(): rs[to] += gamma * vf
                buf_x[t] = xn; buf_a[t] = a_np; buf_lp[t] = lp.numpy(); buf_v[t] = v.numpy(); buf_r[t] = np.clip(rs, -50, 50); buf_d[t] = d
                if d.any():
                    win['ret'] += list(info['episode_return'][d]); win['succ'] += list(info['success'][d]); win['tip'] += list(info['tipped'][d])
                    for tk, sc in zip(info['task'][d], info['success'][d]): hist[TASKS[tk]].append(bool(sc))
                x = st.step(obs, ae, d)
            steps += N * Tn; orms.update(x)
            with torch.no_grad(): buf_v[Tn] = ac.v(torch.from_numpy(norm(x)))[:, 0].numpy()
            adv = np.zeros((Tn, N), np.float32); last = np.zeros(N, np.float32)
            for t in reversed(range(Tn)):
                ndn = 1.0 - buf_d[t]; delta = buf_r[t] + gamma * buf_v[t + 1] * ndn - buf_v[t]
                last = delta + gamma * lam * ndn * last; adv[t] = last
            retn = adv + buf_v[:Tn]
            bx = torch.from_numpy(buf_x.reshape(-1, od)); ba = torch.from_numpy(buf_a.reshape(-1, na)); blp = torch.from_numpy(buf_lp.reshape(-1))
            badv = torch.from_numpy(adv.reshape(-1)); bret = torch.from_numpy(retn.reshape(-1)); bv0 = torch.from_numpy(buf_v[:Tn].reshape(-1))
            badv = (badv - badv.mean()) / (badv.std() + 1e-8)
            B = N * Tn; mb = 4096; kls = []; stop = False
            for ep in range(4):
                perm = torch.randperm(B)
                for i in range(0, B, mb):
                    j = perm[i:i + mb]; mu = ac.pi(bx[j]); ls = ac.log_std; std = torch.exp(ls)
                    lp = (-0.5 * ((ba[j] - mu) / std) ** 2 - ls - 0.5 * math.log(2 * math.pi)).sum(1)
                    ratio = torch.exp(lp - blp[j]); A = badv[j]
                    pl = -torch.min(ratio * A, torch.clamp(ratio, 0.8, 1.2) * A).mean()
                    vv = ac.v(bx[j])[:, 0]; vc = bv0[j] + torch.clamp(vv - bv0[j], -0.2, 0.2)
                    vl = 0.5 * torch.max((vv - bret[j]) ** 2, (vc - bret[j]) ** 2).mean()
                    loss = pl + 0.5 * vl
                    if not torch.isfinite(loss): continue
                    opt.zero_grad(); loss.backward(); nn.utils.clip_grad_norm_(ac.parameters(), 0.5); opt.step()
                    with torch.no_grad():
                        ac.log_std.clamp_(-2.5, 0.0); lr_ = lp - blp[j]; kl = ((torch.exp(lr_) - 1) - lr_).mean().item()
                    kls.append(kl)
                    if kl > 0.02: stop = True; break
                if stop: break
            upd += 1
            if upd % 10 == 0:
                for t in ACT:
                    h = hist[t]
                    if len(h) >= 40:
                        sr = float(np.mean(h))
                        if sr > 0.7: levels[t] = min(1.0, levels[t] + 0.1); h.clear()
                        elif sr < 0.25: levels[t] = max(0.0, levels[t] - 0.05); h.clear()
                vec.levels(levels); save(os.path.join(ck, 'latest.pt'))          # resume point every 10 updates
                why = guard(ck)
                if why:
                    log('!! SAFETY STOP: %s -- checkpoint saved, training stopped (resume with --resume)' % why); break
                el = time.time() - tstart; ne = len(win['ret'])
                row = [upd, steps, round(el / 3600, 4), round(steps / max(el, 1)), round(float(np.mean(win['ret'])), 3) if ne else '',
                       round(float(np.mean(win['succ'])), 4) if ne else '', round(float(np.mean(win['tip'])), 4) if ne else '', ne,
                       round(float(np.mean(kls)), 5) if kls else '', round(float(torch.exp(ac.log_std.detach()).mean()), 4), round(lr, 7)] + \
                      [round(float(np.mean(hist[t])), 3) if len(hist[t]) else '' for t in TASKS] + [round(levels[t], 2) for t in TASKS]
                wtr.writerow(row); ftr.flush(); win = dict(ret=[], succ=[], tip=[])
                log('update %d | %.2fM steps | %d steps/s | episode return %s | success %s | RAM %.1f GB | elapsed %.2f h of %.1f h'
                    % (upd, steps / 1e6, row[3], row[4], row[5], ram_gb(), el / 3600, args.hours))
                log('    per task success: ' + '  '.join('%s %s' % (t, row[11 + k]) for k, t in enumerate(TASKS)))
                log('    curriculum level: ' + '  '.join('%s %.1f' % (t, levels[t]) for t in TASKS))
            if upd % args.eval_every == 0:
                t0 = time.time(); ev = vec.evaluate(weights(), ACT, args.eval_n); el = time.time() - tstart
                if wev is None:
                    wev = csv.writer(fev)
                    main.ev_keys = list(ev.keys())
                    if new: wev.writerow(['update', 'env_steps', 'wall_h'] + main.ev_keys + ['level_' + t for t in TASKS] + ['code'])
                if not hasattr(main, 'ev_keys'): main.ev_keys = list(ev.keys())
                wev.writerow([upd, steps, round(el / 3600, 4)] + [round(ev.get(k_, float('nan')), 4) for k_ in main.ev_keys] + [levels[t] for t in TASKS] + [CODE]); fev.flush()
                wst.writerow([upd, steps, round(el / 3600, 4), ev['succ_stuck'], ev.get('stuck_m555', ''), ev.get('stuck_m330', ''),
                              ev.get('stuck_m107enc', ''), round(ev['ret_stuck'], 3), levels['stuck'], base['baseline']['succ_stuck']]); fst.flush()
                score = float(np.mean([ev['succ_' + t] for t in ACT])) + 0.001 * ev['ret']
                if score > best:
                    best = score; save(os.path.join(ck, 'best.pt'), dict(eval=ev)); export_npz(os.path.join(ck, 'best_policy.npz'))
                if el - last_snap >= 7200: last_snap = el; save(os.path.join(ck, 'snap_%dM.pt' % (steps // 1000000)))
                save(os.path.join(ck, 'latest.pt')); export_npz(os.path.join(ck, 'latest_policy.npz'))
                summ = dict(updated=time.strftime('%Y-%m-%d %H:%M:%S'), update=upd, env_steps=steps, wall_h=round(el / 3600, 3),
                            budget_h=args.hours, sps=round(steps / max(el, 1)), best_score=best, latest_eval=ev, levels=levels,
                            baseline=base, checkpoints=ck, pid=os.getpid(), eval_s=round(time.time() - t0, 1), code=CODE,
                            obs_version=T.OBS_VERSION, active_tasks=ACT)
                json.dump(summ, open(os.path.join(args.out, 'mt_summary.json.tmp'), 'w'), indent=1)
                os.replace(os.path.join(args.out, 'mt_summary.json.tmp'), os.path.join(args.out, 'mt_summary.json'))
                log('==== EVAL update %d: success %.2f (scripted baseline %.2f), best score %.3f, %.0f s' % (
                    upd, ev['success'], base['baseline']['success'], best, time.time() - t0))
                log('     RL       : ' + '  '.join('%s %.2f' % (t, ev['succ_' + t]) for t in ACT))
                log('     baseline : ' + '  '.join('%s %.2f' % (t, base['baseline'].get('succ_' + t, float('nan'))) for t in ACT))
                log('     Yosemite ground (RL): ' + '  '.join('%s %.2f' % (t, ev['succ_%s_yos' % t]) for t in T.YOS_TASKS if 'succ_%s_yos' % t in ev))
                log('     widest ditch crossed (555): RL %.0f mm, baseline %.0f mm' % (1000 * ev.get('ditch_max_w_m555', 0),
                    1000 * base['baseline'].get('ditch_max_w_m555', 0)))
        save(os.path.join(ck, 'latest.pt')); log('done: budget reached')
    finally:
        vec.close()


if __name__ == '__main__':
    main()
