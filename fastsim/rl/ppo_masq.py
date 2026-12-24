#!/usr/bin/env python3
"""PPO (torch, CPU) on the batched masqiller lite envs (rl_envs.py), 24 Dec 2026.

    ~/.venvs/masq_rl/bin/python ppo_masq.py --task slope --hours 8.5 [--resume]
    ~/.venvs/masq_rl/bin/python ppo_masq.py --task slip --baseline-only

Policy input: [obs_t, obs_{t-1}, a_{t-1}] (2-frame stack + last action: lets an MLP see accelerations / its own
command lag, i.e. infer the motor strength / grip it was not told), running mean/std normalised. Gaussian policy,
tanh MLPs (actor 128-128, critic 128-128), GAE, clipped surrogate, KL early stop, return-std reward scaling,
timeout bootstrapping (truncation is not a terminal), lr annealed over the wall-clock budget.

Outputs: small CSV / JSON in fastsim/rl/ (<task>_train.csv, <task>_eval.csv, <task>_summary.json); checkpoints in
~/rl_runs/<task>/ (latest.pt every eval, best.pt, snapshot every 2 h, best_policy.npz = numpy-only actor for a ROS
node). Eval: fixed-seed DR scenario set, deterministic policy, motor classes cycled per env (m330 / m107enc / m555),
one episode per env; the same set scores the zero and heuristic baselines first.
"""
import argparse
import csv
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import rl_envs as R                                         # noqa: E402
import envs as E                                            # noqa: E402

TASK_CFG = {
    'slope': dict(gamma=0.995, n_envs=512, n_steps=64, eval_envs=240),
    'slip': dict(gamma=0.99, n_envs=512, n_steps=64, eval_envs=240),
}


# ------------------------------------------------------------------------------------------------- helpers
class RunningMeanStd:
    def __init__(self, shape=()):
        self.mean = np.zeros(shape); self.var = np.ones(shape); self.count = 1e-4
    def update(self, x):
        bm, bv, bc = x.mean(0), x.var(0), x.shape[0]
        d = bm - self.mean; tot = self.count + bc
        self.mean = self.mean + d * bc / tot
        self.var = (self.var * self.count + bv * bc + d ** 2 * self.count * bc / tot) / tot; self.count = tot
    def state(self):
        return dict(mean=self.mean, var=self.var, count=self.count)
    def load(self, d):
        self.mean, self.var, self.count = np.asarray(d['mean']), np.asarray(d['var']), float(d['count'])


class Stack:
    """[obs_t, obs_{t-1}, a_{t-1}] for a batch env; the history is cleared on episode reset (prev = first frame)."""
    def __init__(self, n, od, na):
        self.cur = np.zeros((n, od), np.float32); self.a = np.zeros((n, na), np.float32)
    def reset(self, obs):
        self.cur = obs.copy(); self.a[:] = 0; return np.concatenate([obs, obs, self.a], 1)
    def final(self, final_obs, a):
        """stacked obs of the last frame of an episode (for timeout bootstrapping)"""
        return np.concatenate([final_obs, self.cur, a.astype(np.float32)], 1)
    def step(self, obs, a, done):
        """obs: env obs after the step (already the reset obs for done envs); a: the action just applied."""
        prev = np.where(done[:, None], obs, self.cur); aa = np.where(done[:, None], 0.0, a).astype(np.float32)
        self.cur = obs.copy(); self.a = aa
        return np.concatenate([obs, prev, aa], 1)


def make_env(task, n, seed, motor_class='mix', auto_reset=True):
    return R.TASKS[task](n_envs=n, randomize=True, seed=seed, motor_class=motor_class, auto_reset=auto_reset)


def build_nets(od, na, torch):
    nn = torch.nn
    def mlp(i, h, o, gain):
        layers, last = [], i
        for k in h:
            l = nn.Linear(last, k); nn.init.orthogonal_(l.weight, math.sqrt(2)); nn.init.zeros_(l.bias)
            layers += [l, nn.Tanh()]; last = k
        l = nn.Linear(last, o); nn.init.orthogonal_(l.weight, gain); nn.init.zeros_(l.bias); layers.append(l)
        return nn.Sequential(*layers)
    class AC(nn.Module):
        def __init__(self):
            super().__init__()
            self.pi = mlp(od, (128, 128), na, 0.01); self.v = mlp(od, (128, 128), 1, 1.0)
            self.log_std = nn.Parameter(torch.full((na,), -0.7))
    return AC()


# ------------------------------------------------------------------------------------------------- evaluation
def evaluate(task, policy, n, seed=12345):
    """policy(env, raw_obs, stacked_obs) -> actions. One episode per env, motor classes cycled. -> dict."""
    env = make_env(task, n, seed, motor_class=list(R.MOTOR_CLASSES), auto_reset=False)
    obs = env.reset(seed=seed); st = Stack(n, obs.shape[1], 3); x = st.reset(obs)
    T = int(round(env.max_time / env.control_dt)) + 2
    alive = np.ones(n, bool); ret = np.zeros(n); succ = np.zeros(n, bool); tip = np.zeros(n, bool)
    length = np.zeros(n, int); metric = np.zeros(n); nonfinite = 0
    for _ in range(T):
        a = np.clip(policy(env, obs, x), -1, 1)
        obs, r, d, info = env.step(a)
        if not np.isfinite(obs).all(): nonfinite += 1; obs = np.nan_to_num(obs)
        ret += np.where(alive, r, 0.0); length += alive
        newly = d & alive
        if newly.any():
            succ[newly] = info['success'][newly]; tip[newly] = info['tipped'][newly]
            if task == 'slope': metric[newly] = obs[newly, 19] / np.cos(obs[newly, 18])     # distance up the board
            else: metric[newly] = np.abs(obs[newly, 18])                                      # final |y|
            alive &= ~d
        x = st.step(obs, a, d)
        if not alive.any(): break
    if alive.any():
        metric[alive] = (obs[alive, 19] / np.cos(obs[alive, 18])) if task == 'slope' else np.abs(obs[alive, 18])
    mid = env.motor_id
    out = dict(ret=float(ret.mean()), success=float(succ.mean()), tipped=float(tip.mean()), metric=float(metric.mean()),
               length=float(length.mean()), nonfinite_steps=nonfinite)
    for c, name in enumerate(R.MOTOR_CLASSES):
        mm = mid == c
        out['ret_' + name] = float(ret[mm].mean()); out['succ_' + name] = float(succ[mm].mean())
        out['metric_' + name] = float(metric[mm].mean())
    if task == 'slope':
        deg = np.degrees(env.angle)
        for lo, hi in ((3, 6), (6, 9), (9, 12)):
            mm = (deg >= lo) & (deg < hi)
            out['succ_%d_%ddeg' % (lo, hi)] = float(succ[mm].mean()) if mm.any() else float('nan')
    return out


# ------------------------------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--task', required=True, choices=sorted(TASK_CFG))
    ap.add_argument('--hours', type=float, default=8.5)
    ap.add_argument('--threads', type=int, default=2)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--resume', action='store_true')
    ap.add_argument('--baseline-only', action='store_true')
    ap.add_argument('--eval-every', type=int, default=20)
    ap.add_argument('--lr', type=float, default=3e-4)
    ap.add_argument('--out', default=HERE)
    ap.add_argument('--ckdir', default=os.path.expanduser('~/rl_runs'))
    args = ap.parse_args()
    import torch
    torch.set_num_threads(args.threads); torch.manual_seed(args.seed)
    cfg = TASK_CFG[args.task]; task = args.task
    ck = os.path.join(args.ckdir, task); os.makedirs(ck, exist_ok=True)
    f_train = os.path.join(args.out, task + '_train.csv'); f_eval = os.path.join(args.out, task + '_eval.csv')
    f_sum = os.path.join(args.out, task + '_summary.json')
    log = lambda *a: print(time.strftime('%H:%M:%S'), *a, flush=True)

    # ---- baselines (same eval set as the policy) ----
    f_base = os.path.join(args.out, task + '_baseline.json')
    if os.path.exists(f_base) and not args.baseline_only:
        base = json.load(open(f_base))
    else:
        t0 = time.time()
        base = dict(zero=evaluate(task, lambda env, o, x: np.zeros((env.N, 3)), cfg['eval_envs']),
                    heuristic=evaluate(task, lambda env, o, x: E.heuristic(env, o), cfg['eval_envs']))
        base['eval_s'] = round(time.time() - t0, 1)
        json.dump(base, open(f_base, 'w'), indent=1)
        log('baseline', json.dumps(base))
    if args.baseline_only: return

    # ---- env + nets ----
    N, T, gamma, lam = cfg['n_envs'], cfg['n_steps'], cfg['gamma'], 0.95
    env = make_env(task, N, args.seed + 1)
    obs = env.reset(); od1 = obs.shape[1]; na = 3; od = 2 * od1 + na
    st = Stack(N, od1, na); x = st.reset(obs)
    ac = build_nets(od, na, torch); opt = torch.optim.Adam(ac.parameters(), lr=args.lr, eps=1e-5)
    orms = RunningMeanStd((od,)); rrms = RunningMeanStd(()); ret_acc = np.zeros(N)
    upd = 0; steps = 0; wall0 = 0.0; best = -1e9; nan_skips = 0; last_snap = 0.0
    if args.resume and os.path.exists(os.path.join(ck, 'latest.pt')):
        d = torch.load(os.path.join(ck, 'latest.pt'), weights_only=False)
        ac.load_state_dict(d['model']); opt.load_state_dict(d['opt']); orms.load(d['orms']); rrms.load(d['rrms'])
        upd, steps, wall0, best, nan_skips = d['upd'], d['steps'], d['wall'], d['best'], d.get('nan_skips', 0)
        last_snap = d.get('last_snap', wall0)
        log('resumed at update %d, %d steps, %.2f h' % (upd, steps, wall0 / 3600))
    tstart = time.time() - wall0
    budget = args.hours * 3600.0

    def norm(z):
        return np.clip((z - orms.mean) / np.sqrt(orms.var + 1e-8), -10, 10).astype(np.float32)

    def save(path, extra=None):
        d = dict(model=ac.state_dict(), opt=opt.state_dict(), orms=orms.state(), rrms=rrms.state(), upd=upd,
                 steps=steps, wall=time.time() - tstart, best=best, nan_skips=nan_skips, last_snap=last_snap,
                 task=task, od=od, obs_dim_env=od1, cfg=cfg, motor_classes=R.MOTOR_CLASSES)
        if extra: d.update(extra)
        torch.save(d, path + '.tmp'); os.replace(path + '.tmp', path)

    def export_npz(path):
        sd = {k: v.detach().numpy() for k, v in ac.pi.state_dict().items()}
        np.savez(path + '.tmp.npz', obs_mean=orms.mean, obs_var=orms.var, log_std=ac.log_std.detach().numpy(),
                 **{'pi_' + k.replace('.', '_'): v for k, v in sd.items()},
                 layout=np.array('input [obs_t(%d), obs_t-1(%d), a_t-1(3)] -> clip((x-mean)/sqrt(var+1e-8),-10,10) -> '
                                 'pi_0 tanh pi_2 tanh pi_4 -> clip(-1,1) -> twist (vx*0.5, vy*0.5, wz*2.0)' % (od1, od1)))
        os.replace(path + '.tmp.npz', path)

    def policy_det(env_, o, xs):
        with torch.no_grad():
            return ac.pi(torch.from_numpy(norm(xs))).numpy()

    new_csv = not (args.resume and os.path.exists(f_train))
    ftr = open(f_train, 'w' if new_csv else 'a', newline=''); wtr = csv.writer(ftr)
    fev = open(f_eval, 'w' if new_csv else 'a', newline=''); wev = None
    if new_csv:
        wtr.writerow(['update', 'env_steps', 'wall_h', 'sps', 'ep_return', 'ep_success', 'ep_tipped', 'ep_len', 'episodes',
                      'pi_loss', 'v_loss', 'entropy', 'approx_kl', 'clipfrac', 'std', 'lr', 'nan_skips'])
    win = dict(ret=[], succ=[], tip=[], len=[]); stats = {}
    buf_x = np.zeros((T, N, od), np.float32); buf_a = np.zeros((T, N, na), np.float32)
    buf_lp = np.zeros((T, N), np.float32); buf_r = np.zeros((T, N), np.float32)
    buf_d = np.zeros((T, N), np.float32); buf_v = np.zeros((T + 1, N), np.float32)
    log('start task=%s N=%d T=%d od=%d budget %.2f h' % (task, N, T, od, args.hours))
    last_eval = None

    while time.time() - tstart < budget:
        frac = min(1.0, (time.time() - tstart) / budget); lr = args.lr * max(0.1, 1.0 - frac)
        for g in opt.param_groups: g['lr'] = lr
        # ---- rollout ----
        for t in range(T):
            orms.update(x); xn = norm(x)
            with torch.no_grad():
                xt = torch.from_numpy(xn); mu = ac.pi(xt); v = ac.v(xt)[:, 0]
                std = torch.exp(ac.log_std); a = mu + std * torch.randn_like(mu)
                lp = (-0.5 * ((a - mu) / std) ** 2 - ac.log_std - 0.5 * math.log(2 * math.pi)).sum(1)
            a_np = a.numpy(); ac_env = np.clip(a_np, -1, 1)
            obs, r, d, info = env.step(ac_env)
            if not np.isfinite(obs).all() or not np.isfinite(r).all():
                stats['nonfinite_obs'] = stats.get('nonfinite_obs', 0) + 1; obs = np.nan_to_num(obs); r = np.nan_to_num(r)
            r = r.astype(np.float64)
            # truncation: bootstrap from the final obs value
            to = info['timeout'] & ~info['tipped'] & d
            if to.any():
                fx = st.final(info['final_obs'], ac_env)[to]
                with torch.no_grad(): vf = ac.v(torch.from_numpy(norm(fx)))[:, 0].numpy()
                r_boot = vf * math.sqrt(rrms.var + 1e-8)
            ret_acc = ret_acc * gamma + r; rrms.update(ret_acc); ret_acc[d] = 0
            rs = r / math.sqrt(rrms.var + 1e-8)
            if to.any(): rs[to] += gamma * r_boot / math.sqrt(rrms.var + 1e-8)
            buf_x[t] = xn; buf_a[t] = a_np; buf_lp[t] = lp.numpy(); buf_v[t] = v.numpy()
            buf_r[t] = np.clip(rs, -50, 50); buf_d[t] = d
            if d.any():
                win['ret'] += list(info['episode_return'][d]); win['succ'] += list(info['success'][d])
                win['tip'] += list(info['tipped'][d]); win['len'] += list(info['episode_length'][d])
            x = st.step(obs, ac_env, d)
        steps += N * T
        orms.update(x)
        with torch.no_grad(): buf_v[T] = ac.v(torch.from_numpy(norm(x)))[:, 0].numpy()
        # ---- GAE ----
        adv = np.zeros((T, N), np.float32); last = np.zeros(N, np.float32)
        for t in reversed(range(T)):
            nd = 1.0 - buf_d[t]
            delta = buf_r[t] + gamma * buf_v[t + 1] * nd - buf_v[t]
            last = delta + gamma * lam * nd * last; adv[t] = last
        retn = adv + buf_v[:T]
        bx = torch.from_numpy(buf_x.reshape(-1, od)); ba = torch.from_numpy(buf_a.reshape(-1, na))
        blp = torch.from_numpy(buf_lp.reshape(-1)); badv = torch.from_numpy(adv.reshape(-1))
        bret = torch.from_numpy(retn.reshape(-1)); bv0 = torch.from_numpy(buf_v[:T].reshape(-1))
        badv = (badv - badv.mean()) / (badv.std() + 1e-8)
        B = N * T; mb = 8192; kls = []; cfs = []; pls = []; vls = []; ents = []; stop = False
        for ep in range(4):
            perm = torch.randperm(B)
            for i in range(0, B, mb):
                j = perm[i:i + mb]
                mu = ac.pi(bx[j]); ls = ac.log_std; std = torch.exp(ls)
                lp = (-0.5 * ((ba[j] - mu) / std) ** 2 - ls - 0.5 * math.log(2 * math.pi)).sum(1)
                ratio = torch.exp(lp - blp[j]); A = badv[j]
                pl = -torch.min(ratio * A, torch.clamp(ratio, 0.8, 1.2) * A).mean()
                v = ac.v(bx[j])[:, 0]
                vc = bv0[j] + torch.clamp(v - bv0[j], -0.2, 0.2)
                vl = 0.5 * torch.max((v - bret[j]) ** 2, (vc - bret[j]) ** 2).mean()
                ent = (ls + 0.5 * math.log(2 * math.pi * math.e)).sum()
                loss = pl + 0.5 * vl - 0.0 * ent
                if not torch.isfinite(loss):
                    nan_skips += 1; continue
                opt.zero_grad(); loss.backward(); torch.nn.utils.clip_grad_norm_(ac.parameters(), 0.5); opt.step()
                with torch.no_grad():
                    ac.log_std.clamp_(-3.0, 0.5)
                    lr_ = lp - blp[j]; kl = ((torch.exp(lr_) - 1) - lr_).mean().item()
                kls.append(kl); cfs.append(((ratio - 1).abs() > 0.2).float().mean().item())
                pls.append(pl.item()); vls.append(vl.item()); ents.append(ent.item())
                if kl > 0.02: stop = True; break
            if stop: break
        upd += 1
        if upd % 10 == 0:
            el = time.time() - tstart; ne = len(win['ret'])
            row = [upd, steps, round(el / 3600, 4), round(steps / max(el, 1), 0),
                   round(float(np.mean(win['ret'])), 3) if ne else '', round(float(np.mean(win['succ'])), 4) if ne else '',
                   round(float(np.mean(win['tip'])), 4) if ne else '', round(float(np.mean(win['len'])), 1) if ne else '', ne,
                   round(float(np.mean(pls)), 5), round(float(np.mean(vls)), 5), round(float(np.mean(ents)), 4),
                   round(float(np.mean(kls)), 5), round(float(np.mean(cfs)), 4), round(float(torch.exp(ac.log_std.detach()).mean()), 4),
                   round(lr, 7), nan_skips]
            wtr.writerow(row); ftr.flush(); win = dict(ret=[], succ=[], tip=[], len=[])
            log('upd %d steps %.1fM ret %s succ %s kl %.4f std %.3f' % (upd, steps / 1e6, row[4], row[5], row[12], row[14]))
        if upd % args.eval_every == 0:
            ev = evaluate(task, policy_det, cfg['eval_envs']); last_eval = ev
            el = time.time() - tstart
            if wev is None:
                wev = csv.writer(fev)
                if new_csv: wev.writerow(['update', 'env_steps', 'wall_h'] + list(ev.keys()))
            wev.writerow([upd, steps, round(el / 3600, 4)] + [round(v, 4) if isinstance(v, float) else v for v in ev.values()]); fev.flush()
            score = ev['ret']
            if score > best:
                best = score; save(os.path.join(ck, 'best.pt'), dict(eval=ev)); export_npz(os.path.join(ck, 'best_policy.npz'))
            if el - last_snap >= 7200:
                last_snap = el; save(os.path.join(ck, 'snap_%dM.pt' % (steps // 1000000)))
            save(os.path.join(ck, 'latest.pt'))
            summ = dict(task=task, updated=time.strftime('%Y-%m-%d %H:%M:%S'), update=upd, env_steps=steps,
                        wall_h=round(el / 3600, 3), budget_h=args.hours, sps=round(steps / max(el, 1)), best_eval_return=best,
                        latest_eval=ev, baseline=base, nan_skips=nan_skips, nonfinite=stats,
                        checkpoints=ck, pid=os.getpid())
            json.dump(summ, open(f_sum + '.tmp', 'w'), indent=1); os.replace(f_sum + '.tmp', f_sum)
            log('EVAL upd %d ret %.3f succ %.3f metric %.3f (heur ret %.3f succ %.3f) best %.3f' % (
                upd, ev['ret'], ev['success'], ev['metric'], base['heuristic']['ret'], base['heuristic']['success'], best))
    save(os.path.join(ck, 'latest.pt')); log('done: budget reached')


if __name__ == '__main__':
    main()
