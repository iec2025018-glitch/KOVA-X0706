"""camfix: small MLP terrain classifier on the patch features (+ optional 3x3 neighbourhood context), torch CPU.
Run with ~/.venvs/masq_rl/bin/python. Same location split as train.py (frame split flag). Saves numpy weights
(data/mlp_<tag>.npz) that the node evaluates with plain numpy (no torch on the robot).

  python train_mlp.py [--ctx] [--depth] [--epochs 30] [--tag x] [--save]
"""
import argparse
import json
import pathlib

import numpy as np
import torch
import torch.nn as nn

HERE = pathlib.Path(__file__).resolve().parent
NAMES = ["dry_meadow", "wet_marsh", "granite", "sand_bank", "forest_duff", "dirt_trail", "asphalt", "riverbed"]
NC = 8


def context(X, frame, aug, row, col):
    """mean of the 3x3 patch neighbourhood (same frame + aug copy), for every patch"""
    out = np.zeros_like(X)
    key = frame.astype(np.int64) * 4 + aug
    for k in np.unique(key):
        s = np.flatnonzero(key == k)
        R, C = row[s].max() + 1, col[s].max() + 1
        G = np.zeros((R, C, X.shape[1]), np.float32)
        M = np.zeros((R, C), np.float32)
        G[row[s], col[s]] = X[s]
        M[row[s], col[s]] = 1
        Gp = np.pad(G, ((1, 1), (1, 1), (0, 0)))
        Mp = np.pad(M, 1)
        acc = sum(Gp[1 + di:1 + di + R, 1 + dj:1 + dj + C] for di in (-1, 0, 1) for dj in (-1, 0, 1))
        cnt = sum(Mp[1 + di:1 + di + R, 1 + dj:1 + dj + C] for di in (-1, 0, 1) for dj in (-1, 0, 1))
        out[s] = (acc / np.maximum(cnt, 1)[..., None])[row[s], col[s]]
    return out


def report(y, p):
    cm = np.zeros((NC, NC), int)
    np.add.at(cm, (y, p), 1)
    prec = np.diag(cm) / np.maximum(cm.sum(0), 1)
    rec = np.diag(cm) / np.maximum(cm.sum(1), 1)
    return dict(acc=float(np.trace(cm) / cm.sum()), bal=float(rec.mean()), prec=prec.round(3).tolist(),
                rec=rec.round(3).tolist(), cm=cm.tolist())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ctx', action='store_true')
    ap.add_argument('--depth', action='store_true')
    ap.add_argument('--epochs', type=int, default=30)
    ap.add_argument('--hidden', type=int, default=64)
    ap.add_argument('--tag', default='')
    ap.add_argument('--save', action='store_true')
    a = ap.parse_args()
    torch.set_num_threads(4)
    torch.manual_seed(0)
    d = dict(np.load(HERE / 'data' / 'grid_yos.npz'))
    X = d['X'][:, :42 if a.depth else 39].astype(np.float32)
    if a.ctx:
        X = np.concatenate([X, context(X, d['frame'], d['aug'], d['row'], d['col'])], 1)
    y = d['y'].astype(int)
    lab = y < 255
    te = d['split'].astype(bool)
    tr = lab & ~te
    ev = lab & te & (d['aug'] == 0)
    mu, sd = X[tr].mean(0), X[tr].std(0) + 1e-6
    Z = ((X - mu) / sd).astype(np.float32)
    cnt = np.bincount(y[tr], minlength=NC)
    wcls = torch.tensor((cnt.sum() / (NC * cnt)) ** 0.5, dtype=torch.float32)   # sqrt-inverse-frequency weights
    net = nn.Sequential(nn.Linear(Z.shape[1], a.hidden), nn.ReLU(), nn.Dropout(0.1), nn.Linear(a.hidden, a.hidden),
                        nn.ReLU(), nn.Linear(a.hidden, NC))
    opt = torch.optim.AdamW(net.parameters(), 2e-3, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, a.epochs)
    lossf = nn.CrossEntropyLoss(weight=wcls, label_smoothing=0.05)
    Xt, yt = torch.tensor(Z[tr]), torch.tensor(y[tr])
    for ep in range(a.epochs):
        net.train()
        perm = torch.randperm(len(Xt))
        for i in range(0, len(perm), 512):
            b = perm[i:i + 512]
            xb = Xt[b] + 0.05 * torch.randn_like(Xt[b])
            opt.zero_grad()
            lossf(net(xb), yt[b]).backward()
            opt.step()
        sched.step()
    net.eval()
    with torch.no_grad():
        P = torch.softmax(net(torch.tensor(Z[ev])), 1).numpy()
    r = report(y[ev], P.argmax(1))
    conf = P.max(1)
    r['conf'] = {str(t): [round(float((conf >= t).mean()), 3), round(float((P.argmax(1) == y[ev])[conf >= t].mean()), 3)]
                 for t in (0.5, 0.6, 0.7, 0.8)}
    print(f'mlp ctx={a.ctx} depth={a.depth} acc {r["acc"]:.3f} bal {r["bal"]:.3f}')
    for c in range(NC):
        print(f'  {NAMES[c]:12s} {r["prec"][c]:.2f} / {r["rec"][c]:.2f}')
    print(np.array(r['cm']))
    print('conf cover/acc', r['conf'])
    json.dump(r, open(HERE / 'data' / f'eval_mlp{a.tag}.json', 'w'))
    if a.save:
        Ws = [m for m in net if isinstance(m, nn.Linear)]
        np.savez(HERE / 'data' / f'mlp{a.tag}.npz', mu=mu, sd=sd, ctx=int(a.ctx), depth=int(a.depth),
                 **{f'W{i}': m.weight.detach().numpy().T for i, m in enumerate(Ws)},
                 **{f'b{i}': m.bias.detach().numpy() for i, m in enumerate(Ws)})


if __name__ == '__main__':
    main()
