"""Regularized BC fine-tuning with short rollouts on the training split."""

import csv
import subprocess as sp
import sys
from pathlib import Path

import numpy as np
import torch
from torch import nn

torch.set_num_threads(1)
torch.manual_seed(42)
root = Path("results/training")
out = Path("results/optimization")
work = Path("build/opt/calibration")
idx = int(sys.argv[1])
tv_weight = float(sys.argv[2]) if len(sys.argv) > 2 else 0.6
suffix = "" if tv_weight == 0.6 else f"_{tv_weight:g}"
data = np.frombuffer((work / f"{idx}.bin").read_bytes()[4:], "<f4").copy()
mean, scale, *params = np.split(data, np.cumsum([43, 43, 32 * 43, 32, 32 * 32, 32, 32]))
m, s = torch.tensor(mean), torch.tensor(scale)
pi = nn.Sequential(
    nn.Linear(43, 32), nn.ReLU(), nn.Linear(32, 32), nn.ReLU(), nn.Linear(32, 1)
)
for p, a in zip(pi.parameters(), params, strict=True):
    p.data.copy_(torch.tensor(a).view_as(p))
x = torch.from_numpy(np.fromfile(root / "train.bin", "<f4").reshape(-1, 44))
with (root / "train.csv").open() as f:
    steps = [int(r["steps"]) for r in csv.DictReader(f)]
starts = torch.tensor(np.cumsum([0] + steps[:-1]))
optimizer = torch.optim.Adam(pi.parameters(), lr=0.0004)
manifest = (out / "development.txt").read_text()
stream = (out / f"refine_{idx}{suffix}.csv").open("w")
writer = csv.writer(stream)
writer.writerow(
    ["id", "epoch", "goals", "rmse_mm", "mean_dw", "peak_mm", "lag0", "lag1", "lag2", "train_mse"]
)


def policy(obs):
    return pi((obs - m) / s).flatten()


def evaluate(epoch):
    with torch.no_grad():
        path = work / f"bc_{idx}_{epoch}{suffix}.bin"
        # Fix zero equilibrium on a straight, centered line.
        a = torch.cat([m, s, *[p.flatten() for p in pi.parameters()]])
        a[-1] -= policy(torch.zeros(43))[0]
        path.write_bytes(b"BC01" + a.numpy().astype("<f4").tobytes())
        log = sp.check_output(
            ["build/offline/development", "bc", path], input=manifest, text=True
        )
        lines = [r.split() for r in log.splitlines()]
        assert len(lines) == 75
        scores = np.array([r[1:] for r in lines], float)
        mse = (
            (policy(x[:, :43]) - policy(torch.zeros(43)) - x[:, 43])
            .square()
            .mean()
            .item()
        )
        writer.writerow(
            [
                idx,
                epoch,
                sum(r[0] == "goal" for r in lines),
                *scores.mean(0),
                *scores[:, 0].reshape(3, -1).mean(1),
                mse,
            ]
        )
        stream.flush()


for epoch in range(1, 181):
    optimizer.zero_grad()
    batch = 192
    horizon = 115
    indices = starts[torch.randint(len(starts), (batch,))]
    # Mix initial corrections and segments of teacher paths at other positions.
    indices[::4] += torch.randint(140, (batch // 4,))
    paths = x[indices[:, None] + torch.arange(horizon)[None, :], 3:43].transpose(0, 1)
    k = torch.arange(batch)
    e = (torch.rand(batch) - 0.5) * 0.44 * (k % 3 != 0)
    h = (torch.rand(batch) - 0.5) * 0.56 * (k % 3 != 1)
    delay = torch.randint(3, (batch,))
    w = torch.zeros_like(h)
    last = w
    errors = []
    changes = []
    offset = policy(torch.zeros(43))
    for ref in paths:
        obs = torch.cat((torch.stack((e, h, w), 1), ref), 1)
        raw = policy(obs) - offset
        cmd = (w + (raw - w).clamp(-0.1, 0.1)).clamp(-0.8, 0.8)
        action = torch.where(delay == 0, cmd, torch.where(delay == 1, w, last))
        dh = 0.05 * action - ref[:, 0]
        e = e + 0.0075 * torch.sin(h + 0.5 * dh)
        h = h + dh
        errors.append(e * 1000)
        changes.append((cmd - w).abs())
        last, w = w, cmd
    es = torch.stack(errors)
    rmse = (es.square().mean(0) + 0.001).sqrt().mean()
    tv = torch.stack(changes).sum(0).mean()
    labels = x[torch.randint(len(x), (4096,))]
    clone = (policy(labels[:, :43]) - offset - labels[:, 43]).square().mean()
    loss = (
        rmse
        + 0.75 * es.abs().mean()
        + tv_weight * tv
        + 2000 * clone
        + 100 * offset.square().mean()
    )
    loss.backward()
    nn.utils.clip_grad_norm_(pi.parameters(), 5.0)
    optimizer.step()
    if epoch == 100:
        optimizer.param_groups[0]["lr"] = 0.0001
    if epoch % 10 == 0:
        evaluate(epoch)
stream.close()
