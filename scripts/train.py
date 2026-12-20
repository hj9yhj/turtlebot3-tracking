"""Seeded, grouped imitation learning. Run from the workspace root."""

import copy
import json
import subprocess
from pathlib import Path

import numpy as np
import torch
from torch import nn

out = Path("results/training")
out.mkdir(parents=True, exist_ok=True)
model = Path("src/course_tracking/model")
sim = "build/offline/sim"
torch.set_num_threads(1)
torch.manual_seed(42)
rng = np.random.default_rng(42)


def sample(name, groups):
    cases = []
    for i, (route, p, a) in enumerate(groups):
        for j in range(4):
            e, h = rng.uniform([-0.22, -0.28], [0.22, 0.28])
            cases.append(f"{name}{i}_{j} {route} {p} {a} {e} {h} 0 0 0 -\n")
    manifest = "".join(cases)
    (out / f"{name}.txt").write_text(manifest)
    data = out / f"{name}.bin"
    log = subprocess.check_output([sim, "mpc", "-", data], input=manifest, text=True)
    (out / f"{name}.csv").write_text("id,steps,reason,rmse\n" + log)
    rows = [s.split(",") for s in log.splitlines()]
    assert len(rows) == len(cases) and all(r[2] == "goal" for r in rows), log
    xy = torch.from_numpy(np.fromfile(data, "<f4").reshape(-1, 44))
    assert sum(int(r[1]) for r in rows) == len(xy)
    return xy[:, :-1], xy[:, -1:], manifest


groups = [("line", rng.uniform(2.5, 3.9), 0) for _ in range(10)]
groups += [
    ("turn", sign * rng.uniform(0.48, 1.55), 0) for sign in (1, -1) for _ in range(10)
]
groups += [
    ("sine", rng.uniform(2.8, 5.5), sign * rng.uniform(0.15, 0.42))
    for sign in (1, -1)
    for _ in range(10)
]
# Stratification keeps both turns and both sine directions in each split.
x, y, _ = sample("train", [g for i, g in enumerate(groups) if i % 5])
xv, yv, validation = sample("valid", groups[::5])
mean, scale = x.mean(0), x.std(0).clamp_min(1e-6)
z, zv = (x - mean) / scale, (xv - mean) / scale
net = nn.Sequential(
    nn.Linear(43, 32), nn.ReLU(), nn.Linear(32, 32), nn.ReLU(), nn.Linear(32, 1)
)
opt = torch.optim.Adam(net.parameters(), lr=0.001)
best, epoch_best = float("inf"), 0
with (out / "loss.csv").open("w") as f:
    print("epoch,train,valid", file=f)
    for ep in range(1, 101):
        for ids in torch.randperm(len(y)).split(128):
            loss = (net(z[ids]) - y[ids]).square().mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
        with torch.no_grad():
            val = (net(zv) - yv).square().mean().item()
            print(
                ep,
                (net(z) - y).square().mean().item(),
                val,
                sep=",",
                file=f,
                flush=True,
            )
        if val < best:
            best, epoch_best, weights = val, ep, copy.deepcopy(net.state_dict())
        elif ep - epoch_best >= 10:
            break

net.load_state_dict(weights)
candidate = out / "candidate.bin"
with candidate.open("wb") as f:
    f.write(b"BC01")
    for item in [mean, scale, *net.parameters()]:
        item.detach().numpy().astype("<f4").tofile(f)
pred = subprocess.check_output(
    [sim, "predict", candidate], input=xv.contiguous().numpy().tobytes()
)
err = abs(net(zv).detach().numpy().ravel() - np.frombuffer(pred, "<f4")).max()
assert len(xv) >= 100 and err <= 1e-4
closed = subprocess.check_output([sim, "bc", candidate], input=validation, text=True)
(out / "closed.csv").write_text("id,steps,reason,rmse\n" + closed)
assert closed.count(",goal,") == 40
info = {
    "seed": 42,
    "train": len(x),
    "valid": len(xv),
    "epoch": epoch_best,
    "mse": best,
    "max_diff": float(err),
    "features": ["ey", "epsi", "prev_w"] + [f"dpsi_{i + 1}" for i in range(40)],
    "torch": torch.__version__,
    "numpy": np.__version__,
}
(out / "raw.json").write_text(json.dumps(info, indent=2) + "\n")
(out / "closed_raw.csv").write_text((out / "closed.csv").read_text())
(model / "bc.bin").write_bytes(candidate.read_bytes())
(model / "metadata.json").write_text(json.dumps(info, indent=2) + "\n")
print(info)
