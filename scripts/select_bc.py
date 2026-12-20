"""Select a checkpoint using development data, then verify the exported model."""

import csv
import json
import subprocess as sp
from pathlib import Path

import numpy as np
import torch
from torch import nn

torch.set_num_threads(1)
root = Path("results/training")
out = Path("results/optimization")
dest = Path("src/course_tracking/model")
tmp = Path("build/opt/calibration")
cfg = json.loads((dest.parent / "config/controller.json").read_text())
with (out / "mpc_search.csv").open() as f:
    rows = [r for r in csv.DictReader(f) if r["goals"] == "75"]
limit = 1.02 * min(float(r["rmse_mm"]) for r in rows)
teacher = min(
    (r for r in rows if float(r["rmse_mm"]) <= limit), key=lambda r: float(r["mean_dw"])
)
assert [int(teacher[k]) for k in ("qy", "qh", "rd")] == cfg["qp"]
choices = []
for p in sorted(out.glob("refine_*.csv")):
    with p.open() as f:
        for r in csv.DictReader(f):
            if int(r["goals"]) == 75 and float(r["mean_dw"]) <= float(
                teacher["mean_dw"]
            ):
                choices.append((float(r["rmse_mm"]), p, r))
_, p, selected = min(choices, key=lambda item: item[0])
suffix = p.stem[len("refine_" + selected["id"]) :]
path = tmp / ("bc_" + selected["id"] + "_" + selected["epoch"] + suffix + ".bin")
print(teacher, p, selected)
raw = path.read_bytes()
a = np.frombuffer(raw[4:], "<f4").copy()
mean, scale, *params = np.split(a, np.cumsum([43, 43, 32 * 43, 32, 32 * 32, 32, 32]))
net = nn.Sequential(
    nn.Linear(43, 32), nn.ReLU(), nn.Linear(32, 32), nn.ReLU(), nn.Linear(32, 1)
)
for param, values in zip(net.parameters(), params, strict=True):
    param.data.copy_(torch.tensor(values).view_as(param))
samples = np.fromfile(root / "valid.bin", "<f4").reshape(-1, 44)
x = samples[:, :43]
y = net(torch.tensor((x - mean) / scale)).detach().numpy().ravel()
c = np.frombuffer(
    sp.check_output(["build/offline/sim", "predict", path], input=x.tobytes()), "<f4"
)
err = float(abs(y - c).max())
assert err < 1e-4
closed = sp.check_output(
    ["build/offline/sim", "bc", path], input=(root / "valid.txt").read_text(), text=True
)
assert closed.count(",goal,") == 40
meta = json.loads((root / "raw.json").read_text())
meta.update(
    method="BC + closed-loop fine-tuning",
    teacher=cfg,
    bc_mse=meta["mse"],
    mse=float(np.mean((y - samples[:, 43]) ** 2)),
    max_diff=err,
    checkpoint=p.name,
    refinement=selected,
)
(root / "closed.csv").write_text("id,steps,reason,rmse\n" + closed)
(dest / "bc.bin").write_bytes(raw)
(dest / "metadata.json").write_text(json.dumps(meta, indent=2) + "\n")
print(meta["mse"], err)
