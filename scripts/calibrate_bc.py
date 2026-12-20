"""Select input gains for the trained BC network using only development rollouts."""

import csv
import itertools
import subprocess as sp
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

train = Path("results/training")
opt = Path("results/optimization")
dest = Path("src/course_tracking/model")
tmp = Path("build/opt/calibration")
tmp.mkdir(exist_ok=True, parents=True)
dev = (opt / "development.txt").read_text()
xv = np.fromfile(train / "valid.bin", "<f4").reshape(-1, 44)
base = (train / "candidate.bin").read_bytes()
assert base[:4] == b"BC01"


def parts(a):
    m, s, w, b, u, c, v, d = np.split(
        a, np.cumsum([43, 43, 32 * 43, 32, 32 * 32, 32, 32])
    )
    return m, s, w.reshape(32, 43), b, u.reshape(32, 32), c, v, d


def predict(a, x):
    m, s, w, b, u, c, v, d = parts(a)
    return np.maximum(0, np.maximum(0, ((x - m) / s) @ w.T + b) @ u.T + c) @ v + d


def apply(gain):
    a = np.frombuffer(base[4:], "<f4").copy()
    if gain is not None:
        # Fold x -> gain*x into the first layer. Keep training-only normalization.
        m, s, w, b, *_ = parts(a)
        g = np.array(gain)
        b += w[:, :3] @ ((g - 1) * m[:3] / s[:3])
        w[:, :3] *= g
        a[-1] -= predict(a, np.zeros(43, dtype=np.float32)).item()
    return a


def score(pair):
    i, gain = pair
    path = tmp / f"{i}.bin"
    a = apply(gain)
    path.write_bytes(b"BC01" + a.tobytes())
    log = sp.check_output(
        ["build/offline/development", "bc", path], input=dev, text=True
    )
    lines = [s.split() for s in log.splitlines()]
    assert len(lines) == 75
    m = np.array([r[1:] for r in lines], float)
    mse = np.mean((predict(a, xv[:, :43]) - xv[:, 43]) ** 2)
    return [
        i,
        *(gain or (1, 1, 1)),
        sum(r[0] == "goal" for r in lines),
        *m.mean(0),
        *m[:, 0].reshape(3, -1).mean(1),
        float(mse),
    ]


grid = [
    None,
    *itertools.product(
        (1, 1.1, 1.25, 1.45, 1.7, 2.0),
        (0.85, 1, 1.15, 1.3, 1.5),
        (0.8, 0.9, 0.95, 1, 1.025),
    ),
]
grid += list(
    itertools.product(
        (1.4, 1.6, 1.8, 2, 2.2, 2.4),
        (1.25, 1.4, 1.55, 1.7, 1.85, 2.0),
        (0.965, 0.98, 0.99, 1.0, 1.01),
    )
)
with (opt / "bc_search.csv").open("w") as f, ThreadPoolExecutor(10) as pool:
    wr = csv.writer(f)
    wr.writerow(
        ["id", "ey", "epsi", "prev", "goals", "rmse_mm", "mean_dw", "peak_mm", "lag0", "lag1", "lag2", "mse"]
    )
    for r in pool.map(score, enumerate(grid)):
        wr.writerow(r)
        f.flush()
