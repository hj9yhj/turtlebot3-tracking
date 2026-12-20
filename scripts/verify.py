"""Audit the released model and split without importing PyTorch."""

import csv
import json
import subprocess
from pathlib import Path

import numpy as np

root = Path("results/training")
model = Path("src/course_tracking/model/bc.bin")
meta = json.loads(model.with_name("metadata.json").read_text())
groups = []
for split, n in [("train", 160), ("valid", 40)]:
    rows = (root / f"{split}.txt").read_text().splitlines()
    keys = {(r.split()[1], *map(float, r.split()[2:4])) for r in rows}
    assert len(rows) == n and len(keys) == n // 4
    assert not keys.intersection({("line", 4, 0), ("turn", 1, 0), ("sine", 4, 0.3)})
    groups.append(keys)
    with (root / f"{split}.csv").open() as f:
        log = list(csv.DictReader(f))
    assert [r["id"] for r in log] == [s.split()[0] for s in rows]
    assert all(r["reason"] == "goal" for r in log)
    assert sum(int(r["steps"]) for r in log) == meta[split]
assert groups[0].isdisjoint(groups[1])
dev = {
    (row.split()[0], *map(float, row.split()[1:3]))
    for row in Path("results/optimization/development.txt").read_text().splitlines()
}
assert len(dev) == 5 and dev.isdisjoint(
    groups[0] | groups[1] | {("line", 4, 0), ("turn", 1, 0), ("sine", 4, 0.3)}
)
if "teacher" in meta:
    assert meta["teacher"] == json.loads(
        Path("src/course_tracking/config/controller.json").read_text()
    )
    assert meta["refinement"]["goals"] == "75"

raw = model.read_bytes()
assert raw[:4] == b"BC01"
a = np.frombuffer(raw[4:], "<f4")
mean, scale, w1, b1, w2, b2, w3, b3 = np.split(
    a, np.cumsum([43, 43, 32 * 43, 32, 32 * 32, 32, 32])
)
assert b3.size == 1


def samples(split):
    return np.fromfile(root / f"{split}.bin", "<f4").reshape(meta[split], 44)


z = samples("train")[:, :43].astype("float64")
np.testing.assert_allclose(mean, z.mean(0), atol=1e-6)
np.testing.assert_allclose(scale, z.std(0, ddof=1), atol=1e-6)
valid = samples("valid")
x = valid[:, :43]
y = np.maximum(0, ((x - mean) / scale) @ w1.reshape(32, 43).T + b1)
y = np.maximum(0, y @ w2.reshape(32, 32).T + b2) @ w3 + b3
c = np.frombuffer(
    subprocess.check_output(["build/offline/sim", "predict", model], input=x.tobytes()),
    "<f4",
)
assert len(c) >= 100 and np.max(abs(c - y)) < 1e-4
np.testing.assert_allclose(np.mean((y - valid[:, 43]) ** 2), meta["mse"], rtol=0.001)
closed = subprocess.check_output(
    ["build/offline/sim", "bc", model],
    input=(root / "valid.txt").read_text(),
    text=True,
)
assert closed.count(",goal,") == 40
print(
    "Passed split, normalization, MSE, C/NumPy comparison and 40 closed loops. Max |C-NumPy| =",
    np.max(abs(c - y)),
)
