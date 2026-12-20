"""Recompute a completed demo from raw positions and published tangent angles."""

import csv
import sys
from pathlib import Path

import numpy as np

folder = Path(sys.argv[1])
with (folder / "summary.csv").open() as f:
    summary = list(csv.DictReader(f))
assert [r["mode"] for r in summary] == ["pid", "mpc", "bc"]
assert len({(r["route"], r["offset_m"]) for r in summary}) == 1
assert (folder / "comparison.png").stat().st_size > 0
for row in summary:
    mode = row["mode"]
    samples = np.genfromtxt(
        folder / (mode + ".csv"), delimiter=",", names=True, dtype=None, encoding="utf8"
    )
    assert row["reason"] == samples["reason"][-1] == "goal"
    assert samples["v"][-1] == samples["w"][-1] == 0
    assert (samples["status"][:-1] == int(mode == "mpc")).all()
    assert abs(samples["ey"][0] - float(row["offset_m"])) < 1e-3
    if "speed_m_s" in row:
        np.testing.assert_allclose(samples["v"][:-1], float(row["speed_m_s"]))
        observed = (len(samples) - 1) / samples["t"][-1]
        np.testing.assert_allclose(observed, float(row["frequency_hz"]), rtol=.02)
    dx, dy = samples["x"] - samples["ref_x"], samples["y"] - samples["ref_y"]
    ey = dy * np.cos(samples["ref_yaw"]) - dx * np.sin(samples["ref_yaw"])
    us = samples["us"][:-1]
    np.testing.assert_allclose(
        [
            np.sqrt(np.mean(ey**2)) * 1000,
            np.mean(us),
            np.percentile(us, 95),
            samples["t"][-1],
        ],
        [float(row[k]) for k in ("rmse_mm", "mean_us", "p95_us", "seconds")],
        atol=1e-6,
    )
    print(mode, "OK", len(us), "cycles")
