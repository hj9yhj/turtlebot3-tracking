"""Recompute paired metrics and plots directly from an experiment directory."""

import csv
import json
import sys
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from batch import cases, modes, routes, starts

root = Path(sys.argv[1])
config = json.loads((root / "config.json").read_text())
assert config["version"] in (1, 2)
assert config["cases"] == [list(c) for c in cases]
trials = {}
data = {}
colors = ["#b55124", "#225ab2", "#008272"]
plt.rcParams.update(
    {
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.grid": True,
        "grid.alpha": 0.19,
        "font.size": 11,
    }
)


def save(name, rows):
    with (root / (name + ".csv")).open("w") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(r for r in rows if r["mode"] is not None)


def average(x):
    return float(np.mean(x)) if len(x) else float("nan")


for key in cases:
    mode, route, state = key
    name = "_".join(key)
    with (root / (name + ".csv")).open() as f:
        rows = list(csv.DictReader(f))
    assert rows and all(
        r["case"] == name and r["version"] == str(config["version"]) for r in rows
    )
    d = {
        k: np.array([float(r[k]) for r in rows])
        for k in rows[0]
        if k not in ("case", "reason")
    }
    data[key] = d
    reason = rows[-1]["reason"]
    assert reason != "running" and all(r["reason"] == "running" for r in rows[:-1])
    assert d["v"][-1] == d["w"][-1] == 0
    assert np.allclose(d["v"][:-1], 0.15) and np.all(abs(d["w"]) <= 0.800001)
    dw = np.diff(d["w"][:-1], prepend=0.0)
    assert np.allclose(dw, d["dw"][:-1], atol=1e-8) and np.all(abs(dw) <= 0.100001)
    raw, w = d["raw"][:-1], d["w"][:-1]
    e = d["ey"]
    ok = reason == "goal"
    if ok:
        assert np.allclose(
            e,
            (d["y"] - d["ref_y"]) * np.cos(d["ref_yaw"])
            - (d["x"] - d["ref_x"]) * np.sin(d["ref_yaw"]),
            atol=1e-8,
        )
        assert d["goal_dist"][-1] <= 0.1 and d["length"][-1] - d["s"][-1] <= 0.1
        assert max(abs(e)) <= 0.6 and d["t"][-1] <= 10 * d["length"][-1] + 5
        assert np.all(d["status"][:-1] == int(mode == "mpc"))
        assert np.allclose(
            [e[0], d["epsi"][0]],
            [starts[state][0], np.deg2rad(starts[state][1])],
            atol=0.001,
        )
    us = d["us"][:-1]
    periods = np.diff(d["t"])
    trials[key] = {
        "mode": mode,
        "route": route,
        "state": state,
        "reason": reason,
        "success": int(ok),
        "rmse": np.sqrt(average(e**2)),
        "mae": average(abs(e)),
        "peak": np.max(abs(e)),
        "seconds": d["t"][-1],
        "mean_us": average(us),
        "p95_us": np.percentile(us, 95) if len(us) else np.nan,
        "over50ms": int(sum(us > 50000)),
        "mean_dw": average(abs(dw)),
        "active": average((abs(w) >= 0.8 - 1e-5) | (abs(dw) >= 0.1 - 1e-5)),
        "clipped": average(abs(raw - w) > 1e-6),
        "outside": average(abs(raw) > 0.8),
        "steps": len(us),
        "period_anomalies": int(sum(abs(periods - 0.05) > 1e-6)),
        "max_age": np.max(d["age"]),
    }
save("trials", list(trials.values()))
save(
    "failures",
    [v for v in trials.values() if not v["success"]]
    or [dict.fromkeys(next(iter(trials.values())))],
)
paired = [
    (r, s)
    for r in routes
    for s in starts
    if all(trials[m, r, s]["success"] for m in modes)
]
metrics = []
for route in ["all", *routes]:
    for m in modes:
        keys = [(m, r, s) for r, s in paired if route in ("all", r)]
        total = [v for (a, b, c), v in trials.items() if a == m and route in ("all", b)]
        us = np.concatenate([data[k]["us"][:-1] for k in keys]) if keys else []
        row = {
            "mode": m,
            "route": route,
            "success": sum(v["success"] for v in total),
            "total": len(total),
            "pairs": len(keys),
        }
        row.update(
            {
                col: average([trials[k][col] for k in keys])
                for col in [
                    "rmse",
                    "mae",
                    "peak",
                    "seconds",
                    "mean_dw",
                    "active",
                    "clipped",
                    "outside",
                ]
            }
        )
        row.update(
            mean_us=average(us),
            p95_us=np.percentile(us, 95) if len(us) else np.nan,
            over50ms=sum(trials[k]["over50ms"] for k in keys),
        )
        metrics.append(row)
save("summary", metrics)
for row in metrics[:3]:
    print(row)
print(
    "BC - MPC (m)",
    metrics[2]["rmse"] - metrics[1]["rmse"],
    "MPC / BC time",
    metrics[1]["mean_us"] / metrics[2]["mean_us"],
)


def finish(fig, name):
    fig.tight_layout()
    fig.savefig(root / (name + ".png"), dpi=165, bbox_inches="tight")
    plt.close(fig)


for r in routes:
    fig, ax = plt.subplots(1, 3, figsize=(13, 3.7))
    for m, c in zip(modes, colors):
        d = data[m, r, "left"]
        if m == "pid":
            ax[0].plot(d["ref_x"], d["ref_y"], "--", color="0.25", label="Reference")
        for a, x, y, label in zip(
            ax,
            ["x", "t", "t"],
            ["y", "ey", "w"],
            ["y (m)", "Lateral error (m)", "Yaw rate (rad/s)"],
        ):
            a.plot(d[x], d[y], label=m.upper(), color=c, ls="--" if m == "bc" else "-")
            a.set(xlabel="x (m)" if x == "x" else "Time (s)", ylabel=label)
    ax[0].axis("equal")
    ax[1].legend()
    finish(fig, r)
fig, ax = plt.subplots(1, 3, figsize=(12, 3.6))
for a, col, label, mul in zip(
    ax,
    ["rmse", "mean_us", "mean_dw"],
    ["RMSE (mm)", "Compute time (µs, log scale)", "Mean |Δω| (rad/s)"],
    [1000, 1, 1],
):
    for j, (m, c) in enumerate(zip(modes, colors)):
        a.bar(
            np.arange(3) + 0.24 * (j - 1),
            [x[col] * mul for x in metrics[3:] if x["mode"] == m],
            0.23,
            color=c,
            label=m.upper(),
        )
    a.set_xticks(range(3), ["Line", "Turn", "Sine"])
    a.set_ylabel(label)
ax[1].set_yscale("log")
ax[0].legend(fontsize=8)
finish(fig, "metrics")
fig, ax = plt.subplots(1, 2, figsize=(10, 3.7))
for a, state in zip(ax, ["center", "ccw"]):
    for m, c in zip(modes, colors):
        d = data[m, "turn", state]
        a.plot(
            d["s"][:-1],
            d["w"][:-1],
            label=m.upper(),
            color=c,
            ls="--" if m == "bc" else "-",
        )
    a.axvline(1, color="0.3", ls=":")
    a.set(
        xlabel="Arc length (m)",
        ylabel="Yaw rate (rad/s)",
        xlim=(0.6, 1.45) if state == "center" else (0, 0.45),
    )
    a.legend()
finish(fig, "preview")
