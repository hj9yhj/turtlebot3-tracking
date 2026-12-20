"""Run from project root after building the standalone simulator with CMake."""

import csv
import subprocess as sp
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from generate_qp import generate

pkg = Path("src/course_tracking")
out = Path("results/optimization")
out.mkdir(parents=True, exist_ok=True)
work = Path("build/opt")
work.mkdir(parents=True, exist_ok=True)
routes = [
    ("line", 3.45, 0),
    ("turn", 0.83, 0),
    ("turn", -1.24, 0),
    ("sine", 3.56, 0.255),
    ("sine", 4.47, -0.37),
]
starts = [(0, 0), (0.132, 0), (-0.171, 0), (0, 0.145), (0, -0.205)]
manifest = "".join(
    f"{r} {p} {a} {e} {h} {delay}\n"
    for delay in (0, 1, 2)
    for r, p, a in routes
    for e, h in starts
)
(out / "development.txt").write_text(manifest)
candidates = [(100, 25, 100)] + [
    (y, 25, d) for y in [900, 2500, 6400, 14400, 32400, 62500] for d in [100, 20, 4, 1]
]
initial = "--initial" in sys.argv
if not initial:
    candidates = [
        (y, 25, d)
        for y in (1800, 2500, 3600, 4900, 6400, 9000, 12500)
        for d in (50, 100, 200)
    ]


def check(weights):
    target = work / ("_".join(map(str, weights)))
    target.mkdir(exist_ok=True)
    if initial:
        generate(target, weights, 0.1, 2000)
    else:
        generate(target, weights)
    includes = [
        "-I" + str(path)
        for path in [pkg / "src", target, target / "inc/public", target / "inc/private"]
    ]
    sp.run(
        [
            "gcc",
            "-O2",
            *includes,
            "-c",
            target / "workspace.c",
            "-o",
            target / "workspace.o",
        ],
        check=True,
    )
    # Link only the common OSQP and PID object files from the core archive.
    sp.run(
        [
            "g++",
            "-std=c++17",
            "-O3",
            *includes,
            pkg / "src/tracking.cpp",
            "scripts/development.cpp",
            target / "workspace.o",
            "build/offline/libcore.a",
            "-o",
            target / "dev",
        ],
        check=True,
    )
    log = sp.check_output([target / "dev", "mpc", "-"], input=manifest, text=True)
    (target / "score.txt").write_text(log)
    data = [s.split() for s in log.splitlines()]
    assert len(data) == 75
    m = np.array([row[1:] for row in data], float)
    return [
        *weights,
        sum(r[0] == "goal" for r in data),
        *m.mean(0),
        *m[:, 0].reshape(3, -1).mean(1),
    ]


with (
    (out / ("mpc_initial.csv" if initial else "mpc_search.csv")).open("w") as f,
    ThreadPoolExecutor(8) as pool,
):
    writer = csv.writer(f)
    writer.writerow(["qy", "qh", "rd", "goals", "rmse_mm", "mean_dw", "peak_mm", "lag0", "lag1", "lag2"])
    for result in pool.map(check, candidates):
        print(result, flush=True)
        writer.writerow(result)
        f.flush()
