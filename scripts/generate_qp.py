"""Generate the condensed Hessian and matching online linear-cost coefficients."""

import argparse
from pathlib import Path

import numpy as np
import osqp
from scipy import sparse

ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT / "src/course_tracking/solver"


def generate(dest, weights, rho=0.4, max_iter=4000):
    N, T, V = 40, 0.05, 0.15
    qy, qh, r = weights
    D = np.eye(N) - np.eye(N, k=-1)
    H = T * np.tril(np.ones((N, N)))
    B = V * T * np.tril(np.ones((N, N)), -1) @ H
    P = 2 * (qy * B.T @ B + qh * H.T @ H + r * D.T @ D)
    b = np.repeat([0.8, 0.1], N)
    qp = osqp.OSQP()
    qp.setup(
        sparse.csc_matrix(P),
        np.zeros(N),
        sparse.csc_matrix(np.vstack((np.eye(N), D))),
        -b,
        b,
        verbose=False,
        adaptive_rho=False,  # Match the original vector-only embedded solver.
        eps_abs=1e-6,
        eps_rel=1e-6,
        check_termination=5,
        max_iter=max_iter,
        rho=rho,
    )
    license_path = dest / "LICENSE"
    license_text = license_path.read_bytes() if license_path.exists() else None
    qp.codegen(str(dest), parameters="matrices", force_rewrite=True, extension_name=None)
    if license_text is not None:
        license_path.write_bytes(license_text)
    (dest / "cost.hpp").write_text(
        f"#pragma once\nnamespace cost {{ constexpr double lateral={qy}, heading={qh}, change={r}; }}\n"
    )


if __name__ == "__main__":
    import json

    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, default=DEST)
    args = parser.parse_args()
    config = json.loads(
        (ROOT / "src/course_tracking/config/controller.json").read_text()
    )
    generate(args.out, config["qp"], config["rho"], config["max_iter"])
