from pathlib import Path
from subprocess import check_output

out = Path("results/tuning")
out.mkdir(parents=True, exist_ok=True)
with (out / "tuning.csv").open("w") as f:
    print("id,steps,reason,rmse,kp,ki,kd", file=f)
    for name, kp, ki, kd in [
        ("P1", 1, 0, 0),
        ("P2", 2.2, 0, 0),
        ("PD", 2.2, 0, 0.12),
        ("PID", 2.2, 0.02, 0.12),
    ]:
        for route, param in [("line", 3.2), ("turn", 0.8), ("sine", 3.4)]:
            key = name + "_" + route
            case = f"{key} {route} {param} .26 .12 .05 {kp} {ki} {kd} {out}/{key}.csv\n"
            result = check_output(
                ["build/offline/sim", "pid", "-"], input=case, text=True
            )
            print(result.strip(), kp, ki, kd, sep=",", file=f)
