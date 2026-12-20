"""Run a fixed case matrix. Each Gazebo worker owns one ROS domain and master."""

import argparse
import csv
import hashlib
import json
import os
import signal
import subprocess
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

modes = ("pid", "mpc", "bc")
routes = ("line", "turn", "sine")
starts = {
    "center": (0, 0),
    "left": (0.15, 0),
    "right": (-0.15, 0),
    "ccw": (0, 10),
    "cw": (0, -10),
}
cases = [(m, r, s) for r in routes for s in starts for m in modes]
weights = Path("src/course_tracking/model/bc.bin")


def run(index):
    domain = args.domain + index
    env = dict(
        os.environ,
        ROS_LOCALHOST_ONLY="1",
        ROS_DOMAIN_ID=str(domain),
        GAZEBO_MASTER_URI=f"http://127.0.0.1:{14000 + domain}",
    )
    env.pop("DISPLAY", None)
    failed = 0
    for mode, route, state in cases[index :: args.jobs]:
        key = f"{mode}_{route}_{state}"
        e, h = starts[state]
        dest = folder / (key + ".csv")
        if args.backend == "offline":
            case = f"{key} {route} {1 if route == 'turn' else 4} .3 {e} {h * 3.141592653589793 / 180} 2.2 .02 .12 {json.dumps(str(dest), ensure_ascii=False)}\n"
            subprocess.run(
                ["build/offline/sim", mode, weights], input=case, text=True, check=True
            )
        else:
            cmd = [
                "ros2",
                "launch",
                "course_tracking",
                "tracking.launch.py",
                f"controller:={mode}",
                f"route:={route}",
                f"case_id:={key}",
                f"offset:={e}",
                f"yaw_deg:={h}",
                f"output:={dest.resolve()}",
                f"world:={world.resolve()}",
                f"weights:={weights.resolve()}",
            ]
            with (folder / (key + ".log")).open("w") as f:
                p = subprocess.Popen(
                    cmd,
                    env=env,
                    stdout=f,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
                try:
                    p.wait(timeout=100)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGINT)
                    try:
                        p.wait(timeout=12)
                    except subprocess.TimeoutExpired:
                        os.killpg(p.pid, signal.SIGKILL)
                        p.wait()
        with dest.open() as f:
            rows = list(csv.DictReader(f))
        reason = rows[-1]["reason"] if rows else "missing"
        print(key, reason, len(rows), flush=True)
        failed += reason != "goal"
    return failed


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("backend", choices=["gazebo", "offline"])
    parser.add_argument("--jobs", type=int, choices=range(1, 10), default=1)
    parser.add_argument("--domain", type=int, default=85)
    parser.add_argument("--speed", type=int, choices=[1, 2, 3], default=2)
    parser.add_argument("--out")
    args = parser.parse_args()
    folder = Path(args.out or "results/" + args.backend)
    folder.mkdir(parents=True, exist_ok=True)
    if any((folder / ("_".join(c) + ".csv")).exists() for c in cases):
        parser.error("existing trials, choose a fresh --out directory")
    if args.backend == "gazebo":
        share = Path(
            subprocess.check_output(
                ["ros2", "pkg", "prefix", "--share", "turtlebot3_gazebo"], text=True
            ).strip()
        )
        world = folder / "empty.world"
        tree = ET.parse(share / "worlds/empty_world.world")
        tree.find(".//real_time_update_rate").text = str(args.speed * 1000)
        tree.write(world)
    config = {
        "args": vars(args),
        "cases": cases,
        "starts": starts,
        "model_sha256": hashlib.sha256(weights.read_bytes()).hexdigest(),
        "dt": 0.05,
        "v": 0.15,
        "N": 40,
        "w_max": 0.8,
        "dw_max": 0.1,
        "pid": [2.2, 0.02, 0.12],
        **json.loads(Path("src/course_tracking/config/controller.json").read_text()),
    }
    (folder / "config.json").write_text(json.dumps(config, indent=2))
    with ThreadPoolExecutor(args.jobs) as pool:
        failures = sum(pool.map(run, range(args.jobs)))
    print("failures:", failures)
    raise SystemExit(int(failures > 0))
