"""Audit and compare the two frozen 45-run experiments. Run from project root."""

import csv
import hashlib
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from batch import cases, modes, routes, starts, weights
from matplotlib import font_manager

root = Path("results")
out = root / "optimization"
old = root / "v1"


def read(p):
    with p.open() as f:
        return list(csv.DictReader(f))


def config(p):
    return json.loads((p / "config.json").read_text())


# Check the formal experiment and the updated interactive demo separately.
for file in ("baseline.sha256", "frozen.sha256", "demo.sha256"):
    source = Path(".") if file == "demo.sha256" else out / "v2-source"
    for line in (out / file).read_text().splitlines():
        expected, path = line.split(maxsplit=1)
        assert hashlib.sha256((source / path).read_bytes()).hexdigest() == expected, source / path
for backend in ("gazebo", "offline"):
    v1, v2 = config(old / backend), config(root / backend)
    for key in ("cases", "starts", "pid", "dt", "v", "N", "w_max", "dw_max", "args"):
        assert v1[key] == v2[key], key
    assert v2["model_sha256"] == hashlib.sha256(weights.read_bytes()).hexdigest()
    assert v2["qp"] == [4900, 25, 200] and v2["version"] == 2
    for folder in [old / backend, root / backend]:
        logs = read(folder / "trials.csv")
        assert len(logs) == 45 and {
            tuple(r[k] for k in ("mode", "route", "state")) for r in logs
        } == set(cases)
        assert all(r["reason"] == "goal" and r["success"] == "1" for r in logs)


for name in ("pid_turn_right", "pid_turn_left", "pid_sine_center"):
    check = read(out / "recheck" / (name + ".csv"))
    assert (
        check[-1]["reason"] == "goal"
        and float(check[-1]["v"]) == float(check[-1]["w"]) == 0
    )
    assert np.allclose(np.diff([float(row["t"]) for row in check]), 0.05)
    assert (
        "[gzserver-1]: process has finished cleanly"
        in (out / "recheck" / (name + ".log")).read_text()
    )


# Offline PID streams must match sample-for-sample, except timing and CSV revision.
def trace(path):
    return [
        {k: v for k, v in r.items() if k not in ("us", "version")} for r in read(path)
    ]


for r in routes:
    for s in starts:
        name = f"pid_{r}_{s}.csv"
        assert trace(old / "offline" / name) == trace(root / "offline" / name), name
print(
    "Verified all frozen hashes, protocols, 4 x 45 goals and 15 unchanged offline PID traces."
)


def summary(folder):
    return {
        (r["mode"], r["route"]): {
            k: float(v) for k, v in r.items() if k not in ("mode", "route")
        }
        for r in read(folder / "summary.csv")
    }


new = summary(root / "gazebo")
before = summary(old / "gazebo")
offline = summary(root / "offline")
a, b, c = [new[m, "all"] for m in modes]
trials = read(root / "gazebo/trials.csv")
e = {(d["mode"], d["route"], d["state"]): float(d["rmse"]) * 1000 for d in trials}
pairs = []
for r in routes:
    for s in starts:
        pid, mpc, bc = [e[m, r, s] for m in modes]
        pairs.append([r, s, pid, mpc, bc, bc - mpc])
with (out / "pairs.csv").open("w") as f:
    wr = csv.writer(f)
    wr.writerow(["route", "state", "pid_mm", "mpc_mm", "bc_mm", "bc_minus_mpc_mm"])
    wr.writerows(pairs)
diff = np.array([p[-1] for p in pairs])
names = {
    "line": "直线",
    "turn": "左弯",
    "sine": "正弦",
    "all": "整体",
    "center": "居中",
    "left": "左偏",
    "right": "右偏",
    "ccw": "航向 +10°",
    "cw": "航向 −10°",
}
wins = sum(diff < 0)
print("BC lower / equal / higher", wins, sum(diff == 0), sum(diff > 0))
print(
    "Period anomalies",
    [
        (d["mode"], d["route"], d["state"], d["period_anomalies"])
        for d in trials
        if int(d["period_anomalies"])
    ],
)
print("BC vs MPC (mm)", diff)
for m in modes:
    print(m, new[m, "all"])
text = [
    "# Gazebo 轨迹跟踪对比 · V2",
    "",
    "三条路线、五种初态、三种控制器各跑一次，共 45 次，全部到达且末帧停车。横向 RMSE 先按每次试验计算，再对同一控制器的 15 次结果等权平均。下文的 BC 指经过闭环微调的行为克隆网络。",
    "",
    f"相对本轮 PID，MPC 的平均 RMSE 下降 {(1 - b['rmse'] / a['rmse']) * 100:.2f}%，BC 下降 {(1 - c['rmse'] / a['rmse']) * 100:.2f}%。BC 比 MPC 平均少 {(b['rmse'] - c['rmse']) * 1000:.4f} mm，单步平均计算耗时为 MPC 的 {100 * c['mean_us'] / b['mean_us']:.2f}%。每个工况只跑了一次，微小差异不能证明稳定优势。",
    "",
    "![新旧版本和逐项对比](comparison.png)",
    "",
    "## 横向 RMSE（mm）",
    "",
    "| 方法 | V1 整体 | V2 整体 | V2 直线 | V2 左弯 | V2 正弦 | V2 离线整体 |",
    "|---|---:|---:|---:|---:|---:|---:|",
]
for m in modes:
    vals = [before[m, "all"], *[new[m, r] for r in ("all", *routes)], offline[m, "all"]]
    text.append(
        "| "
        + m.upper()
        + " | "
        + " | ".join(f"{v['rmse'] * 1000:.4f}" for v in vals)
        + " |"
    )
text += [
    "",
    "## 其余实测指标",
    "",
    "| 方法 | MAE（mm） | 各次峰值的均值（mm） | 平均到达时间（s） | 每步角速度变化绝对值均值（rad/s） | 平均计算（μs） | P95（μs） | 超 50 ms 周期 |",
    "|---|---:|---:|---:|---:|---:|---:|---:|",
]
for m in modes:
    d = new[m, "all"]
    text.append(
        f"| {m.upper()} | {1000 * d['mae']:.4f} | {1000 * d['peak']:.4f} | {d['seconds']:.4f} | {d['mean_dw']:.7f} | {d['mean_us']:.2f} | {d['p95_us']:.2f} | {d['over50ms']:.0f} |"
    )
text += [
    "",
    "角速度变化越小，动作越平缓。计算时间按所有运动周期汇总，不含通信、绘图、写盘和公共投影。到达时间使用仿真时钟。",
    "",
    "| 方法 | 触及约束 | 限幅器修正 | 原始指令幅值超界 |",
    "|---|---:|---:|---:|",
]
for m in modes:
    d = new[m, "all"]
    text.append(
        f"| {m.upper()} | {d['active']:.3%} | {d['clipped']:.3%} | {d['outside']:.3%} |"
    )
text += [
    "",
    "限幅器对三者一致，执行指令均符合约束。上表统计运动周期比例的逐次均值。原始输出超过幅值上限的统计未扣除求解器数值容差。",
    "",
    "## 同一工况逐项比较",
    "",
    f"按未四舍五入的 RMSE，BC 较 MPC 更低 {wins} 次，持平 {sum(diff == 0)} 次，更高 {sum(diff > 0)} 次。差值为 BC 减 MPC，负数表示 BC 误差更低。",
    "",
    "| 路线 | 初态 | PID（mm） | MPC（mm） | BC（mm） | 差值（mm） |",
    "|---|---|---:|---:|---:|---:|",
]
for r, s, *vals in pairs:
    text.append(
        f"| {names[r]} | {names[s]} | " + " | ".join(f"{v:.5f}" for v in vals) + " |"
    )
text += [
    "",
    "## 结论与异常复核",
    "",
    "三条路线分别取平均，BC 的 RMSE 均低于 MPC。三种居中起步时 MPC 都更准，六种初始航向偏差下 BC 都更准。BC 的平均绝对误差、各次峰值的均值、角速度变化和计算耗时也更低。MPC 平均早到约 0.003 秒，差距小于一个控制周期，原始指令也较少需要限幅。PID 在计算耗时和转向平缓程度上领先。",
    "",
    "PID 右偏入弯到达停车后，仿真服务退出超时。PID 左偏入弯出现一次 60 ms 控制间隔，居中正弦出现连续 60 ms、40 ms 间隔。三组均在原速下另行复核，均达标、周期正常且服务正常退出。[复核记录](recheck/)未替换正式结果。",
    "",
    "## 如何复核",
    "",
    "- 两轮速度、周期、限幅和初态一致。PID 增益保持 2.2、0.02、0.12，离线的 15 条 PID 轨迹逐行对比一致，已排除耗时和版本字段。Gazebo 每次重启时的调度和里程计时序会有微小变化。",
    "- 使用独立的 5 种路径参数、5 个初态和 0 / 1 / 2 周期延迟，共 75 个开发工况。MPC 先粗搜 25 组，再细搜 21 组。仅在细搜全部成功且 RMSE 在最优值 2% 以内的组合中，选择平均角速度变化最小者。权重由 100、25、100 调至 4900、25、200。OSQP 初始 rho 从 0.1 调至 0.4，迭代上限由 2000 调至 4000。",
    "- 使用新 MPC 的 160 条训练轨迹和 40 条验证轨迹。先用监督学习模仿 MPC，再校准输入增益，用训练路径的短时可微滚动预测微调。损失同时约束模仿误差、横向误差和转向变化。选择开发集全部到达、平均转向变化不超过 MPC 且 RMSE 最小的微调检查点。运行时仅调用神经网络和公共限幅器。",
    "- 开发集平均 RMSE 为 MPC 13.6403 mm、纯 BC 13.7549 mm、微调后 BC 13.5697 mm。微调后单步模仿 MSE 从 3.44×10⁻⁶ 升至 4.93×10⁻⁵ (rad/s)²，纯 BC 和微调版本均通过 40 条验证路线。40 条独立验证轨迹的平均横向 RMSE 为 MPC 28.472 mm、纯 BC 28.518 mm、微调后 BC 28.382 mm。纯 BC 未参与本轮 Gazebo 排名。",
    "- [45 次试验](../gazebo/trials.csv) · [15 对差值](pairs.csv) · [MPC 搜索](mpc_search.csv) · [BC 初始校准](bc_search.csv) · [入选模型记录](refine_259_1.5.csv) · [V1 汇总](../v1/gazebo/summary.csv)。在项目根目录运行 `python3 scripts/compare.py` 可分别核验正式实验归档与演示版的关键文件、PID 轨迹并重建本页。",
]
(out / "comparison.md").write_text("\n".join(text) + "\n")

font = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
if font.is_file():
    plt.rcParams["font.family"] = font_manager.FontProperties(
        fname=str(font)
    ).get_name()
plt.rcParams.update(
    {
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.spines.left": False,
        "axes.spines.bottom": False,
        "axes.unicode_minus": False,
        "font.size": 11,
        "text.color": "#19344b",
        "xtick.color": "#40556a",
        "ytick.color": "#2b4157",
        "axes.labelcolor": "#40556a",
    }
)
fig, (left, right) = plt.subplots(
    1, 2, figsize=(13, 7.3), gridspec_kw={"width_ratios": [1, 1.1]}
)
fig.subplots_adjust(top=0.79, left=0.09, right=0.96, bottom=0.16, wspace=0.45)
fig.text(0.05, 0.924, "Gazebo 轨迹跟踪   /   45 次实测", size=22, weight="bold")
fig.text(
    0.05,
    0.869,
    "每种算法 15 种工况   ·   横向 RMSE 越低越好   ·   BC 为闭环微调后的网络",
    size=12,
    color="#50677a",
)
colors = ["#ad581e", "#285cb7", "#008476"]
for ax in (left, right):
    ax.tick_params(length=0, pad=7)
    ax.set_axisbelow(True)
    ax.grid(axis="x", alpha=0.16)
left.set_title("整体 RMSE 对比（mm）", loc="left", pad=14, fontsize=14)
for i, m in enumerate(modes):
    v = [before[m, "all"]["rmse"] * 1000, new[m, "all"]["rmse"] * 1000]
    bars = left.barh([i - 0.17, i + 0.17], v, height=0.29, color=["#d5dfe7", colors[i]])
    left.bar_label(bars, labels=[f"{v[0]:.3f}", f"{v[1]:.3f}"], padding=4)
left.set_yticks(range(3), [m.upper() for m in modes])
left.set_xlim(0, 32)
left.invert_yaxis()
left.set_xlabel("灰色为 V1，彩色为本轮 V2", labelpad=10)
right.set_title("逐项差值   BC − MPC（mm）", loc="left", pad=14, fontsize=14)
right.barh(
    range(15),
    diff,
    color=["#008476" if d < 0 else "#285cb7" for d in diff],
    height=0.60,
)
right.set_yticks(
    range(15), [names[r] + " · " + names[s] for r, s, *_ in pairs], fontsize=9.5
)
for y in [4.5, 9.5]:
    right.axhline(y, color="#dae3ec", lw=1)
right.axvline(0, color="#253e56", lw=1)
right.invert_yaxis()
right.set_xlabel("左侧 BC 误差更低     |     右侧 MPC 误差更低", labelpad=10)
fig.text(
    0.05,
    0.038,
    "条件相同，每种工况仅测一次。右图以零为界，极小差异可能难以辨认，详见逐项数据表。",
    size=10,
    color="#50677a",
)
fig.savefig(out / "comparison.png", dpi=160)
