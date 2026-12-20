from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.patches import FancyArrowPatch

cn = FontProperties(fname="/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
plt.rcParams.update(
    {
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.grid": True,
        "grid.alpha": 0.18,
        "font.size": 12,
    }
)
root = Path("results")
out = root / "figures"
out.mkdir(exist_ok=True)
blue, green, orange = "#215baf", "#008876", "#bc5627"


def save(name):
    plt.tight_layout()
    plt.savefig(out / (name + ".png"), dpi=170, bbox_inches="tight")
    plt.close()


def flow(name, boxes, feedback):
    _fig, ax = plt.subplots(figsize=(10, 3))
    ax.axis("off")
    ax.set(xlim=(0, 10), ylim=(0, 3))
    for i, (title, desc) in enumerate(boxes):
        x = 1.22 + i * 2.5
        ax.text(
            x,
            2,
            title,
            ha="center",
            va="center",
            fontsize=16,
            fontproperties=cn,
            color=blue,
        )
        ax.text(x, 1.32, desc, ha="center", va="center", fontsize=13, fontproperties=cn)
        if i < 3:
            ax.add_patch(
                FancyArrowPatch(
                    (x + 0.79, 2),
                    (x + 1.7, 2),
                    arrowstyle="-|>",
                    mutation_scale=16,
                    color=green,
                )
            )
    ax.plot([8.72, 8.72, 1.22], [0.99, 0.36, 0.36], color=green)
    ax.annotate(
        "",
        xy=(1.22, 1),
        xytext=(1.22, 0.33),
        arrowprops={"arrowstyle": "-|>", "color": green},
    )
    ax.text(
        5,
        0.36,
        feedback,
        fontproperties=cn,
        fontsize=13,
        color=green,
        ha="center",
        va="center",
        backgroundcolor="white",
    )
    save(name)


flow(
    "system",
    [
        ("状态感知", "/odom 位姿"),
        ("路径决策", "投影、到达与故障"),
        ("运动控制", "PID / MPC / BC"),
        ("差速底盘", "/cmd_vel"),
    ],
    "Gazebo 更新位姿并发布里程计",
)
flow(
    "learning",
    [
        ("专家示范", "MPC 执行动作"),
        ("监督回归", "43 → 32 → 32 → 1"),
        ("闭环微调", "跟踪与转向变化"),
        ("独立验证", "C 推理与限幅"),
    ],
    "闭环验证使用网络自己的上次动作",
)
fig, ax = plt.subplots(figsize=(9, 3.7))
ax.set(xlim=(-0.07, 0.4), ylim=(-0.06, 0.24), xlabel="x (m)", ylabel="y (m)")
ax.axhline(0, color=green)
ax.plot([0, 0, 0.3], [0, 0.15, 0], "o--", color=blue)
ax.annotate(
    "",
    xy=(0.15, 0.15),
    xytext=(0, 0.15),
    arrowprops={"arrowstyle": "-|>", "color": orange, "lw": 2},
)
for x, y, s in [
    (-0.05, 0.185, "车体"),
    (0.1, 0.18, "当前航向"),
    (0.22, 0.045, "前瞻点"),
    (-0.055, 0.065, "左偏"),
    (0.075, -0.04, "前瞻距离 0.30 m"),
]:
    ax.text(x, y, s, fontproperties=cn, fontsize=13)
save("geo")
fig, ax = plt.subplots(1, 2, figsize=(10, 3.7))
for mode, c in zip(["P1", "P2", "PD", "PID"], ["gray", orange, blue, green]):
    d = np.genfromtxt(root / "tuning" / f"{mode}_line.csv", delimiter=",", names=True)
    for a, k, y in zip(ax, ["ey", "w"], ["Lateral error (m)", "Yaw rate (rad/s)"]):
        a.plot(d["t"], d[k], label=mode, color=c, ls="--" if mode == "PID" else "-")
        a.set(xlabel="Time (s)", ylabel=y, xlim=(0, 9))
ax[0].legend()
save("tune")
fig, ax = plt.subplots(1, 2, figsize=(10, 3.7))
d = np.genfromtxt(root / "training/loss.csv", delimiter=",", names=True)
for k, c in [("train", blue), ("valid", orange)]:
    ax[0].semilogy(d["epoch"], d[k], label=k, color=c)
ax[0].set(xlabel="Epoch", ylabel="MSE (rad²/s²)")
ax[0].legend()
for f, c in [("valid", blue), ("closed_raw", orange), ("closed", green)]:
    d = np.genfromtxt(root / f"training/{f}.csv", delimiter=",", names=True)
    ax[1].plot(
        range(1, 41),
        1000 * d["rmse"],
        label={"valid": "MPC", "closed_raw": "BC", "closed": "BC + fine-tuning"}[f],
        color=c,
        ls="--" if f == "closed" else "-",
    )
ax[1].set(xlabel="Validation episode", ylabel="RMSE (mm)")
ax[1].legend()
save("loss")
fig, ax = plt.subplots(1, 2, figsize=(10, 3.8))
for name, c in zip(["pid", "mpc", "bc"], [orange, blue, green]):
    for a, r in zip(ax, ["turn", "sine"]):
        d = np.genfromtxt(
            root / f"gazebo/{name}_{r}_center.csv", delimiter=",", names=True
        )
        a.plot(d["t"], 1000 * d["ey"], label=name.upper(), color=c)
        a.set(xlabel="Time (s)", ylabel="Lateral error (mm)", title=r.capitalize())
ax[0].legend()
save("center")
