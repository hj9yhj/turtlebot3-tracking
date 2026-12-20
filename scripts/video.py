"""Build the narrated-by-caption demonstration from measured Gazebo logs and screen captures."""

import csv
import json
import math
import subprocess as sp
from functools import lru_cache
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

root = Path("results/gazebo")
cfg = json.loads((root / "config.json").read_text())
assert cfg["version"] == 2 and cfg["qp"] == [4900, 25, 200]
trials = list(csv.DictReader((root / "trials.csv").open()))
assert len(trials) == 45 and all(r["reason"] == "goal" for r in trials)
summary = list(csv.DictReader((root / "summary.csv").open()))[:3]
assert [r["mode"] for r in summary] == ["pid", "mpc", "bc"]
assert all(r["route"] == "all" and int(r["pairs"]) == 15 for r in summary)
W, H, F = 1280, 720, 15
white, muted, accent = "#f3fafb", "#a4bace", "#56d7c8"
colors = ["#ffb861", "#8ebdff", accent]
modes = ["pid", "mpc", "bc"]
out = sp.Popen(
    [
        "ffmpeg",
        "-v",
        "error",
        "-y",
        "-f",
        "rawvideo",
        "-pixel_format",
        "rgb24",
        "-s",
        "1280x720",
        "-r",
        str(F),
        "-i",
        "-",
        "-c:v",
        "libx264",
        "-threads",
        "4",
        "-crf",
        "18",
        "-preset",
        "veryfast",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        "docs/.demo-v2.mp4",
    ],
    stdin=sp.PIPE,
)


@lru_cache(None)
def font(size):
    return ImageFont.truetype(
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", size, index=2
    )


def label(im, x, y, s, size=24, c=white):
    ctx = ImageDraw.Draw(im)
    while ctx.textlength(s, font=font(size)) > W - x - 45 and size > 17:
        size -= 1
    assert ctx.textlength(s, font=font(size)) <= W - x - 32, s
    ctx.text((x, y), s, font=font(size), fill=c, anchor="lm")


def page(tag, title, caption):
    im = Image.new("RGB", (W, H), "#0d1c2e")
    label(im, 58, 44, "TURTLEBOT3    /    " + tag, 20, accent)
    label(im, 55, 110, title, 42)
    ImageDraw.Draw(im).line((56, 618, 1224, 618), fill="#39546c", width=2)
    label(im, 56, 662, caption, 26)
    return im


def send(im, n=1):
    buf = im.tobytes()
    for _ in range(n):
        out.stdin.write(buf)


def card(tag, title, lines, footer, duration):
    im = page(tag, title, footer)
    for i, (a, b) in enumerate(lines):
        y = 235 + i * 128
        label(im, 58, y, a, 34, colors[i])
        label(im, 325, y, b, 29)
    send(im, duration * F)


card(
    "01    /    轨迹跟踪实验     V2",
    "小车向左偏了 15 厘米，谁能更快回到线上？",
    [
        ("PID", "瞄准前方 30 厘米处的目标点，按方向差修正转向。"),
        ("MPC", "预测未来 40 步的误差，每次执行第一步。"),
        ("BC", "先模仿 MPC，再做闭环微调，运行时独立转向。"),
    ],
    "同一款 Burger 底盘，固定线速度 0.15 m/s，每 50 ms 更新一次角速度。",
    11,
)


def clip(name, n, start, title, footer, filt, w, h, text=None):
    base = page("02    /    仿真实录", title, footer)
    pos = (56, 165) if text else ((W - w) // 2, 158 + (447 - h) // 2)
    if name in ("trio", "picker"):
        base = Image.new("RGB", (W, H), "#0d1c2e")
        pos = ((W - w) // 2, 0)
        label(base, 55, 682, footer, 24)
    if text:
        for i, (key, desc) in enumerate(text):
            label(base, 817, 212 + i * 131, key, 23, colors[i])
            label(base, 817, 258 + i * 131, desc, 24)
    proc = sp.Popen(
        [
            "ffmpeg",
            "-v",
            "error",
            "-ss",
            str(start),
            "-i",
            f"docs/media/{name}.mp4",
            "-vf",
            filt,
            "-frames:v",
            str(n * F),
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-",
        ],
        stdout=sp.PIPE,
    )
    for _ in range(n * F):
        buf = proc.stdout.read(w * h * 3)
        assert len(buf) == w * h * 3
        base.paste(Image.frombytes("RGB", (w, h), buf), pos)
        send(base)
    assert proc.wait() == 0


clip(
    "gazebo",
    13,
    1,
    "Gazebo 中的 S 形回线",
    "橙色是目标曲线，青色是小车走过的轨迹。BC 先向右纠偏，再跟随弯道。",
    "crop=970:418:270:50,scale=1030:444",
    1030,
    444,
)
clip(
    "rviz",
    10,
    14,
    "从里程计观察实际轨迹",
    "RViz 显示 BC 的另一次运行。彩色曲线来自同一坐标系中的两条路径。",
    "crop=830:516:154:220,scale=714:444",
    714,
    444,
    [
        ("感知", "从 /odom 读取位姿"),
        ("决策", "投影到路径并检查终点"),
        ("控制", "向 /cmd_vel 发布速度"),
    ],
)
clip(
    "picker",
    8,
    0,
    "",
    "四种路径均可预览。起始偏移可设到 ±50 cm，行驶中横向偏差超过 60 cm 时停车。",
    "scale=816:646",
    816,
    646,
)
clip(
    "trio",
    30,
    0,
    "",
    "S 形左偏 15 cm 的单次演示。双击轨迹图打开 Gazebo，按 Q 返回。正式统计见后文。",
    "scale=1080:646",
    1080,
    646,
)
card(
    "03    /    参数与训练",
    "如何让预测控制器更快纠偏？",
    [
        ("固定 PID", "比例、积分和微分增益保持 2.20、0.02、0.12。"),
        ("调整 MPC", "横向、航向和动作变化的权重改为 4900、25、200。"),
        ("训练 BC", "160 条轨迹用于训练，另用 40 条轨迹验证闭环。"),
    ],
    "在 75 个独立开发工况上选参，正式实验数据不参与训练或选模。",
    12,
)
card(
    "03    /    实验设计",
    "3 条路线 × 5 种初态 × 3 种控制器",
    [
        ("路线", "直线、90° 左弯和 S 形。"),
        ("初态", "居中、左右偏移 15 cm、航向偏转 ±10°。"),
        ("统一限制", "角速度不超过 0.8 rad/s，每步变化不超过 0.10 rad/s。"),
    ],
    "接下来回放 9 次正式实验，每段压缩至 14 秒。右侧显示原始仿真时间。",
    11,
)
for idx, (route, state, title, tips) in enumerate(
    [
        (
            "line",
            "left",
            "直线，初始左偏 15 cm",
            [
                "PID 首步向右转。到 4.95 秒，横向偏差首次小于 10 mm。",
                "MPC 在 2.40 秒首次回到 10 mm 以内，比 PID 早 2.55 秒。",
                "BC 在 2.30 秒首次回到 10 mm 以内，运行时没有 MPC 接管。",
            ],
        ),
        (
            "turn",
            "center",
            "左弯，居中出发",
            [
                "PID 在弧长 0.761 m 处开始明显左转。圆弧从 1 m 处开始。",
                "MPC 在 0.914 m 处开始明显左转，居中入弯误差最低。",
                "BC 在 0.925 m 处开始明显左转。三者都以角速度首次超过 0.01 rad/s 为标志。",
            ],
        ),
        (
            "sine",
            "center",
            "S 形，居中出发",
            [
                "弯道换向时观察横向误差的正负变化。",
                "预测窗口随车移动，角速度随曲率由负转正。",
                "居中 S 形中，BC 的 RMSE 为 0.065 mm，MPC 为 0.045 mm。",
            ],
        ),
    ]
):
    for j, m in enumerate(modes):
        c = colors[j]
        d = np.genfromtxt(root / f"{m}_{route}_{state}.csv", delimiter=",", names=True)
        base = page(
            f"04    /    日志回放    {3 * idx + j + 1} / 9",
            title + "    ·    " + m.upper(),
            tips[j],
        )
        label(base, 57, 185, "虚线为参考轨迹，彩色实线为实际轨迹", 21, muted)
        rms = 1000 * np.sqrt(np.mean(d["ey"] ** 2))
        label(base, 825, 561, f"全程 RMSE     {rms:.3f} mm", 25, c)
        for i, t in enumerate(["仿真时间", "横向误差", "角速度"]):
            label(base, 825, 187 + 118 * i, t, 21, muted)
        xmin, xmax = d["ref_x"].min(), d["ref_x"].max()
        ymin, ymax = d["ref_y"].min(), d["ref_y"].max()
        k = min(650 / (xmax - xmin), 310 / max(0.1, ymax - ymin))

        def points(x, y, xmin=xmin, xmax=xmax, ymin=ymin, ymax=ymax, k=k):
            return list(
                zip(
                    398 + (x - (xmin + xmax) / 2) * k, 401 - (y - (ymin + ymax) / 2) * k
                )
            )

        ref = points(d["ref_x"], d["ref_y"])
        line = points(d["x"], d["y"])
        draw = ImageDraw.Draw(base)
        for n in range(0, len(ref), 14):
            draw.line(ref[n : n + 9], fill="#bea989", width=9)
        for f in range(14 * F):
            n = round((len(d) - 1) * f / (14 * F - 1))
            im = base.copy()
            draw = ImageDraw.Draw(im)
            draw.line(line[: n + 1], fill=c, width=4)
            x, y = line[n]
            a = d["yaw"][n]
            draw.polygon(
                [
                    (x + r * math.cos(a + b), y - r * math.sin(a + b))
                    for r, b in [(18, 0), (12, 2.4), (12, -2.4)]
                ],
                fill=c,
                outline=white,
            )
            for i, value in enumerate(
                [
                    f"{d['t'][n]:.2f} s",
                    f"{d['ey'][n] * 1000:+.2f} mm",
                    f"{d['w'][n]:+.4f} rad/s",
                ]
            ):
                label(im, 825, 237 + 118 * i, value, 34)
            send(im)
card(
    "05    /    正式结果",
    "45 次全部到达，精度和计算时间如何？",
    [
        (
            r["mode"].upper(),
            f"横向 RMSE   {1000 * float(r['rmse']):.3f} mm       平均计算时间   {float(r['mean_us']):.2f} μs",
        )
        for r in summary
    ],
    "RMSE 按 15 个工况等权平均。计算耗时不含通信、绘图、写盘和公共投影。",
    14,
)
rows = list(csv.DictReader((root / "summary.csv").open()))
card(
    "05    /    分路线结果",
    "每条路线的五个起点取平均",
    [
        (
            name,
            "       ".join(
                f"{m.upper()}   {1000 * float(next(r['rmse'] for r in rows if r['route'] == route and r['mode'] == m)):.3f}"
                for m in modes
            ),
        )
        for route, name in zip(("line", "turn", "sine"), ("直线", "左弯", "S 形"))
    ],
    "单位为 mm，数值越小越好。三条路线的平均误差都以 BC 最低，逐项结果有差异。",
    12,
)
card(
    "06    /    结论",
    "BC 的主要优势是计算开销小",
    [
        ("精度", "相比 PID，MPC 和 BC 的平均误差下降 37.19% 和 37.55%。"),
        ("逐项对比", "BC 有 10 次误差低于 MPC，三种居中起步均由 MPC 领先。"),
        ("计算开销", "BC 平均耗时为 MPC 的 2.53%。PID 计算最快，转向最平缓。"),
    ],
    "BC 平均领先 MPC 0.076 mm。每个工况仅测一次，尚不能断言优势能稳定复现。",
    14,
)
out.stdin.close()
assert out.wait() == 0
Path("docs/.demo-v2.mp4").replace("docs/demo.mp4")
