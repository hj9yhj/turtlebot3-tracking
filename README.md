# TurtleBot3 轨迹跟踪实验

TurtleBot3 Burger 偏离直线15cm后，哪种控制器能更快回到线上？在 ROS 2 Humble 与 Gazebo Classic 的直线左偏工况中，前瞻点 PID、线性 MPC 和行为克隆（BC）首次将偏差减至1cm以内分别用时4.95s、2.40s和2.30s。每个工况只运行一次，数据来自单车仿真。详见[工况与分析](项目说明.md)。

[项目说明](项目说明.md) · [演示视频](docs/demo.mp4) · [离线演示入口](00-打开查看.html) · [验证记录](docs/verification.md)

**V2 正式实验与新版演示**　[新旧实验对比](results/optimization/comparison.md) · [逐项对照](results/optimization/pairs.csv) · [实测汇总](results/gazebo/summary.csv) · [测试记录](results/tests.log)

PID 保持原样。MPC 重新选取代价权重，BC 用新 MPC 生成的数据重新训练并做闭环微调。下文及演示中的 BC 均指该微调版本。

![PID、MPC和BC跟踪同一S形路线的演示结果](docs/demo-comparison.png)

## 在其他设备上查看

下载并解压仓库后，用浏览器打开根目录的 `00-打开查看.html`，即可按实验步骤跳转播放[4分21秒演示视频](docs/demo.mp4)。也可以直接在仓库中查看[实验图表](results/optimization/comparison.png)与[结果汇总](results/gazebo/summary.csv)。查看这些结果无需安装 ROS。

要运行仿真，请在装有下方依赖的 Ubuntu 22.04 设备上解压完整项目。进入包含 `demo.sh` 的目录运行 `bash demo.sh`，可从任意路径启动。下文的 `~/Projects/turtlebot3-tracking` 是示例安装位置。压缩包包含模型、求解器源码和实验记录，构建目录由新设备自动生成。

## 课堂一键演示

若使用上面的示例安装位置，可在桌面终端执行下方命令。脚本自动加载 ROS 2 环境，首次在未构建的工作空间运行时会先编译。

```bash
bash ~/Projects/turtlebot3-tracking/demo.sh
```

打开后先选路线。拖动滑块或在右侧输入数值，预览会自动更新。绿色箭头表示小车初始位置与朝向，橙色圆环标记终点，网格每格 0.5m。路径全长按弧长计算，预计时间按固定速度和停车距离估算。

| 路线 | 默认几何参数 | 默认起步 |
|---|---|---|
| 直线 | 长度 4m | 左偏 15cm |
| 90° 左弯 | 入弯和出弯直线各 1m，半径 1m | 居中 |
| U 形弯 | 入弯和出弯直线各 1m，半径 0.75m | 居中 |
| S 形路线 | 水平跨度 4m，振幅 0.30m，波长 4m | 左偏 15cm |

起始航向默认 0°。偏移和航向左正右负。四条路线的起始偏移可设为 −50.0～+50.0cm（含两端）。全程使用同一停车保护阈值，横向偏差的绝对值超过 60cm 时停车。各路线分别记住当前会话中的设置，“恢复默认参数”会重置当前路线以及共用的速度和频率。点击“开始仿真”后同时运行三组独立的 Gazebo Classic 物理仿真，每辆 Burger 使用一种控制器。演示窗口按仿真时间对齐三组里程计，显示实时俯视图、误差曲线和统计表。橙色宽线为控制器的参考路径，蓝、紫、青色细线分别对应 PID、MPC 和 BC。三组仿真都在后台运行，无需开启三个 Gazebo 图形客户端。

**速度和频率**　四种路线共用行驶速度（0.05～0.22m/s，步长 0.01）和控制频率（10～30Hz，步长 1）。切换路线时保留这两个值。三种控制器同时使用所选参数。按 P 修改，确认后重新开始一轮。窗口显示每步的时间、理论行驶距离和预计用时。每轮 summary.csv 保存 speed_m_s 与 frequency_hz，速度指令与实际仿真时间戳分别见各算法 CSV 的 v 和 t 列。

默认 0.15m/s、20Hz 与正式实验相同。PID 的微分和积分采用设定周期，MPC 重新计算预测矩阵，MPC 和 BC 都以每步速度乘周期的距离采样未来 40步路径。预测时长为 40 除以频率，角速度每步变化上限仍为 0.10rad/s。BC 权重仅在默认条件下训练，其它组合用于扩展演示。

例如运行 `bash demo.sh --route sine --speed 0.20 --frequency 25`，控制周期为 40ms，每步预计行驶 8mm。单车 ROS 启动使用 `speed:=0.20 frequency:=25.0`。批量实验脚本 batch.py 的 --speed 仍表示仿真加速倍率。


![U 形路线设置与预览](docs/uturn.png)

**打开实时三维视图**　仿真进行时，双击 PID、MPC 或 BC 卡片里的轨迹图即可查看对应的 Gazebo 场景。窗口左上方显示算法名称、橙色目标路径和青色实际轨迹。按 Q 关闭三维窗口并回到对比界面，仿真会继续运行。一次查看一个场景，按 Q 返回后可再双击另一张图。该算法结束或切换路线时，三维窗口自动关闭。整轮结束后按 R 重跑。退出演示平台请按 Esc。

点击“路径设置”或按 P 可更换路线。“返回”不影响仿真，确认“停止本轮并开始”会中止尚未完成的一轮。完成后自动显示本轮结果，窗口保留到退出。F11 切换全屏，结束后按 R 重跑，Esc 退出。每轮都在 results/demo 下创建时间戳目录，包含原始日志、实际使用的参考路径、summary.csv 和 comparison.png。若有故障，面板会保留部分数据并显示原因。可用 `python3 scripts/check_demo.py results/demo/本轮目录名` 独立核对成功工况的统计。

- 带参数启动会跳过选择窗口。例如 `bash demo.sh --route uturn --radius 0.6 --entry 1.2 --exit-length 0.8` 或 `bash demo.sh --route sine --span 4 --amplitude 0.2 --wavelength 2`。直线用 `--route line --span 4`，左弯用 `--route turn`。命令行 `--offset` 单位为米，界面单位为厘米。加 `--auto-close` 保存后自动关闭。
- 演示表只统计本轮同一工况的三个实跑结果。汇总表使用 45次正式试验，统计范围不同。控制耗时受电脑负载影响。
- 桌面展示使用系统 Python 3 和 PyQt5。若换机，除下文依赖外还需 `python3-pyqt5` 和中文字体 `fonts-noto-cjk`。如解压时丢失可执行权限，可用 `bash ~/Projects/turtlebot3-tracking/demo.sh`。

## 直接运行

在已装好 ROS 2、Gazebo 和编译依赖的 Ubuntu 22.04 中打开 Bash 终端。项目带有权重及 OSQP 生成的 C 源码。单次仿真无需安装 PyTorch 或单独编译 OSQP。

```bash
cd ~/Projects/turtlebot3-tracking
source /opt/ros/humble/setup.bash
colcon build --base-paths src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source scripts/env.sh
ros2 launch course_tracking tracking.launch.py controller:=bc route:=sine offset:=0.15 output:=demo.csv
```

默认无界面。看到 `bc ended: goal` 后系统自动退出，最后一行的 v、w 都应为零。每次单独运行时换一个 output 文件名，以免覆盖之前的结果。使用图形界面可执行

```bash
LIBGL_ALWAYS_SOFTWARE=1 __GLX_VENDOR_LIBRARY_NAME=mesa ros2 launch course_tracking tracking.launch.py controller:=bc route:=sine offset:=0.15 gui:=true output:=gazebo-demo.csv
```

### 在 Gazebo 中比较两条线

`gui:=true` 即可在地面上看到橙色宽线（目标路径）和随小车更新的青色细线（里程计轨迹）。示例让小车左偏 15cm，方便观察回线过程。可改用 `route:=turn` 或 `route:=line`。去掉 offset 即居中出发。叠加 `rviz:=true` 可同时打开 RViz。任务结束会自动停车并关闭窗口。

![Gazebo 轨迹对比](docs/gazebo-paths.png)

src/course_tracking/src/overlay.cpp 仅加载到 gzclient。它从 /reference_path 和 /actual_path 读取与 RViz 相同的坐标，在当前空场景中 odom 与世界坐标重合。相机初始自动俯视全程，之后可手动缩放。为避免遮挡，窗口隐藏蓝色激光扇面，激光传感器仍在运行。路径没有碰撞体。默认无界面和批量评测均不启动此插件。

显示环境需支持 GLX。实测本机默认显示环境曾在创建 GLX 上下文时失败，已在独立 Xvfb 显示上用 Mesa 软件渲染验证 Gazebo 与 RViz，录像保存在 docs/media。无窗口模式自动移除子进程的 DISPLAY。RViz 固定坐标系 odom，橙色为参考，青色为实测。

| 参数 | 取值 |
|---|---|
| controller | pid（默认）、mpc、bc |
| route | line（默认）、turn、uturn、sine |
| span、amplitude、wavelength | 直线长度或正弦水平跨度、正弦振幅和波长（m） |
| radius、entry、exit_length | 圆弧半径、入弯直线、出弯直线长度（m）。单独用 ros2 launch 时三者默认为 1m |
| offset、yaw_deg | 相对起点切线的横向偏移（−0.50～+0.50m）和航向偏差（°），向左为正 |
| case_id、output | 单次标识与输出路径，默认 single 和 run.csv |
| weights | 默认加载安装目录中 model/bc.bin，仅 BC 读取 |
| world、gui、rviz | 默认 TurtleBot3 empty_world.world，两个窗口默认关闭 |

每个新终端在项目根目录执行 `source scripts/env.sh`。默认本地 ROS 域 80，Gazebo 端口为 14000 加域号。已有实例时先指定不同的 ROS_DOMAIN_ID 再加载环境。仅用于仿真，请勿接到实体底盘。

## 测试和复现

```bash
cd ~/Projects/turtlebot3-tracking
bash scripts/test.sh
# 重新运行两套各 45 次实验，使用新建结果目录
JOBS=4 bash scripts/reproduce.sh
```

test.sh 分别在独立 CMake 和 ROS 构建中跑相同的六组测试，核验训练集划分、标准化、C 与 NumPy 一致性、40次独立闭环，并从两套已存 CSV 重算指标。它不重跑 Gazebo。reproduce.sh 先做以上检查，再启动两套新实验。磁盘已有同名工况时 batch.py 拒绝覆盖。按需单独执行

```bash
source scripts/env.sh
python3 scripts/batch.py offline --out results/my-offline
python3 scripts/analyze.py results/my-offline
python3 scripts/batch.py gazebo --jobs 4 --speed 2 --domain 85 --out results/my-gazebo
python3 scripts/analyze.py results/my-gazebo
```

每个进程运行一个空场景和一辆车，每次重建仿真。四路并行时使用域 85 至 88。正式评测只将空场景目标物理更新率改成 2000Hz，步长仍为 0.001s。单实例原速复跑可用 `--jobs 1 --speed 1`。结束原因以 CSV 为准，Gazebo 自身的退出信息另见同名 log。机器负载会影响时延和调度。

### 换一台机器

建议使用 Ubuntu 22.04 x86_64、ROS 2 Humble Desktop、Python 3.10 和 GCC 11。已配置 ROS 软件源时，按缺失情况安装

```bash
sudo apt install python3-pyqt5 fonts-noto-cjk build-essential cmake pkg-config libgazebo-dev libogre-1.9-dev qtbase5-dev ros-humble-gazebo-dev python3-colcon-common-extensions ros-humble-gazebo-ros-pkgs ros-humble-turtlebot3-gazebo ros-humble-turtlebot3-description ros-humble-robot-state-publisher ros-humble-rviz2
python3 -m pip install --user numpy==2.2.6 matplotlib==3.10.8
```

完整 Python 依赖列于 requirements.txt。仅制作视频和中文图时还需 FFmpeg、Pillow、fonts-noto-cjk。若现有 ROS 应用要求旧版 NumPy，可在独立虚拟环境内执行数据脚本。机器及软件版本见 results/environment.txt。

### 离线训练

以下步骤不依赖 ROS。重新训练会写入 results/training 以及源码树的模型目录，建议在解压副本中操作，方便保留正式实验对应的权重。

```bash
cmake -S src/course_tracking -B build/offline -DOFFLINE=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/offline -j4
ctest --test-dir build/offline --output-on-failure
bash scripts/retrain.sh
```

训练使用 PyTorch 2.6、单 CPU 线程、种子 42、Adam、学习率 0.001、批量 128。50个路径参数组按 40 / 10 划分，每组四种初态。train.txt 和 valid.txt 保存输入清单，配套 CSV 记录步数、终止原因和 RMSE，bin 每行是 43个特征及 1个执行标签，均为小端 float32。训练集提供均值和标准差。监督训练第 65轮验证损失最小，第 75轮停止。纯 BC 保存在 results/training/candidate.bin。输入增益校准后，在训练路线片段上以 115步可微近似模型微调网络，损失兼顾监督误差、跟踪误差、动作变化及直线零偏。以独立开发工况的闭环表现选择检查点。全部 19,879个验证输入的最终 C 与 PyTorch 最大绝对差为 2.98×10⁻⁷rad/s。两版 BC 各自通过 40条闭环验证。训练集、验证集、开发集和正式测试按路径参数隔离。

若需复查 MPC 选参，先构建离线程序，安装 requirements.txt 中的 OSQP 与 SciPy，依次运行 `OPENBLAS_NUM_THREADS=1 python3 scripts/search_mpc.py --initial` 和 `OPENBLAS_NUM_THREADS=1 python3 scripts/search_mpc.py`。候选求解器只写入 build/opt。入选参数在 src/course_tracking/config/controller.json 中，按此配置重新生成正式求解器可运行 `python3 scripts/generate_qp.py`，再重新构建。

**正式实验与新版演示的核验**　解压后先在项目根目录运行 `python3 scripts/compare.py`。该脚本用原始 baseline.sha256、frozen.sha256 核对 results/optimization/v2-source 下的 7个归档文件，用 demo.sha256 核对当前源码树的对应文件，再比较实验条件和 15条 PID 离线轨迹。归档只存校验所需的文件。修改代码、求解器或权重后，请在未修改的解压副本上执行校验。

模型目录中 metadata.json 定义特征顺序，bc.bin 以 BC01 开头，依次存储均值、标准差以及三层行优先权重和偏置。切换到 BC 时不调用 MPC。若修改预测步数、权重或训练周期，需要同步调整 tracking.hpp、tracking.cpp、control.h、训练脚本与 scripts/generate_qp.py，重新生成求解器后重训。默认无需运行生成脚本。重新安装模型后再启动 ROS。

## 工程结构与评测口径

- src/course_tracking/src/node.cpp 订阅 /odom，使用仿真时钟，发布 /cmd_vel、/reference_path 和 /actual_path。里程计数据过期、非有限、模型无效、超时、偏离或求解错误均终止并发零速。
- tracking.cpp 生成路线、按弧长插值、计算投影和误差、更新 OSQP 向量。sim.cpp 与 ROS 共用 Task、限幅器和 MPC。control.c 实现 PID 和 43→32→32→1 网络推理。
- 正式实验控制周期 50ms，速度 0.15m/s，前瞻 0.30m，角速度上限 0.8rad/s，每步最多变化 0.10rad/s。PID 增益为 2.2、0.02、0.12。MPC 横向、航向和动作变化的二次代价权重依次为 4900、25、200。
- 4m 直线、两端各接 1m 直线的半径 1m 左转四分之一圆、振幅 0.30m 且波长 4m 的单周期正弦线。初态为居中、左右 0.15m、航向左右 10°。初始误差由变换参考线产生。
- 到达要求剩余弧长和终点距离均 ≤ 0.10m。时间上限为 1.5 × 路径长度 / 设定速度 + 5s。正式实验时横向偏差限值为 0.50m。当前代码允许初始偏移 ±0.50m，全程横向偏差超过 0.60m 才因偏离路径停车。使用 reproduce.sh 复跑时采用当前代码。算法耗时使用单调时钟，从公共状态就绪到最终限幅，排除投影、通信、绘图与写盘。
- results/gazebo 为正式实验，results/offline 为运动学测试。config.json 固化工况和模型摘要。trials.csv 为每次结果，summary.csv 按路线及整体分组，failures.csv 单列失败。误差使用含结束行的单次统计量等权平均，时延汇总所有配对成功的运动周期，动作统计排除停车。clipped 表示修正超过 10⁻⁶rad/s，active 为距任一限制不超过 10⁻⁵，outside 为原始指令幅值超界。
- 在项目根目录运行 `python3 scripts/video.py` 使用 results/gazebo 的 V2 正式日志和 docs/media 的新录屏重建视频。视频 00:34 展示路径选择，00:42 的同屏实录与文档截图对应 results/demo/20261219-220810-588775。另附两轮直线 ±50cm 边界测试。这三轮均不纳入正式统计。results/recheck 保留旧版复跑，V2 复核见 results/optimization/recheck。

## 正式结果 · V2

| 方法 | 成功 | 横向 RMSE / mm | 平均计算 / μs | P95 / μs | 平均每步角速度变化 / (rad/s) |
|---|---:|---:|---:|---:|---:|
| PID | 15/15 | 21.153 | 1.21 | 1.87 | 0.002460 |
| MPC | 15/15 | 13.286 | 283.88 | 717.91 | 0.003798 |
| BC＋闭环微调 | 15/15 | 13.210 | 7.17 | 10.54 | 0.003746 |

整体横向 RMSE 相对 PID 下降 37.19%（MPC）和 37.55%（BC）。三条路线分别取平均，BC 都略低于 MPC。逐个工况对比，BC 有 10次误差更低，5次更高。平均差为 0.076mm。每个条件只测一次，无法判断这么小的差距能否稳定复现。BC 平均计算时间约为 MPC 的 1/39.6。PID 计算最快，转向变化也最小。三种控制器的单步计算耗时都没有超过 50ms。

![本次实验对比](results/optimization/comparison.png)

**异常记录**　PID 右偏入弯到达并停车后，仿真服务器退出超时。PID 左偏入弯有一次 60ms 控制间隔，PID 居中正弦有相邻 60ms 和 40ms 间隔。三组另行原速复核均正常，记录见 [recheck](results/optimization/recheck)。正式结果保留全部首轮记录。Matplotlib 可能给出可选 Axes3D 警告，本项目只绘制二维图。

**来源**　沿用课程仓库 ai-unmanned-systems-course 的 src/course_ugv/launch/classic_world.launch.py 启动结构，改用 Burger 和空场景，新增跟踪节点。参考版本 8533c725b32a1d79bb24771ffdb5b8bd0ae3aba8，许可证见 docs/COURSE_LICENSE。嵌入式 OSQP 1.0.5 及其许可证在 src/course_tracking/solver。项目独立于原课程目录。

## 记录说明

为保护隐私，公开版日志将原计算机的用户名替换为 robot。CSV、模型权重、程序及归档校验值保持原样。正式实验模型的摘要以 results/gazebo/config.json 为准，results/environment.txt 末行保留的是旧版模型的摘要。
