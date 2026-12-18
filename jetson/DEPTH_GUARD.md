# DCW2 单目深度保护（地面实验）

只改特征点的深度估计，不改位姿输出比例，也不把终点拉回原点。仅适用于单目 + IMU、固定外参和时间偏移、有效场景在 10 cm 以外的台架。

## 这次改了什么

- 视差太小时，先保留深度初值，不把它标成已测得的距离。参与优化的特征要有两次足够的视差，才允许更新深度。
- 已有深度的特征在每轮优化时增加软约束（逆深度变化 0.5% 对应 1 个残差单位），避免深度突然缩小。这个约束不直接写入下一轮的边缘化先验。
- 三角化得到的无效深度重新给初值；优化后非有限或不超过 10 cm 的深度，不进入后续边缘化。

## 单独试用

只在新的工作空间编译。不要覆盖正式安装，不启动定位转发或飞控融合。

```bash
mkdir -p "$HOME/vins_guard_ws/src" &&
git clone -b codex/dcw2-depth-guard --single-branch \
  https://github.com/TodayCG/VINS-Fusion-ROS2-jazzy.git \
  "$HOME/vins_guard_ws/src/VINS-Fusion-ROS2-jazzy" &&
cd "$HOME/vins_guard_ws/src/VINS-Fusion-ROS2-jazzy" &&
bash jetson/build.bash
```

在新终端中设置实验环境，再启动隔离的离线回放：

```bash
source /opt/ros/jazzy/setup.bash &&
source "$HOME/vins_guard_ws/install/setup.bash" &&
source "$HOME/vins_guard_ws/src/VINS-Fusion-ROS2-jazzy/jetson/env.bash" &&
export VINS_GUARD_DEPTH=1
```

`env.bash` 已开启 `VINS_HOLD_WEAK_DEPTH=1`。若不设置 `VINS_GUARD_DEPTH=1`，则保留原算法。切换开关后需重启节点。

## 怎么判断往返有没有通过

在源码根目录执行。下方时间只适用于本轮录包，其他录包请换成自己的时间。`--origin` 是第一张图像的源时间戳，`--windows` 依次是起点、折返点、返回后静置的起止秒数。

```bash
python3 jetson/check_round_trip.py /path/to/vins.log \
  --origin 1797573144.868228 --windows 80 90 116 126 152 162 \
  --target-cm 50 --leg-error-cm 5 --closure-cm 2 --drift-mm 20 --gap-ms 200
```

| 检查项目 | 通过标准 |
| --- | --- |
| 去程、返程的水平距离 | 各 45～55 cm |
| 回到起点的水平误差 | ≤ 2 cm |
| 三段静止时各自的三维最大间距 | ≤ 20 mm |
| 测试期间相邻位姿源时间戳间隔 | ≤ 200 ms |

三段位置取各轴中位数。退出码：`0` 通过，`1` 超标，`2` 无法判定。源时间戳间隔不能代表实时延迟。录包不随仓库分发。

## 50 cm 录包回放结果

同一份 DCW2 录包，按 50 cm 标记评估，不是外部动捕真值。每轮 1,508 条位姿。每种起播时间下，两个实验版本的位姿源时间戳逐条相同。所有版本都开启 `VINS_HOLD_WEAK_DEPTH` 和 `VINS_REBUILD_GRAVITY`。

| 版本 | 起播偏移 | 去程 | 返程 | 回到起点误差 | 最大静止间距 | 判定 |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| 正式版 `4008702` | 53 s | 1.00 cm | 5.13 cm | 4.12 cm | 0.49 mm | 未通过 |
| 初版 `7da873b` | 53 s | 48.99 cm | 49.00 cm | 0.97 cm | 4.13 mm | 通过 |
| 初版 `7da873b` | 53.034 s | 45.11 cm | 43.39 cm | 1.97 cm | 4.09 mm | 未通过 |
| 当前实验版 | 53 s | 50.29 cm | 50.29 cm | 1.14 cm | 4.16 mm | 通过 |
| 当前实验版 | 53.034 s | 46.98 cm | 45.50 cm | 1.74 cm | 5.41 mm | 通过 |

- 两个起播偏移选中了不同的图像帧。当前实验版两轮均以 1 倍速回放 113 秒，预读队列 480，启动等待 1 秒，源时间戳最大间隔分别为 71.18 和 72.92 ms。
- 初版逆深度软约束为 1%，当前为 0.5%。初版 53 秒起播还出现过回放预读不足（队列 120），不能把差异全部归因于约束强度。
- **仍需实机验证**：这份录包参与了调试，不算两次独立测试。第二种起播方式返程仅比下限高 0.50 cm。不能据此开启飞控融合。

## 模拟回归

两组各 72 秒，初始化滚转 6°，像素噪声 0.25 px。模拟用三维距离，与上面的水平距离分开判定。

| 动作 | 去程 | 返程 | 回到起点误差 |
| --- | ---: | ---: | ---: |
| 前后 50 cm | 50.08 cm | 50.87 cm | 8.68 mm |
| 横移 40 cm 第一次 | 40.11 cm | 40.09 cm | 2.19 mm |
| 横移 40 cm 第二次 | 39.89 cm | 40.28 cm | 4.16 mm |

两组均无求解失败、无超过 200 ms 的位姿接收间隔。检查脚本的单元测试：`python3 -B -m unittest discover -s jetson -p 'test_*.py'`。
