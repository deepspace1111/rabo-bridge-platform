# 方块金字塔任务（子工作区）

本目录是 `/home/liboshi/robot/sub_workspace/work/pyramid_task/`，属于用户自己的子工作区。
父仓库 `/home/liboshi/robot` 只读引用，任何情况下不写入、不修改、不删除。

## 边界

- 所有新增文件只落在本目录内；父仓库的 `.gitignore` 之外，本目录由上层的
  `sub_workspace/.gitignore`（内容为 `*`）隐藏，不会出现在学长仓库的 `git status` 里。
- 只通过 `sys.path`（`source ./setup_humble.sh` 已设置）导入父仓库的 `robot_core`，
  不写回。
- 实体运动默认 dry-run，只有显式 `--execute` 才下发。
- 实体急停必须有人在旁值守；`Ctrl+C`、断连、软件急停都不是实体急停。

## 运行前提

```bash
cd /home/liboshi/robot
source ./setup_humble.sh
cd sub_workspace/work/pyramid_task
```

## 文件

```text
config/hand.json       O6 六通道：速度、力矩、开合预设
config/task.json       方块尺寸、层分布、下沉/抬升量、速度、执行顺序
config/waypoints.json  示教点位（当前为空，必须示教填满）
motion.py              连接、预检、关节/笛卡尔运动、手指控制（库 + CLI）
teach.py               读取当前位姿写入命名点位（只读，不运动）
jog.py                 相对当前位置的小步直线位移
reach_probe.py         位姿网格批量求逆解，验证可达性（只求解，不运动）
hand_test.py           G1：夹持 8cm 方块的参数试验
pick_place.py          pick / place 原语
build_pyramid.py       4-3-2-1 主流程
logs/                  运行日志（jsonl）
```

## 常用命令

只读检查（不使能、不运动）：

```bash
python3 motion.py check --arm right
python3 motion.py check --arm left
python3 teach.py list
```

逆解预演（只计算，不运动）：

```bash
python3 motion.py solve --arm right --position 0.30,-0.20,0.10 --euler 3.14159,0,0
```

小步位移（默认 dry-run，`--execute` 才动）：

```bash
python3 jog.py --arm right --dz -0.01 --speed 0.02
python3 jog.py --arm right --dz -0.01 --speed 0.02 --execute
```

示教（机械臂停住后执行，只读记录）：

```bash
python3 teach.py --arm right add --name above_cube_01 --note 1号方块上方5cm
```

抓放（默认 dry-run）：

```bash
python3 pick_place.py --arm right --point above_cube_01 --pick
python3 build_pyramid.py --arm right
python3 build_pyramid.py --arm right --start 1 --count 1 --execute
```

## G1 流程：O6 能否夹住 8 cm 方块

1. 人把方块放到右手虎口前，手保持张开（`python3 motion.py hand --arm right --preset open --execute`）。
2. 只读看状态：`python3 hand_test.py --arm right --stage status`。
3. 逐级闭合，一次一档，人观察是否夹住：
   ```bash
   python3 hand_test.py --arm right --position 220,200,160,160,160,160 --execute
   python3 hand_test.py --arm right --position 180,160,120,120,120,120 --execute
   ```
4. 记录能稳定夹住并保持 5 s 的那组值，写进 `config/hand.json` 的 `presets.grasp`。
5. 失败时按顺序尝试：加大力矩（`--effort`）、加深抓取、降速、换包络角。

`presets.grasp` 已由真机验证（见下），但仍需在“肘部弯曲的作业姿态”下复核一次。

### G1 实验结果（2026-12-09 实机）

| 项 | 值 |
|---|---|
| 方块 | 8 cm 硬质泡沫，表面摩擦大、有微弱弹性 |
| 速度 | `[60,60,60,60,60,60]` |
| 力矩 | `[70,70,70,70,70,70]` |
| 闭合 | `[200,180,120,120,120,120]` |
| 结果 | 拇指+食指+中指夹持稳定，竖直抬升 2 cm 无滑移，温度 30.3→31.0 °C |

两条现场结论：

1. **两指捏取方案不可行**：把中指、无名指、小指收到 0 时，中指与方块互卡，
   需要整体张开才能解脱。保留五指 120 的包络，不要为了“少接触”去收手指。
2. **零位不能当作业位**：零位时手臂几乎伸直，2 cm 竖直升却让 J1 转 -14°、J4 转 -33°、
   J6 转 +19°，属于奇异位形附近的关节窜动。所有示教点位必须在肘部弯曲的姿态下做。


## 已确认的现场事实（2026-12-09 只读检查）

- 控制器 `192.168.10.21` 连通，`model=A7_V2`，`controller_version=v1.1.2.1`。
- 双臂实时状态有效，时间戳递增；最高温度 29.3 °C（阈值 50 °C）。
- 当前工具坐标系 `Arm_Tip`，零偏移。
- 两臂均在零位附近：右臂 `pos=(-0.0009, -0.2223, -0.6082)`，左臂 `pos=(-0.0039, 0.2085, -0.6080)`，
  欧拉角接近 0，即末端竖直向下。
- 控制器时钟与主机不一致（时间戳对应 2026-05），只用于判断“是否在刷新”，不做绝对时间比较。

## G2 预探测结果（只求逆解，未运动）

姿态取 `euler=(0,0,0)`，即末端竖直向下，与零位姿态一致。

| 目标 z（base_link，米） | 可达点数 |
|---|---|
| -0.650 | 0/35 |
| -0.550 | 18/35 |
| -0.450 | 32/35 |
| -0.350 | 34/35 |

细扫竖向抓取的下边界（x、y 各 11 点）：

- z = -0.620：0/121
- z = -0.600：57/121
- z = -0.580：119/121
- z = -0.560 及以上：119~121/121

手腕绕 z 轴转 45°（`euler=0,0,0.785`）后可略微降低：z=-0.600 有 46/121，z=-0.580 有 120/121。

结论：

1. 竖直抓取的可达地板在 **z ≈ -0.60 m**，稳定区间为 z ≥ -0.58 m；到 -0.62 m 完全无解。
2. 零位时末端就在 z=-0.608，说明**机械臂基本处于伸直状态**，该处是奇异位形，逆解数值不稳定；
   真正好用的区域在 z=-0.45~-0.55、x=-0.20~+0.20、y=-0.45~-0.05。
3. 因此桌面高度（相对 base_link）必须高于约 -0.60 m，且手指还要再向下探几厘米；
   若桌面低于 -0.58 m，竖直抓取方案不成立，需要斜向接近或调整机器人高度。

## 待确认（未确认前不执行实体动作）

1. 哪只手的 O6 可用；默认右臂抓取、左腕相机观察。
2. 颜色排列是否评分，需要自动识别还是人工告知。
3. 10 块方块的初始位置是否固定（一排/网格/散放），金字塔位置是否固定。
4. 金字塔是单排 2D 还是 3D 结构。
5. 桌面相对 `base_link` 的高度，以及工作台范围。
6. 每天可投入时长、是否有人做安全值守。
7. 是否有标定板（备用视觉路线才需要）。
