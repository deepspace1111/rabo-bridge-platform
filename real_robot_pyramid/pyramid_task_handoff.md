# 交接文件：方块金字塔真机抓取任务

> 交接对象：下一个 AI 助手
> 记录时间：2026-12-09
> 当前状态：**仅完成调研与规划，尚未编写任何任务代码，尚未示教，尚未做实体运动。**
> 本文件在 Plan 模式下写成，因此只写入了 `/home/liboshi/.opencode/plan/`；`sub_workspace/` 里除占位 README 和目录外没有任务代码。

---

## 1. 一句话背景

用户要在一台 P7 双臂 + O6 灵巧手 + 左腕 Gemini2 相机的真机上，完成“抓取 8 cm 方块并搭建 4-3-2-1 四层金字塔”的任务，希望两天内完成。目标是**尽量快**，不是做通用视觉抓取。

---

## 2. 最高优先级规则（不得违反）

1. `/home/liboshi/robot` 是**别人（用户学长）的工作区**，里面还有大量未提交改动。
   **绝对不要修改、删除、格式化其中的任何文件。**
2. 所有新工作放在 `/home/liboshi/robot/sub_workspace/` 内。
   该目录有自己的 `.gitignore`（内容为 `*`），对上层 git 完全隐藏，不污染学长仓库。
3. 父工作区只读引用：可以 `read`、`grep`、通过 `sys.path` 导入 `src/robot_core`，但不得写入。
4. 实体运动默认 dry-run，只有显式 `--execute` 才发送运动。
5. 全程保留实体急停，有人值守；Ctrl+C 和软件急停不能替代实体急停。
6. 首次运行任何运动前，先检查网络、实时状态时间戳、7 关节角、温度、限位、速度、加速度。
7. 不确定坐标系、单位、接口含义时，先问用户，不要猜。

---

## 3. 环境与硬件事实

| 项目 | 值 |
|---|---|
| 系统 | Ubuntu 22.04 + ROS 2 Humble |
| 工作目录 | `/home/liboshi/robot` |
| `ROS_DOMAIN_ID` | 28 |
| P7 控制器 IP | `192.168.10.21` |
| 主机有线网口 | `192.168.10.10/24` |
| 机械臂 | 双侧 7 主动关节，固定躯干基座 |
| 末端 | 双侧 Linkerhand O6 灵巧手（每手 6 主动关节 + 5 mimic） |
| 相机 | Orbbec Gemini2，**已确认刚性固定在左腕末端**（见 `docs/calibration/README.md`） |
| 控制器网页 | `http://192.168.10.21:8000/`（README 提到；规划时未实际验证） |
| 网页手控 | `http://127.0.0.1:8081/`（由 hand-dashboard 提供） |

推荐分工：**右臂 O6 手抓取，左臂只做相机观察位**。原因：相机在左腕，若左手自己抓取会被自身遮挡；右臂抓取时左腕相机可以观察。若右手不可用，必须先和用户重新确认方案。

---

## 4. 任务参数

- 方块：**8 cm 正方体**，共 10 块。
- 层数分布：底层 4、第二层 3、第三层 2、顶层 1。
- 用户说“摆放方式确定、位置确定”，但**颜色排列方式未知**。
- 推荐按**单排 2D 金字塔**理解：
  - 每层错开 4 cm；
  - 底层 x = 0, 8, 16, 24 cm；第二层 4, 12, 20；第三层 8, 16；顶层 12；
  - 方块中心 z（相对桌面）= 4 / 12 / 20 / 28 cm；
  - 总宽 32 cm，总高 32 cm。
- 上述几何是**规划假设**，开工前必须让用户确认（也可能是 3D 金字塔）。

---

## 5. 已定的技术路线（决策记录）

**采用“示教 + 回放”的固定点位方案，相机只做颜色识别/结果校验，不做完整 3D 视觉闭环。**

理由：

1. 位置固定，示教点位最直接。
2. 手眼标定代码虽全，但**没有任何真实样本**，棋盘参数也未确认；完整标定 + 3D 定位至少一天且精度不保证。
3. 堆叠要求毫米级重复精度，关节/位姿回放的可重复性通常优于开环视觉 IK。
4. 正方体无朝向问题（除非颜色面有要求）。
5. 两天时间下，可靠性优先于通用性。

备选路线（仅当固定点位不可行时）：左腕相机 + 手眼标定 + 3D 定位 + 视觉伺服。时间风险很高。

---

## 6. 三个成败门槛（按顺序验证）

### G1 抓取可行性（第一天上午必须做）

- O6 手能否稳定夹住 8 cm 方块并抬起保持 5 s。
- 使用 `python3 apps/robotctl.py hand-dashboard --arm right --execute`，网页 `http://127.0.0.1:8081/`。
- 找到：预抓取值、夹紧值、速度、力矩、抓取深度。
- 参考手势配置 `config/gestures/o6_right.json`：`fist=[102,18,0,0,0,0]`，`opened=[250,250,250,250,250,250]`，speed/effort 均为 80。
- 不通过时：加深抓取、换包络抓法、加防滑材料、降速；仍不行则和用户讨论换手/换物。

### G2 运动可达性

- 所有抓取点/放置点 IK 可达，且能保持竖直向下的抓取姿态。
- 不通过时：改用逐点关节回放，不强求固定姿态。

### G3 上层放置间隙

- 放第 2~4 层时手指不能与下层方块干涉。
- 对策：抓浅一点、提前松手、让方块轻落 1~2 cm、手腕转 45°。

---

## 7. 两天时间表（按 2×8 小时机器人时间）

### 第 1 天

1. **0.5 h 安全检查**
   - 清空工作空间、急停可触达、线缆不受力。
   - `python3 apps/robotctl.py check`（只读）。
2. **0.5 h 相机与手部只读检查**
   - `./scripts/start_gemini2.sh`，确认彩色/深度/camera_info。
   - `python3 apps/robotctl.py hand-dashboard --arm right`（只读）。
3. **2 h G1 抓取试验**，产出 `hand.json`。
4. **2 h G2 运动能力**
   - 在 `sub_workspace` 写 `motion.py`：连接、预检、关节运动、笛卡尔运动、手控制。
   - 先 dry-run，再 1 cm 小位移低速实测。
5. **0.5 h 示教工具**
   - 写 `teach.py`：读取当前位姿/关节角，按名字写入 `waypoints.json`（只记录，不运动）。
6. **2 h 示教**
   - 点位：观察位、每个抓取点上方、每个放置点上方（手持方块示教最准）。
   - 移动方式：优先用控制器网页 jog；不行再写小步 `jog.py`。
7. **0.5 h 单元验证**：同一方块“抓→放”重复 5 次。

### 第 2 天

1. **1 h 空跑**：不放方块，完整走 10 次抓放路径，查碰撞。
2. **2 h 底层 4 块**：测量实际偏差，修正 z 与下降距离。
3. **2 h 第 2~4 层**：重点解决 G3。
4. **2 h 完整流程连跑 3~5 次**，记录成功率并调参。
5. **1 h 颜色映射（如需要）+ 最终演示**。
6. **1 h 冻结配置、写 README、备份日志**。

---

## 8. 参考代码与能力的精确位置

### 8.1 现有 CLI

`apps/robotctl.py` → `src/robot_core/cli.py`，子命令：

- `check`：只读检查 P7 API 与双臂状态。
- `pose-info --arm left|right`：只读查看控制器原始位姿、frame 标签、当前工具。
- `move-right-joint --joint J1..J7 --degrees D`：右臂单关节小幅运动，默认 dry-run。
- `raise-left-photo-pose`：左臂两阶段进入拍照姿态，默认 dry-run。
- `reset-arm-zero --arm left|right|both`：沿已知安全路径低速回零，默认 dry-run。
- `hand-dashboard --arm left|right [--execute]`：O6 手网页控制台。

### 8.2 现有硬件适配层（只读）

`src/robot_core/hardware/p7_native.py` 的 `P7NativeRobot` 只暴露：

- `connect` / `disconnect` / `is_connected`
- `controller_info` / `state` / `arm_pose_info` / `joint_limits`
- `move_joints`（关节空间）
- `set_hand_speed` / `set_hand_effort` / `set_hand_position`
- `emergency_stop` / `last_error`

**没有暴露笛卡尔运动。** 不要改它；在 `sub_workspace` 里包装或继承即可。

### 8.3 厂家 Python API（只读参考）

`vendor/lbot_arm_api/api_lk73_v1.0.5/Python/lbot/lbot_robot.py`

`LbotRobot` 已具备：

- `connect` / `disconnect` / `get_state_dict` / `get_joint_positions`
- `get_cartesian_pose` / `get_cartesian_pose_dict`
- `move_to_joint_target`
- `move_to_pose_target`（笛卡尔目标，关节插值）
- `linear_move_to_pose`（直线插值）
- `compute_forward_kinematics` / `compute_inverse_kinematics`
- `set_tool_frame` / `get_tool_frame` / `change_tool_frame` / `get_all_tool_frames`
- `set_work_frame` / `change_work_frame` / `get_all_work_frames`
- `l6_set_position` / `l6_set_velocity` / `l6_set_effort`
- `joint_follow` / `pose_follow`（遥操作）
- `enable_arm` / `emergency_stop` / `clear_errors`
- `get_joint_limit` / `set_joint_limit`
- `get_last_error`

注意：厂家接口不提供手指位置读回，抓取是否成功只能靠相机/人工/物体是否移动判断。

### 8.4 安全与配置

- `src/robot_core/safety/motion.py`：有限值、限位、温度校验。
- `src/robot_core/workflows/staged_joint_move.py`：安全路径、起点约束、失败时软件急停的参考实现。
- `config/hardware/p7.json`：控制器 IP、网段、ROS domain。
- `config/gestures/o6_right.json`：手部开合/速度/力矩。
- `config/motion/*.json`：已知安全路径（左臂拍照位、左右回零、右臂小幅运动）。

### 8.5 相机与感知

- 启动相机：`./scripts/start_gemini2.sh`（`ros2 launch orbbec_camera gemini2.launch.py`）。
- 感知入口：`apps/perception_cli.py run <color.png> --prompt ... [--aligned-depth --depth ... --camera-info ... --depth-unit mm]`。
- 输出：`output/perception/<frame_id>/`。
- 现状：**只处理保存好的图片帧**，实时抓帧尚未接入。要做颜色识别，需要自己在 `sub_workspace` 写一个小的 ROS 2 订阅脚本保存彩色/深度/camera_info，再调用感知或直接 OpenCV HSV。
- 文档：`docs/perception/yolo_world_sam2.md`。

### 8.6 位姿与标定

- 只读位姿发布：
  `./scripts/start_p7_pose_publisher.sh --arm left --base-frame base_link --ee-frame Arm_Tip`
  → `/robot1/left_arm/pose_states`（`PoseStamped`）+ `/robot1/left_arm/pose_source_status`。
- 标定入口：`python3 apps/calibration_cli.py --help`。
- 支持：`capture`、`calibrate`、`validate`、`diagnose`、`touch-board-origin`、`guided-capture`。
- `guided-capture --execute` 和 `touch-board-origin --execute` **当前被明确拒绝**。
- 样本目录：`data/calibration/samples/left/<run_id>/`。
- 输出：`data/calibration/output/hand_eye_left.yaml`（待审核，不会自动进入 `config/`）。
- 现状：**尚无真实样本**；棋盘内角点/方格边长未确认（旧板为 10×7 内角点、15 mm）。
- 文档：`docs/calibration/README.md`。

### 8.7 现场资料（只读）

`02_设备与开发资源/`：

- `控制接口说明.md`：ROS 2 topic/service、C++ demo 路径。
- `机器人基础参数.md`：关节命名、URDF 限位位置、TCP 建议。
- `灵巧手说明.md`：O6 关节、抓取参考点建议。
- `相机与视觉传感器说明.md`：Gemini2 资料链接。
- `手眼标定说明.md`：坐标变换流程与校验方法。
- `安全操作手册.md`、`现场快速检查表.md`。
- `开发资源/robot_model_assets/`：URDF/MJCF 模型。
- `开发资源/lbot_arm_api/lbot_ws/`：ROS 2 驱动与 demo 源码参考。

---

## 9. 子工作区文件结构（待实施时创建）

```text
sub_workspace/
├── .gitignore                 # 已存在，内容为 *
├── README.md                  # 已存在，子工作区规则
├── notes/                     # 已存在
├── scratch/                   # 已存在
└── work/
    └── pyramid_task/
        ├── README.md
        ├── config/
        │   ├── waypoints.json   # 命名点位：关节角 + 位姿
        │   ├── hand.json        # 预抓取/夹紧值、速度、力矩
        │   └── task.json        # 层数、间距、速度、z 偏移
        ├── motion.py            # 连接、预检、关节/笛卡尔运动、手控制
        ├── teach.py             # 记录当前位姿为命名点位
        ├── jog.py               # 小步笛卡尔 jog（网页不可用时）
        ├── pick_place.py        # pick/place 原语
        ├── build_pyramid.py     # 4-3-2-1 主流程
        ├── color_map.py         # 可选：颜色识别
        └── logs/
```

建议的 `waypoints.json` 单点结构：

```json
{
  "name": "pick_01_hover",
  "arm": "right",
  "kind": "pose",
  "joints_rad": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
  "position_m": [0.0, 0.0, 0.0],
  "euler_rad": [0.0, 0.0, 0.0],
  "speed": 0.05,
  "acceleration": 0.05
}
```

---

## 10. 实施要点

### 10.1 运动

- 长距离：`move_to_pose_target`。
- 接近/后退：`linear_move_to_pose`（竖直直线）。
- 初始速度 `0.05 m/s`、加速度 `0.05 m/s²`，稳定后再加。
- 每次运动前校验：连接、时间戳非零、7 关节角与温度有限、限位、温度 < 50 °C。
- 运动失败时：张手 → 竖直上升 → 停止，不自动重试。

### 10.2 抓放原语

```text
pick(i):
    上方点 → 直线下降到抓取高度 → 闭合手 → 等待 → 直线上升 5 cm
place(j, z):
    上方点 → 直线下降到放置高度 → 张开手 → 上升
```

所有方块同高，**下降距离只需标定一次**。抓取高度取方块中心偏上，避免手指伸到方块底部。

### 10.3 颜色（按需）

- 最省时：人眼读出颜色顺序，人工输入。
- 次选：相机拍一张桌面图，HSV 分割方块顶面，按图像坐标排序，与固定工位一一对应。**不需要手眼标定**，因为只需要“第几号工位是什么颜色”。
- 不要为了颜色去补全 3D 定位。

### 10.4 安全

- 每次实体运动前清场。
- 先 dry-run，再 `--execute`。
- 同一时间只动一条臂；左臂观察位在右臂路径之外。
- 首次路径小位移、低速、远离桌面。
- 运行全程有人守着急停。

---

## 11. 未确认事项（开工前必须问用户）

1. **哪只手的 O6 可用？** 默认右臂抓取。右臂/右手若有问题，方案要改。
2. **颜色排列是评分要求吗？** 需要机器人自动识别，还是人工告知即可？
3. **10 个方块的初始位置是否固定？** 一排、网格还是散放？金字塔最终位置是否固定且可达？
4. **金字塔是单排 2D（4-3-2-1 一行）还是 3D 结构？** 当前按单排 2D 规划。
5. **是否有标定板？** 内角点行列数、方格边长？（推荐路线不依赖，备用方案需要。）
6. **桌面高度、工作台尺寸、方块与金字塔相对位置？能否提供现场照片？**
7. **两天每天可投入多少小时？是否有人协助安全值守？**

---

## 12. 完成标准（Definition of Done）

- 连续 3 次完整搭建成功（或成功率 ≥ 80%），金字塔不倒塌。
- 每块放置偏差可量化（相机/直尺），并记录在案。
- 所有点位、手部参数、速度配置冻结在 `sub_workspace/work/pyramid_task/config/`。
- 有一条命令可从任意安全起点重跑完整流程。
- 异常时能安全停止并打印现场状态。
- 父工作区 `git status` 与开工前一致（除学长原有改动外无新增）。

---

## 13. 下一个 AI 的起始动作清单

1. 只读阅读：`AGENTS.md`、`README.md`、`docs/calibration/README.md`、`docs/safety/physical_robot.md`。
2. 确认当前模式：Plan 模式不能改文件；需要用户切到 build 模式才能创建任务代码。
3. 向用户确认第 11 节的 7 个问题，尤其是“哪只手可用”和“金字塔结构”。
4. 若硬件在线，先跑只读检查：`python3 apps/robotctl.py check`。
5. 在 `sub_workspace/work/pyramid_task/` 下创建第 9 节结构。
6. **先做 G1（8 cm 方块抓取试验）**，再写任何复杂代码。
7. 每完成一步，把结果和偏差写进 `sub_workspace/work/pyramid_task/README.md` 和 `logs/`。

---

## 14. 不要做的事

- 不要修改 `/home/liboshi/robot` 下任何既有文件。
- 不要在父仓库里新增文件（子工作区已被 `.gitignore` 隐藏，除外）。
- 不要先做完整手眼标定再抓取；时间不够。
- 不要用视觉闭环替代已验证的固定点位。
- 不要双臂同时自动运动。
- 不要在没有实体急停值守的情况下跑 `--execute`。
- 不要把“软件急停”“Ctrl+C”当作实体急停。
- 不要在未确认坐标系/单位时做大范围位姿运动。
