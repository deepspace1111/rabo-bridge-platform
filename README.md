# rabo-bridge-platform — rabokit 官方仿真平台接入与十块方块场景交接包

本仓库只装**一件事**：让我们把「十块彩色方块 → 4-3-2-1 相邻双承托金字塔」这套任务，从本地 MuJoCo
搬到 **rabokit 官方仿真平台**上去跑通一趟。

仓库里没有训练代码、没有策略网络、没有本地 MuJoCo 的十局回放数据——那些在另一个私有仓库里。
这里只有平台侧的**场景原件、通道脚本、机器人脚本、实测证据和交接说明**。

---

## 一句话现状

| 项目 | 状态 |
| --- | --- |
| 平台登录 / 终端通道 / 文件回读 | ✅ 打通，可稳定复用 |
| 场景与本地一致性（10 块、50 mm、两列排布、颜色 4-3-2-1） | ✅ 实测一致 |
| 机械臂到位精度 | ✅ 0.6–1.2 mm（远好于 5 mm 验收线） |
| 机器人组整体前移 0.10 m 并持久化 | ✅ 已写入场景，重启不丢 |
| 抓取失败的**真因定位** | ✅ 已用 FK 从 MJCF 算出来（两条，见 `docs/07`） |
| **抓取方块并抬起** | ❌ **尚未在平台上跑成功**（位姿命令已修正，待余额恢复后验证） |
| 平台账户余额 | ❌ **-894，已透支，无法启动新仿真**（详见 `docs/04` 第 4 节） |

> 也就是说：**路修好了，最后一段的"地图"也画出来了，只差开着走一遍。**
> 接手的智能体直接照 `docs/07` 第 4 节的腕部命令抓一次，就有很大概率一次过。

---

## 30 秒看懂：为什么之前一直抓不起来

两条原因，都是用同一份 MJCF 跑正运动学算出来的，不是猜的：

1. **姿态用反了。** `pitch = 0` 时指尖朝**下**；`pitch = −90`（本项目一直用的"俯抓"）时
   指尖朝**前**，等于把手平举到方块高度、手指水平前伸 15 cm。
   → 合爪时手指根本没碰到方块。
2. **左右手 body 名搞混。** `rcd72e2_*` 是**右手**、`r136d7b_*` 是**左手**，
   早期把右手的指偏移套给左臂，y 方向整体镜像。

修正后（左臂、`pitch=0`、基座系），抓第 2 块（红，world 0.10/0.14）就是一条命令：

```text
move_to(+0.1106, +0.1720, -0.3917, 0, 0, 0)
```

十块的全部命令、工具偏移表、姿态对照表 → `docs/07-运动学速查.md`。

---

## 目录

```
.
├─ README.md                     ← 你在这里
├─ docs/
│  ├─ 01-智能体登录rabokit.md      ← 给接手智能体的登录操作手册（可直接照做）
│  ├─ 02-场景与十块方块.md         ← 十块方块的完整规格、几何、命名、话题、服务
│  ├─ 03-环境与路径.md             ← 本机环境、云端环境、全部路径对照
│  ├─ 04-交接-进展与最终验收.md    ← 做到哪、卡在哪、下一步怎么做、怎么算完成
│  ├─ 05-踩坑清单.md               ← 20 条已验证的坑，别重踩
│  ├─ 06-脚本说明.md               ← 每个脚本干什么、怎么调
│  └─ 07-运动学速查.md             ← 【最有用】工具偏移、姿态约定、十块腕部命令表
├─ 01_scene/
│  ├─ scene_original.xml          ← 平台导出的原始场景（机器人组 X=0.00）
│  ├─ scene_linker_x010.xml       ← 已把机器人组前移 +0.10 m 的版本
│  ├─ scene_manifest.json         ← 平台侧 robots / props 名称映射
│  ├─ block_catalog.json / .csv   ← 十块方块清单（名字、颜色、坐标、质量、话题）
│  ├─ assets/                     ← 106 个网格文件（97 MB），scene 直接可用
│  └─ README.md                   ← 场景怎么加载、怎么改
├─ 02_bridge/                     ← 【本机运行】浏览器 ↔ 平台 的通道
├─ 03_robot/                      ← 【平台内运行】跑在云端 /workspace/agent_system
├─ 04_evidence/                   ← 实测记录与关键截图
└─ requirements.txt
```

---

## 快速开始（三步）

```bash
# 0) 本机准备（Windows，Python 3.11+）
pip install -r requirements.txt
python -m playwright install chromium      # 若使用系统 Chrome 可跳过

# 1) 登录（会弹出有头浏览器，微信扫码；成功后 token 落到 .workbuddy/bridge/token_live.txt）
python 02_bridge/platform_login_wait.py

# 2) 起会话：一个浏览器上下文里同时开「开发页(code-server 终端)」和「应用页(仿真)」
python 02_bridge/platform_session.py
```

会话跑起来后：

```bash
# 3) 往云端终端下发命令，并把输出读回来
python 02_bridge/cloud3.py run "ros2 topic list | wc -l" 10 /tmp/t.log

# 4) 把云端脚本传上去（base64 分块写入）
python 02_bridge/cloud3.py put 03_robot/probe_scene.py /workspace/agent_system/probe_scene.py

# 5) 在云端执行
python 02_bridge/cloud3.py run "cd /workspace/agent_system && timeout 60 python3 -u probe_scene.py" 30 /tmp/probe.log
```

---

## 关键常量（背下来，能省一天）

```text
平台          https://www.rabokit.com
场景 UUID     333c4d81-c6e5-49d4-b296-9cbb8ff9bf60   （"华北五省大学生机器人大赛 - 垒砖砌筑 副本"）
开发页        /developer/<UUID>/?folder=%2Fworkspace%2Fagent_system
应用页        /scape/<UUID>
DEV_HASH      stable-af19dedfa93e36b57eb87a9a00b8d2fda75ab5e2
云端工程根    /workspace/agent_system
云端 venv     /opt/rabo-venvs/agent_system
机器人 SDK    rabo_robolib.LbotDualArm(mode="sim")
```

坐标（**`move_to` 用的是基座系**，原点在左臂根）：

```text
默认（机器人组 X=0.00）：  world = base + (-0.13, +0.004, 1.255)   # 左臂根 r412d23_link_c7c36cf32f
本仓库 / 平台当前版本（X=+0.10）：world = base + (-0.03, +0.004, 1.255)
```

> 早期文档写的是 `(-0.13, 0.000, 1.2515)`，那是**右臂根** `rbd03eb` 的值，
> 用来做左臂换算会带 3.5 mm 系统偏差。以本行为准。

方块（10 块，边长 50 mm，中心 z = 0.7249，台面 z = 0.70）：

```text
x ∈ {0.10, 0.20}     y ∈ {0.08, 0.14, 0.20, 0.26, 0.32}     间距 0.06
红 4 / 黄 3 / 蓝 2 / 绿 1
```

---

## 最终验收（本仓库存在的理由）

> **在 rabokit 官方仿真里，用现有场景，跑通一趟完整的十块搭建：**
> 把 10 块方块按 4-3-2-1 相邻双承托金字塔摆好，单局墙钟 ≤ 300 s，
> 每个落点误差 ≤ 5 mm，双支撑接触力 ≥ 0.005 N，十槽全绿。

只要这一趟能复现，"平台侧可用"这件事就成立了；策略怎么来、训不训练，是另一个仓库的事。

---

## 许可与来源说明

`01_scene/assets/` 里的 106 个网格文件导出自 rabokit 场景包
（机器人本体、灵巧手、道具），**仅为复现该场景而随仓库附带**，版权归原权利人。
若权利人提出异议，删除该目录即可，其余内容不受影响。
`docs/`、`02_bridge/`、`03_robot/` 下的代码由本项目作者编写，可自由取用。
