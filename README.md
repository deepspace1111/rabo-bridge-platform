# rabo-bridge-platform — Rabokit 仿真平台接入与单砖测试

本仓库保存 Rabokit 仿真场景、平台通道、机器人脚本和实测记录。当前平台测试目标是从十块方块场景中抓起一块红砖，沿世界坐标系 +X 前送，并在桌面上放平。

仓库里没有训练代码、没有策略网络、没有本地 MuJoCo 的十局回放数据——那些在另一个私有仓库里。
这里只有平台侧的**场景原件、通道脚本、机器人脚本、实测证据和交接说明**。

---

## 单砖平台复测

85 mm 目标的实测前送为 85.81 mm。方块卸力后坐平，落点与下放前的水平位置相差 7.47 mm，随后手腕转平到与桌面夹角 0.23°。70 mm 和 85 mm 目标各完成一次从抓取到平放确认的复测，连续放置的复现率仍待验证。 [复测说明](03_robot/single_brick_forward/README.md) · [85 mm 三倍速近景录像](04_evidence/single_brick_forward_retest/flatwrist/forward-85-3x.mp4)

---

## 早期十块场景的定位记录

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

## 早期平台通道与十块场景参数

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

## 许可与来源说明

`01_scene/assets/` 里的 106 个网格文件导出自 rabokit 场景包
（机器人本体、灵巧手、道具），**仅为复现该场景而随仓库附带**，版权归原权利人。
若权利人提出异议，删除该目录即可，其余内容不受影响。
`docs/`、`02_bridge/`、`03_robot/` 下的代码由本项目作者编写，可自由取用。
