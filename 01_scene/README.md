# 01_scene · 场景与素材

本目录是**平台导出的原始场景**，不是重画的。加载即得十块方块 + 机械臂 + 台面。

---

## 文件

| 文件 | 说明 |
| --- | --- |
| `scene_original.xml` | 平台导出原件（64 KB / 536 行），机器人组 `X = 0.00` |
| `scene_linker_x010.xml` | 同一份，但三个机器人根 body 的 `pos` 从 `-0.13` 改为 `-0.03`（整体前移 0.10 m） |
| `scene_manifest.json` | 平台返回的场景包文件清单（106 个 `assets/*`，含大小与签名 URL，URL 已过期仅作索引） |
| `block_catalog.json` | 十块方块清单（结构化），见下 |
| `block_catalog.csv` | 同上，CSV（带 BOM，Excel 直接打开不乱码） |
| `assets/` | 106 个网格文件，97.4 MB，`<mesh file="...">` 全部能对上 |

---

## 本地加载

```python
import mujoco
m = mujoco.MjModel.from_xml_path("01_scene/scene_linker_x010.xml")   # meshdir 已设为 assets
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
print(m.nbody, m.ngeom, m.njnt)          # 53 / 132 / 46
print(d.body("prop2_q0dq9r").xpos)       # 红块位置
```

依赖：`pip install mujoco`（本项目用 3.15.0 验证）。

---

## 平台加载

两条路：

1. **复制现成应用**（推荐）：登录 rabokit → 场景管理 → 找到
   `333c4d81-c6e5-49d4-b296-9cbb8ff9bf60`（"华北五省大学生机器人大赛 - 垒砖砌筑 副本"）→ 复制。
   副本自带全部网格。
2. **上传本目录**：把 `assets/` 与 XML 打成场景包，用
   `PUT /v1/api/scene/<UUID>/package/files` 覆盖（整文件覆盖，见 `docs/02` 第 6 节）。

> 平台侧当前已保存的版本，机器人组就是 `X = +0.10`，与 `scene_linker_x010.xml` 一致。

---

## `block_catalog.json` 字段

| 字段 | 含义 |
| --- | --- |
| `index` | 1–10，按 y 从小到大、x 从 0.10 到 0.20 编号 |
| `topic_prefix` | ROS 话题前缀（`red_q0dq9r` 这种） |
| `body_name` | MJCF body 名 / 话题第二段 |
| `color` | `red` / `yellow` / `blue` / `green` |
| `material` | MJCF 材质名（决定颜色） |
| `pos_world_x/y` | 初始中心世界坐标 |
| `pos_world_z_center` | 静止后中心 z（= 0.7249） |
| `edge_m` / `half_extent_m` | 边长 0.05 / 半边长 0.025 |
| `mass_kg` | 0.125 |
| `pose_topic` | `/<namespace>/<prefix>/<body>/pose`，验收真值 |
| `table_top_z` | 台面顶 0.6999 |

---

## 机器人根 body（改位置就改这三个）

| 作用 | body | 原始 `pos` | 前移后 |
| --- | --- | --- | --- |
| 底座 | `r6ef2dc_link_57d50b5359` | `-0.13 0 1.2515` | `-0.03 0 1.2515` |
| 左臂 | `r412d23_link_c7c36cf32f` | `-0.13 0.004 1.255` | `-0.03 0.004 1.255` |
| 右臂 | `rbd03eb_link_13df66db66` | `-0.13 -0.004 1.255` | `-0.03 -0.004 1.255` |

改完必须验证：重启仿真后 `ros2 topic echo --once /<ns>/tf_static` 里对应 body 的 `x` 变了才算生效。

---

## 手部 body 名（左右很容易搞反）

| 侧 | 掌根 | 拇指末节 | 食指末节 | 中指末节 | 无名指末节 | 小指末节 |
| --- | --- | --- | --- | --- | --- | --- |
| 左 | `r136d7b_link_2848c4d4a8` | `..._2a0b523d7a` | `..._c58a174e90` | `..._bbef50a1fb` | `..._18bb8bf370` | `..._5d106ae0c2` |
| 右 | `rcd72e2_link_88a3e0c332` | `..._5ae49a3236` | `..._a2f4f6b186` | `..._511486cf47` | `..._b10c8fa93e` | `..._96bd30482c` |

> `rcd72e2` = **右手**，`r136d7b` = **左手**。名字看不出来，只能看父链。

---

## 许可

`assets/` 内的网格导出自 rabokit 场景包，仅为复现该场景随仓库附带，版权归原权利人；
若权利人提出异议，删除本目录的 `assets/` 即可，其余内容不受影响。
