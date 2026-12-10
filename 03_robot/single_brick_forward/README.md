# 单块红砖向前搬运与放置

Rabokit 平台上只操作一块红砖 `red/prop2`，抬起约 40 mm 后沿世界坐标系 +X 前送，再低位卸力。确认砖在桌面坐平后，抬手避开方块，再向上转腕直到手掌平行于桌面。抓取独立控制 11 个手部关节，运动保留关节限位、力矩和方块滑移检查。

## 实测结果

| 前送目标 | 实测前送 | 搬运中最大砖掌相对位移 | 最终落点偏差 | 最终掌面倾角 | 记录 |
| --- | --- | --- | --- | --- | --- |
| 70 mm | 70.73 mm | 0.87 mm | 7.24 mm | 0.24° | [实测数据](../../04_evidence/single_brick_forward_retest/flatwrist/trial-01/summary.json) |
| 85 mm | 85.81 mm | 0.83 mm | 7.47 mm | 0.23° | [实测数据](../../04_evidence/single_brick_forward_retest/flatwrist/trial-forward-85/summary.json) |

落点偏差按方块下放前后的水平位置计算。85 mm 这轮的最终落点比 70 mm 这轮沿 +X 多走了 14.86 mm。两轮均在卸力阶段的稳定检测窗口结束后，由后续位姿确认坐平。85 mm 这轮转腕期间方块最大位移为 3.14 mm。单次结果可用于确认动作顺序，连续放置的复现率仍待验证。

85 mm 近景录像有原速与 3 倍速两个版本。3 倍速版约在 0:25 前送、0:46 下放、1:54 转腕。 [原速录像](../../04_evidence/single_brick_forward_retest/flatwrist/round-01.mp4) · [3 倍速录像](../../04_evidence/single_brick_forward_retest/flatwrist/forward-85-3x.mp4)

早期三轮复测采用 70 mm 后继续前送 50 mm 的路线。三轮均完成首段，续送时分别在约 40.74、39.32、37.65 mm 触发保护。第三轮方块落桌，落点偏差约 33.57 mm。 [三轮数据](../../04_evidence/single_brick_forward_retest/summary.json) · [第一轮](../../04_evidence/single_brick_forward_retest/round-01.mp4) · [第二轮](../../04_evidence/single_brick_forward_retest/round-02.mp4) · [第三轮](../../04_evidence/single_brick_forward_retest/round-03.mp4)

## 复测方法

使用可访问场景 `15365327-6880-4377-85ee-39f8e6864093` 的 Rabokit 账户、本机 Chrome `/usr/bin/google-chrome` 和 FFmpeg。在仓库根目录安装 `requirements.txt` 中的依赖，以及用于本地路径校核的 MuJoCo、NumPy 和 SciPy。

```bash
python -m pip install -r requirements.txt mujoco numpy scipy
RABO_FORWARD_RUN=single-brick-85 python 03_robot/single_brick_forward/record_platform.py
```

首次运行在弹出的浏览器内登录并进入测试场景。在另一个终端准备仿真，调好镜头后再抓取和录制。

```bash
export RABO_FORWARD_RUN=single-brick-85
python 03_robot/single_brick_forward/retest.py --prepare
python 03_robot/single_brick_forward/retest_wrist_up.py --distance-mm 85 --record round-01
```

`retest_wrist_up.py` 默认前送 70 mm。两端用相同的 `RABO_FORWARD_RUN`，每批用新名称。视频、实测位姿和汇总保存在 `04_evidence/single_brick_forward_retest/` 对应子目录。浏览器会话和中间帧在本机 `.workbuddy/` 下。
