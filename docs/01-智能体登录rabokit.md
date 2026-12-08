# 01 · 接手智能体的 rabokit 登录与接入手册

> 面向"另一个 AI 智能体"编写。照顺序做即可，不需要问人；只有一步需要人（微信扫码）。

---

## 0. 前置条件

| 项 | 要求 |
| --- | --- |
| 操作系统 | Windows（本仓库所有通道脚本在 Windows 上验证过） |
| Python | 3.11+，`pip install -r requirements.txt` |
| 浏览器 | 系统 Chrome 或 Edge；脚本用 `persistent_context` 启动，**必须有头**（headless 扫码会失败） |
| 网络 | 能直连 `www.rabokit.com`、`resources.rabokit.com`、`open-vsx.org` |
| 账号 | 一个 rabokit 账号，且 **`sim_balance > 0`**（见第 6 节，这是最容易卡死的地方） |

---

## 1. 一次登录，拿到 cookie

rabokit 的鉴权就是一个 Cookie：`id_token`（JWT，实测 232 个字符，有效期约 30 天）。
拿到它，后面所有 HTTP 与终端操作都成立；拿不到，一切免谈。

```bash
python 02_bridge/platform_login_wait.py
```

脚本做的事：

1. 用 `playwright.chromium.launch_persistent_context(profile_dir, headless=False)` 起浏览器；
2. 打开 `https://www.rabokit.com/main/scape-manage`；
3. 每 3 秒扫一次 `context.cookies()`，等 `name == "id_token"`；
4. 一旦拿到，写入 `.workbuddy/bridge/token_live.txt`，同时把状态写进 `.workbuddy/login_status.json`；
5. 超时 900 s 未拿到 → `state = timeout_no_scan`。

**这一步需要人**：浏览器弹出后，让账号主人用微信扫码。扫完页面会跳到应用管理列表。

> 判断"真的登录成功"不能只看有没有 cookie：
> 要看 `login_status.json` 里的 `state == "logged_in"` 且 `has_logout == true`
> （页面上出现"退出登录"或昵称）。

---

## 2. 验证登录态（三连）

拿到 token 后，立刻做三项检查，避免后面白跑：

```bash
# ① 场景接口：应返回 code=200，且 is_owner=true
curl -H "Cookie: id_token=<TOKEN>" https://www.rabokit.com/v1/api/scene/333c4d81-c6e5-49d4-b296-9cbb8ff9bf60

# ② 余额：user.sim_balance 必须 > 0
curl -H "Cookie: id_token=<TOKEN>" https://www.rabokit.com/v1/api/user/profile

# ③ 沙箱：返回 status=ready 才算能起仿真
curl -X POST -H "Content-Type: application/json" -H "Cookie: id_token=<TOKEN>" \
     -d '{"scape_id":"333c4d81-c6e5-49d4-b296-9cbb8ff9bf60","controller_id":"agent_system"}' \
     https://www.rabokit.com/v1/api/ai/agent/sandbox/ensure
```

或者直接跑 `python 02_bridge/auth_probe.py` 与 `python 02_bridge/sandbox_wake.py`，看输出。

---

## 3. 起会话：一个浏览器窗口管两件事

平台有一个硬约束：**同一个应用全局只允许一个活动实例**。
所以不能开两个浏览器：一个开终端、一个开仿真——第二个会把第一个挤成"已停用"。

`02_bridge/platform_session.py` 的做法是**一个 context 开两个 tab**：

| tab | 地址 | 作用 |
| --- | --- | --- |
| `dev` | `/developer/<UUID>/?folder=%2Fworkspace%2Fagent_system` | code-server，提供 xterm 终端 |
| `app` | `/scape/<UUID>` | 应用页，点"启动仿真" |

它同时负责三件长期工作：

1. **保活**：每 6 s 读一次应用页正文，`仿真时间` 或 `暂停` 出现即视为运行中；
   没了就点"启动仿真"→"确定"；出现"重新载入"就点它；出现确认弹窗就点"确定"。
2. **命令队列**：轮询 `.workbuddy/cmd.txt`，把内容敲进 xterm，结果写 `.workbuddy/cmd_done.txt`。
3. **状态落盘**：`.workbuddy/sim_status.json`（state / body 摘要 / 终端是否在 / DEV_HASH / 时间戳）。

判断仿真"真的在跑"，**只认 `仿真时间` 字样**；不要用"暂停按钮是否存在"当判据。

---

## 4. 通道：怎么在云端执行命令、怎么把结果读回来

### 4.1 写（本机 → 云端终端）

```bash
python 02_bridge/cloud3.py run "<shell 命令>" <等待秒数> <远端输出文件>
```

内部把命令包成：

```bash
{ <shell 命令> ; } > /tmp/xxx.log 2>&1; echo EXIT_$? >> /tmp/xxx.log
```

然后用 `keyboard.type()` 打进 `.xterm-helper-textarea`（不是 `fill`，xterm 不吃 fill）。

### 4.2 读（云端文件 → 本机）

```bash
python 02_bridge/cloud3.py get /tmp/xxx.log
python 02_bridge/cloud3.py getfile /tmp/x.png ./x.png
```

底层是：

```text
GET https://www.rabokit.com/developer/<UUID>/<DEV_HASH>/vscode-remote-resource?path=<urlencode>&tkn=
```

**必须**在已登录的浏览器 context 里发（`context.request.get`），
用 PowerShell / curl 直连同一个 URL 会得到 **403** —— 这是签名/来源校验，不是登录问题。

### 4.3 传（本机脚本 → 云端）

```bash
python 02_bridge/cloud3.py put 03_robot/probe_scene.py /workspace/agent_system/probe_scene.py
```

内部把文件 base64 后按 700 字符分块 `echo -n >> /tmp/_put.b64`，最后 `base64 -d`。
大文件慢但稳；单次 put 超过 ~200 KB 建议拆分。

---

## 5. 打开应用页之后：启动仿真的正确姿势

1. 应用页初次进入会显示"正在加载应用 xx%（生成画面）"，这一步可能持续 **2–5 分钟**，
   期间页面上虽然已经有"启动仿真"按钮，**点了没用**。
2. 加载完成后（正文出现"启动仿真"且没有"正在加载应用"），点"启动仿真"。
3. 会弹一个确认框：`确定要启动该应用的仿真吗？ / 启动当前智能体工程 (agent_system)`，
   点 **确定**。
4. 成功标志：正文出现 `仿真时间: 00:00:0x.xx  速度: 100%  xx fps`。

失败信号对照：

| 页面正文 | 含义 | 处理 |
| --- | --- | --- |
| `应用已在新的标签页打开 ... 此页面已停用` | 有第二个实例开了同一应用 | 点 **重新载入**；并关闭另一个浏览器 |
| `正在加载应用 98%` 长时间不动 | 还在生成画面 | 等，别点 |
| 点了"启动仿真"没反应 | 加载未完成 / 会话已失效 | 先确认加载完成，再点；仍不行看第 6 节余额 |

---

## 6. 403 的三种含义（必须分清楚）

同一个 403，可能是三件完全不同的事：

| 返回体 | 原因 | 处理 |
| --- | --- | --- |
| `{"code":-1,"message":"请重新登录"}` | token 失效/未带上 | 重跑 `platform_login_wait.py` |
| `{"code":-1,"message":"请先登录"}` | 请求没带 Cookie（例如用 curl 直连） | 改在浏览器 context 里发 |
| `{"code":401013,"message":"AGENT_BALANCE_LOW"}` | **余额不足** | 见下 |

余额判定：

```text
GET /v1/api/user/profile  →  data.user.sim_balance
```

- `> 0`：可用；
- `<= 0`（本项目移交时是 **-894**）：**开发页与仿真都会 403/400，任何代码都跑不起来**。

这不是 bug，充值即可恢复；恢复后原场景、原偏移、原脚本都不必重做。

---

## 7. DEV_HASH 是什么，要不要管

code-server 的资源 URL 里带一段哈希：`/developer/<UUID>/<DEV_HASH>/vscode-remote-resource?...`。
本项目实测值为：

```text
stable-af19dedfa93e36b57eb87a9a00b8d2fda75ab5e2
```

它由页面加载时的网络请求带出，`platform_session.py` 用 `ctx.on("request")` 正则捕获并写进
`sim_status.json` 的 `hash` 字段。**不要硬编码**，每次从会话状态里取。

---

## 8. 安全

- `token_live.txt` / `token.txt` 是**账号凭据**，不要提交到任何仓库；
  本仓库的 `.gitignore` 已屏蔽 `.workbuddy/`。
- 浏览器 profile 目录（`.workbuddy/profile-sim`）同样含凭据，不要打包分发。
- 平台是共享环境，脚本里不要写"删除场景/删除应用"这类不可逆操作。

---

## 9. 最小可复现清单（照抄即可）

```text
[ ] pip install -r requirements.txt
[ ] python 02_bridge/platform_login_wait.py     → 人工扫码 → login_status.json: logged_in
[ ] python 02_bridge/auth_probe.py              → /v1/api/scene/... 200, is_owner true
[ ] 查 sim_balance > 0
[ ] python 02_bridge/platform_session.py        → sim_status.json: state=running, 有"仿真时间"
[ ] python 02_bridge/cloud3.py run "ros2 topic list | wc -l" 10 /tmp/t.log  → 期望 59
[ ] python 02_bridge/cloud3.py put 03_robot/probe_scene.py /workspace/agent_system/probe_scene.py
[ ] python 02_bridge/cloud3.py run "cd /workspace/agent_system && python3 -u probe_scene.py" 30 /tmp/p.log
[ ] 读 /tmp/p.log，核对 10 块方块坐标与本仓库 01_scene/block_catalog.json 一致
```

走完这条链，才算"接手成功"。
