# gazebo_ws 仿真：基线复核、失败根因与「语音驱动真项目」改造方案

- 适用环境：VMware 虚拟机 `ucar@192.168.238.130`，Ubuntu 20.04.6 + ROS Noetic + Gazebo 11
- 工作空间：`~/gazebo_ws`（2026 智能车竞赛 · 子任务 3 仿真系统协同）
- 本文档时间：2026-11-13 23:00
- 配套文档：`~/gazebo_ws/SIMULATION.md`、`~/gazebo_ws/AGENTS.md`

## 当前口径（2026-11-17，覆盖下文历史方案）

- 2026-11-18用户裁定：腕部OCR不采用、退出任务判定与验收，仅保留原始RGB/深度供RViz观察；底盘相机OCR为唯一视觉判据。夹爪红线仅约束协同节点自身1.30/0.76，受保护grasp_attach.py附着时的既有0.60不算违规。最新验收见REPORT本轮章节。

- 2026-11-18追加：相机与停稳观察说明见 `CAMERA_AND_OBSERVATION.md`；RViz显示原始腕部相机、取货OCR输入、底盘取货/仓库最近成功识别帧。v20/v22的Food整项任务通过，v22观察动作完成，但腕部OCR确认0次；不能把整项通过写成腕部OCR通过。实际验收和全部尝试分母见REPORT.md。

- 成功 done 原文为 `OK|品类|区`，例如 `OK|Food|食品区`。旧的 `PASS|Food` 已作废。
- 落点误差使用本任务仓库 OCR 日志的 `drop centre`，食品示例为 `(1.01185,-2.97987)`；不要与旧名义坐标混算。实际 OCR 测量会逐任务略有变化，验收保留每次中心及落点 XYZ。
- 会话切换模型提供商后不能续用旧会话，需新建会话。
- 本轮只修仓库入口卡死；不执行下文历史 P0/P2 地图修改建议。回滚点使用 Git commit/tag，不再新增 `.bak`。


---

## 一、先回答「你之前不是跑通了吗」

**跑通是真的，但没有变成稳定基线。** 两次运行不是同一个场地。

### 1.1 跑通那次的实证（`~/.ros/log/latest/rosout.log`）

| 仿真时间 | 事件 |
|---|---|
| 1975.509 | `ready signal received: Food (cube_0)` |
| 1983.564 | `cube_0 at (-1.54248, -1.75461)`；取货点 `(-1.25332, -1.50194)` |
| 1992.852 | 取货点到达 `(-1.27926, -1.51486)`（**9.3 s**） |
| 2011.474 | 物块位姿解算 `dist=0.0613 m`，j1 校准 -29.99° |
| 2014.275 | `grasp pose check: ready=True` → 夹爪闭合 |
| 2049.898 | 库位到达 `(0.972885, -2.49009)` |
| 2062.891 | `cube dropped 0.0624092 m from the slot centre` + 播报「仿真任务已完成，已将Food放入食品区」 |

**落点误差 0.062 m（标准 ≤0.25 m），全流程贯通。**

### 1.2 这次失败的实证（`/tmp/gazebo-food.0gkbJG/log/latest/rosout.log`）

| 仿真时间 | 事件 |
|---|---|
| 93.615 | `ready signal received: Food (cube_0)` |
| 95.918 | `cube_0 at (-1.46604, 0.0471646)`；取货点 `(-1.32768, -0.311043)` yaw 1.9394 |
| 515.919 | `pick spot: move_base ACTIVE`（已等 420 s）→ `FAIL|Food|nav_pick` |

落点未发生，`cube_0` 仍在 `(-1.466040, 0.047165, z=0.018656)`，距旧名义中心的历史距离为 **3.904 m**（该数值未按仓库 OCR 中心复核，不作当前落点验收依据）。

### 1.3 为什么两次不同：场地每局随机

`~/gazebo_ws/src/car3/scripts/spawn_cubes.py`（比赛文件，**不可改**）：

```python
CUBE_AREAS = [
    (-2.10, -1.92, -0.61, -0.28,  1.5708),   # 区域 A：西侧南带
    (-1.56, -1.23, -0.01,  0.17,  0.0),      # 区域 B：北侧走廊
    (-0.95, -0.77, -0.69, -0.36, -1.5708),   # 区域 C：中部
]
shuffled    = random.sample(CUBE_AREAS, 3)          # 三块区域打乱
cube_names  = random.sample(list(models.keys()), 3) # 模型名也打乱！
x = random.uniform(x_min, x_max); y = random.uniform(y_min, y_max)
```

两个后果：

1. **每局物块位置不同**，路线难度差别很大；
2. **`cube_0` 不一定是 Food**，物品与模型名的对应每局都变——验收脚本必须先按 SDF 纹理/名称确认目标物到底是哪个模型，不能硬编码 `cube_0`。

本次抽中是**区域 B（北侧走廊）**，取货点 `(-1.328,-0.311)` 落在了必须绕行东侧通道的那条路上 → 撞上唯一一条走不回来的路线。

**所以结论是：不是功能退化，是"某一类布局必然失败"，而它正好被抽中了。** 这类问题单次跑通发现不了，必须多局验收（见第四章）。

---

## 二、失败根因（本次已实测，非推测）

### 2.1 实测数据

| 项目 | 实测值 |
|---|---|
| 车当前位姿 | map **(2.43, -0.04)**，离取货点 **3.77 m**（目标在西，车在东） |
| 激光 `/scan` | 720 线**全部** < 1.19 m；正前方 0.167 m；左右 ±85° 各 0.33 m；最近 0.154 m |
| 局部代价地图 | 车头前方 0.275 m 起为致命格（**车头离墙约 0.085 m**）；车所在 x 处只有 y∈[−0.12,+0.16] 是自由格（**0.28 m**） |
| `/cmd_vel` | 在 **+0.115 / −0.10（escape 倒退）** 之间来回 |
| 6 s 净位移 | 0.084 m → **0.014 m/s**（抽搐式前进） |
| 全局路径（给局部的那段） | `(1.587,-0.310)` → `(0.068,-0.614)`，方向朝西（路径本身正常） |

### 2.2 三条链叠加

**① 掉不了头**

```
footprint  [[0.19,-0.10],[0.19,0.10],[-0.16,0.10],[-0.16,-0.10]]   → 0.35 × 0.20
内切半径 = 0.10 m（代价地图把障碍内切半径内全标致命）
外接半径 = √(0.35²+0.20²)/2 = 0.202 m
原地掉头需要：自由格带 ≥ 2×0.202 = 0.403 m  →  走廊净宽 ≥ 0.403+0.20 = 0.60 m
该段实景净宽：0.28 + 0.20 ≈ 0.48 m  < 0.60 m   → 所有旋转轨迹判碰撞
```

**② 退不出来**

```yaml
min_vel_x: 0.02   # 原注释写「必须 > 0，否则不前进」，这个认识是错的
```

TrajectoryPlannerROS 完全支持负的 `min_vel_x`。当前配置只允许**前进**，车被顶死在死角后没有任何合法动作，只能靠 `escape_vel = −0.10` 的短促倒退逃逸，逃完又被前视轨迹拉回墙里，形成 0.014 m/s 的循环。

**③ 地图没报警**

该段地图与实景存在 **0.15–0.30 m** 偏差：

- 实景墙在 `x ≈ 2.70–2.88`（激光实测 + 代价地图），地图画在 `x ≈ 2.96–3.06`；
- 北侧实景 `y ≈ +0.18` 就有墙，地图上一直到 `y ≈ +0.49` 都是空地。

于是全局规划器认为“这条路宽 0.6 m 以上，可走”，实际只有 0.48 m，且是尽头。

> 该偏差需要复核（可能是地图描边/分辨率造成的系统偏移，也可能是该段建图误差），复核方法见 P2。

---

## 三、修复清单（按顺序，每步可单独验收）

| 级别 | 改动 | 文件 | 预期 | 风险 |
|---|---|---|---|---|
| **P0** | `min_vel_x: -0.08`；`escape_reset_dist: 0.30`；`escape_reset_angle: 0.30` | `src/sim_collab/config/trajectory_planner_params.yaml` | 车能倒车退出死角，不再卡死 | 低（TP 原生支持负 min_vel_x） |
| **P1** | 卡死检测兜底：位姿 15 s 变化 < 0.05 m → `cancel goal` → 倒车 0.4 m → 重发目标（最多 2 次）→ 仍失败才 `FAIL` | `src/sim_collab/src/sim_collab_node.cpp` | 420 s 空等变成 60 s 内自救 | 中（只动 `moveBaseTo()` 内部） |
| **P2** | 复核并校正该走廊：以激光实测为准，重新标定 `scene.pgm` 该段墙体位置（或整图重跑建图） | `src/sim_collab/maps/scene.pgm/.yaml` | 全局路径不再选到“假宽通道” | 中（改地图需重新验证 17 处墙对齐） |
| **P3** | 取货点选取时排除“只能单向进入”的侧向（`pick spot` 增加可达性预检：`/move_base/make_plan` 试解，路径长度 > 直线 1.6 倍则换另一侧） | `sim_collab_node.cpp` | 从源头避免派进死角 | 中 |

**建议顺序：P0 → P1 → 跑 5 局验收 → 若有局仍失败，再做 P2/P3。**

P0 只需一行参数，3 分钟可验证是否解决本次卡死。

---

## 四、验收：怎么证明「仿真任务可以完成」

### 4.1 硬指标（缺一项即未通过）

1. `/sim_collab/done` 原文为 `OK|Food|食品区`
2. `/sim_collab/announce` 原文为 `仿真任务已完成，已将Food放入食品区`
3. 释放后 `cube` 稳定（连续 3 次采样位置差 < 0.005 m、线速度 = 0、z 不再变化）
4. 落点距本任务仓库 OCR 读出的食品区中心（如 `(1.01185,-2.97987)`）水平距离 **≤ 0.25 m**
5. 全程无人工干预、无穿墙、无 `rostopic pub` 补发

### 4.2 采样方法（踩过的坑）

- 用 `/gazebo/get_model_state`（**不是** `get_entity_state`，本机没有这个服务），参数 `model_name` / `relative_entity_name: world`
- **目标物不一定是 `cube_0`**：先按物品确认模型名（Food/Electronics/Daily_Necessities 三块 SDF 纹理不同），再采样
- 释放后**等 2 s**再采第一次，避免把“正在下落”当成落稳
- 判定落点用 **x/y 水平距离**，z 只用于确认没有叠放/弹飞

### 4.3 多局验收（因为场地随机）

| 局数 | 通过 | 判定 |
|---|---|---|
| 5 | ≥ 4 | 可交付基线 |
| 5 | 3 | 有条件（记录失败布局） |
| 5 | ≤ 2 | 不通过，回到 P2/P3 |

每局必须**重启仿真**（`spawn_cubes.py` 在 launch 时随机），并在报告中记录该局的物块区域（A/B/C）。

### 4.4 给「主对话」的提示词（可直接粘贴）

```
先读 /home/ucar/gazebo_ws/SIMULATION.md、/home/ucar/gazebo_ws/AGENTS.md 和
/home/ucar/gazebo_ws/基线复核与语音改造方案.md（若不存在则读 ~/gazebo_ws/仿真基线与语音方案.md）。
你在 ucar 虚拟机本机（hostname=ucar）操作，不要 ssh 自己，不要升级系统。

【阶段 A：复现与取证，不改任何文件】
1. 先查是否有在途任务：/sim_collab/status、/sim_collab/done 的最后一条，以及 rosout 里最近的
   sim_collab 记录。有在途任务就继续观察，不重发、不重启。
2. 没有可接续任务时，启动 ~/start_sim.sh + ~/start_nav.sh，等 move_base 就绪。
3. 先订阅 /sim_collab/status、/sim_collab/done、/sim_collab/announce，再触发一次 Food。
4. 同时按 1 Hz 记录 robot 的 map 位姿、/scan 最近距离、/cmd_vel、当前 move_base 目标。
5. 跟到终态（最长 600 s），报告：
   - done / announce 原文
   - 若失败，失败阶段（nav_pick / grasp / nav_warehouse / place）和关键日志原文
   - 失败时车的位姿、离目标距离、激光正前方距离、cmd_vel 区间
   - 用 /gazebo/get_model_state 采样目标物最终 x/y/z 及距本任务仓库 OCR drop centre 的距离

【阶段 B：只做 P0】
某局的失败若表现为「nav 阶段 cmd_vel 在 +x 与 -0.1 间来回、6 s 位移 <0.1 m」，
就只改 trajectory_planner_params.yaml 的 min_vel_x 为 -0.08、escape_reset_dist 为 0.30，
重新 roslaunch nav_scene.launch（不动 sim_collab 代码），再跑一局。

【阶段 C：多局验收】
每局重启仿真，共 5 局，逐局记录：物块区域(A/B/C)、耗时、done、announce、落点距离。
最后给一张表 + 通过率判断（≥4/5 通过）。缺少证据的项标「未验证」，不要推断。
任何一步都不要用 rostopic pub 手段伪造结果，也不要改 spawn_cubes.py、math.world、grasp_attach.py。
```

---

## 五、语音改造：从「考试题」变成「真项目」

### 5.1 现状链路（只有仿真）

```
fake_ready_pub.py ──(/sim_collab/ready: "Food")──> sim_collab_node
                                                      │
                        ┌──── move_base(取货) ────────┤
                        │    机械臂抓取                │
                        │    move_base(入库)           │
                        └──── 放置 + 播报 ────────────┘
                                    │
                    /sim_collab/status、/done、/announce
```

问题：入口是「假就绪信号 + 固定延时」，没有任何真实交互，评委看到的是一个自动播完的视频。

### 5.2 目标链路（一句话驱动，实车与仿真分离）

```
                 ┌──────────────────────────────┐
  麦克风 ──ASR──▶│ speech_command (讯飞 AIUI)   │──/question (String)──┐
                 └──────────────────────────────┘                      │
  （VM 无麦克风时） rostopic pub /question "把食品送到仓库" ────────────┤
                                                                       ▼
                                                        ┌──────────────────────┐
                                                        │ voice_dispatch (新增) │
                                                        │  解析 item + target   │
                                                        └──────────┬───────────┘
                                                                   │
                         ┌─────────────────────────────────────────┼──────────────────────────┐
                         ▼                                         ▼                          ▼
                  target = sim                             target = real              target = hybrid(正式)
                         │                                         │                          │
              /sim_collab/ready: item                    ucar_nav 真实导航          先真实导航 → 到达停泊点
                         │                                         │                          │
                         ▼                                         ▼                          ▼
                   仿真取放全流程                          语音播报「已送达」        再发 /sim_collab/ready
                         │                                                                   │
                         └──────────────▶ /announce ──▶ voice_play.py 播报 ◀─────────────────┘
```

**关键点：VM 与实车共用同一个输入话题 `/question`。**
VM 里没有麦克风，就用 `rostopic pub`（或键盘节点）往 `/question` 发文本；上了实车，同一个 `voice_dispatch` 不需要改一行代码，自动接讯飞识别结果。这是把仿真接成真项目的最小代价路径。

### 5.3 一句话怎么分出「实车」和「仿真」

**规则：先抽物品，再看目标词，缺省走配置。**

| 指令示例 | item | target | 说明 |
|---|---|---|---|
| 把食品送到仓库 | Food | 配置缺省 | 缺省值按 `~default_target`（演示用 `sim`，正式比赛用 `hybrid`） |
| 在仿真里把食品送到食品区 | Food | sim | 含「仿真/模拟/Gazebo」 |
| 让小车把电子产品送到仓库 | Electronics | real | 含「小车/实车/真车/机器人」 |
| 实车先送食品，仿真跟上 | Food | hybrid | 含「实车…仿真」两个词 |
| 日用品送一下 | Daily_Necessities | 配置缺省 | 只给物品 |

物品同义词表：

| 物品 | 同义词 |
|---|---|
| Food | 食品、吃的、食物、粮食、水果 |
| Electronics | 电子、电子产品、电脑、电器 |
| Daily_Necessities | 日用品、生活用品、毛巾、纸巾 |

**歧义处理**：同一句里出现互相矛盾的目标词（既「仿真」又「实车」）→ 按 `hybrid` 处理并播报「先实车后仿真」，不要静默二选一。

### 5.4 三种运行模式

| 模式 | `~mode` | 行为 | 用途 |
|---|---|---|---|
| 纯仿真 | `sim` | 直接发 `/sim_collab/ready` | 开发、验收、演示 |
| 纯实车 | `real` | 只走 `ucar_nav`，不启动 Gazebo | 实车单独跑 |
| **正式模式** | `hybrid` | **实车先导航到停泊点 → 确认停稳 → 才发 `/sim_collab/ready`** | 比赛子任务 3 |

### 5.5 「实车停泊后才触发 Gazebo」怎么保留

这是现在的 `fake_ready_pub.py` 用延时敷衍掉的部分，正式实现：

```python
# voice_dispatch 内部
if mode == 'hybrid':
    send_real_goal(item)                       # 实车导航
    wait_for(lambda: real_arrived(), timeout=180)   # 以下三条任一成立才算停稳
    #  1) 实车 move_base 状态 == SUCCEEDED
    #  2) /ucar/pose 与停泊位姿距离 < 0.10 m 且 |cmd_vel| < 0.01 持续 2 s
    #  3) 实车侧主动发 /sim_collab/ready（硬件对接模式，完全不改）
    pub_ready(item)                            # 此时才叫仿真
```

三条判据任意一条即可，**优先用第 3 条**：让实车侧自己发 ready，仿真侧零改动，天然满足「停泊后才触发」。

`fake_ready_pub.py` 保留但只在 `mode=sim` 时启用（`auto_ready:=true`），正式模式必须 `auto_ready:=false`，否则延时信号会抢跑。

### 5.6 最小改动清单

| 类型 | 路径 | 说明 |
|---|---|---|
| 新增 | `~/gazebo_ws/src/sim_collab/scripts/voice_dispatch.py` | 订阅 `/question`，解析 item/target，按 mode 分派；发 `/sim_collab/ready`；订阅 `/sim_collab/announce` 触发播报 |
| 新增 | `~/gazebo_ws/src/sim_collab/config/voice_rules.yaml` | 同义词表 + 目标词表 + `mode` + `default_target`，词表外置便于改 |
| 修改 | `~/gazebo_ws/src/sim_collab/launch/demo.launch` | 增 `voice:=true|false`、`mode:=sim|real|hybrid`；`auto_ready` 默认跟着 `mode` 走 |
| 修改 | `~/gazebo_ws/src/sim_collab/launch/voice.launch`（新） | 启动 `voice_dispatch` + （实车时）`speech_command` |
| 不改 | `sim_collab_node.cpp` | 入口仍是 `/sim_collab/ready` (String)，接口不变 |
| 不改 | `spawn_cubes.py`、`math.world`、`grasp_attach.py` | 比赛文件，红线 |

**改动量：1 个新节点（约 200 行 Python）+ 2 个 launch + 1 个 yaml。业务逻辑零改动。**

### 5.7 语音播报（复用实车现成资产）

`~/ucar_ws/src/speech_command/voice_play.py` 用 `pydub` 播 mp3，`audio/` 下已有素材。
仿真侧只需要订阅 `/sim_collab/announce` 然后调用 `voice_play(number)`：

| 事件 | 播报 |
|---|---|
| 收到任务 | 「收到，正在前往取货」 |
| 抓取成功 | 「已抓取，正在运送」 |
| 放置完成 | `/sim_collab/announce` 原文（中文 TTS 或预录 mp3） |
| 失败 | 「任务失败，请检查」 |

VM 上无 `pyaudio/vosk/speech_recognition`，只有 `aplay/paplay`——**播报可以本地播 mp3，识别不行**，所以 VM 侧语音输入用文本注入，识别留在实车。

### 5.8 演示脚本（评委能看到的 30 秒）

```
1. 评委说：「把食品送到仓库」           → 控制台打印解析结果 Food / hybrid
2. 实车开始导航（屏幕显示实车轨迹）      → 语音「收到，正在前往取货」
3. 实车停稳                            → 语音「已停稳，启动仿真」
4. Gazebo 里小车开始跑（RViz 同步显示）  → 语音「仿真已开始」
5. 抓取 → 入库 → 放置                   → /sim_collab/announce 播报
6. 屏幕显示落点误差 0.06 m + 物资分区图   → 语音「任务完成」
```

---

## 六、红线与风险

1. **不许改**：`spawn_cubes.py`、`math.world`、`grasp_attach.py`、`scene.yaml` 的地图参数（resolution/origin）
2. **不许升级 Ubuntu**（22.04 没有 ROS1，会毁掉整个栈）
3. **夹爪开度**：开 1.30、关 0.76（0.60 会把 4 cm 物块挤飞）
4. `pose_drive` 是位姿直写底盘，**可以穿墙**——任何“绕不过去就穿过去”的兜底都是错的，`FAIL` 要如实报
5. 语音方案上线前必须保留 `auto_ready:=false` 的正式模式开关，否则演示时会双触发
6. 多局验收报告要保留原始日志路径，便于复核

---

## 七、下一步（等确认）

1. **先做 P0**（一行参数），跑 1 局看本次死角是否解除 —— 3 分钟
2. **再做 P1**（卡死检测兜底），跑 5 局验收 —— 40 分钟
3. **P2/P3 视验收结果决定**
4. **语音改造**只在基线通过 ≥4/5 之后开始，按 5.6 清单落地

> 在 P0/P1 完成前，不建议先做语音——现在接语音，只是把「失败」也自动化了。
