# 语音指令改造方案（最小改动 · 只出方案，不改代码）

- 前提：Food 基线已通过（6 局：区域 C/C/B/A/C/C，耗时 182–233 s，done=`OK|Food|食品区`，announce 正确）
- 目标：一句中文指令 → 自动分派「实车 / 仿真 / 正式协同」，并把仿真变成可演示的完整项目
- 红线：本方案不改任何业务代码；确认后再落地

---

## 一、一句话怎么拆出「实车目标」和「仿真目标」

### 1.1 三步解析（顺序不能颠倒）

```
原始文本 ──①抽物品──▶ item ──②抽目标词──▶ target ──③缺省/冲突处理──▶ {item, target}
```

**为什么先抽物品**：目标词常常是附带语（"用仿真跑一下"），物品才是主任务。物品抽不到就一句都不能执行。

### 1.2 词表

| 类别 | 词表 |
|---|---|
| **Food** | 食品、食物、吃的、水果、粮食、货 |
| **Electronics** | 电子、电子产品、电脑、电器、手机 |
| **Daily_Necessities** | 日用品、生活用品、毛巾、纸巾、洗护 |
| **仿真** | 仿真、模拟、gazebo、虚拟、电脑里 |
| **实车** | 实车、小车、真车、机器人、车上 |
| **协同** | 协同、一起、先实车再仿真、联动 |

### 1.3 判定表（按优先级逐条命中即停）

| 命中情况 | target | 动作 |
|---|---|---|
| 只出现「仿真」类词 | `sim` | 只发 `/sim_collab/ready` |
| 只出现「实车」类词 | `real` | 只走实车导航 |
| 出现「协同」类词，或**两类词同时出现** | `hybrid` | 实车 → 停稳 → 仿真 |
| 都没出现 | 读配置 `default_target` | 演示用 `sim`，比赛用 `hybrid` |

> **关键设计**：**缺省值放在配置里，不写在代码里**。演示时改一行 YAML 就能从"只跑仿真"切成"正式协同"，不用改代码、不用重新编译。

### 1.4 歧义处理（宁可问一句，不要猜）

| 情况 | 处理 |
|---|---|
| 物品一个都没命中 | 不执行；播报「没听清要送什么」；状态回到 IDLE |
| 物品命中 2 个以上 | 取**最先出现**的那个，播报「确认送 X 吗」；配置 `confirm_required: true` 时等待确认 |
| 目标词自相矛盾（既说仿真又说实车） | 按 `hybrid` 处理，播报「先实车后仿真」，**不静默二选一** |
| 文本为空或只有语气词 | 直接忽略，不重置状态（防止误触发） |

### 1.5 解析结果结构（给后续环节用）

```json
{ "raw": "把食品送到仓库", "item": "Food", "target": "hybrid", "matched_by": "keyword", "ts": 1763... }
```

`matched_by` 用来区分「关键词命中」还是「缺省兜底」——兜底触发时应该播报一句确认，避免"没听懂就自己跑起来了"。

---

## 二、正式模式：怎么保证「实车停稳后才触发 Gazebo」

### 2.1 状态机

```
IDLE ──收到文本──▶ PARSED ──target=hybrid──▶ REAL_NAV ──停稳──▶ PARKED
                                                                  │
                                                        SIM_DISPATCH ▼
                                            ┌──────────── SIM_RUNNING ───────────┐
                                            │                                     │
                                      announce ✓                            FAIL 超时
                                            │                                     │
                                          DONE ◀────────────────────────────── FAILED
```

**任何一步失败都不进入下一步**：`REAL_NAV` 失败 → 绝不发 ready；`PARKED` 判据不满足 → 绝不发 ready。

### 2.2 「停稳」的三条判据（优先级从高到低，命中一条即可）

| 优先级 | 判据 | 优点 | 前提 |
|---|---|---|---|
| **1（推荐）** | 实车侧主动发布 `/sim_collab/ready` | 仿真侧**零改动**；硬件对接天然满足"停稳才触发" | 实车程序要加一句发布 |
| 2 | 实车 `move_base` 动作状态 == `SUCCEEDED` | 不用改实车 | 实车用 move_base 导航 |
| 3 | 位姿距停泊点 < 0.10 m **且** `|cmd_vel|` < 0.01 持续 2 s | 纯被动观测 | 需要实车位姿话题 |

> **建议**：对外交付走第 1 条（比赛协议最稳），本地演示走第 3 条（不用碰实车程序）。两条都保留，配置切换。

### 2.3 超时与回退

| 阶段 | 超时 | 超时后 |
|---|---|---|
| PARSED → REAL_NAV | — | — |
| REAL_NAV | 180 s | 播报「实车未到位」→ FAILED，**不触发仿真** |
| PARKED 判定 | 30 s | 同上 |
| SIM_RUNNING | 沿用现有 420 s | 播报「仿真超时」→ FAILED |

**核心原则：仿真只能被"已经发生的事实"触发，不能被我方的超时或猜测触发。**

### 2.4 与现有 `fake_ready_pub` 的关系（防止双触发）

| 模式 | `auto_ready` | 说明 |
|---|---|---|
| `sim`（开发/演示） | `true` | 保留现在的"延时假就绪"，用于单跑仿真 |
| `real` | `false` | 不启动仿真 |
| `hybrid`（正式） | **必须 `false`** | 否则延时信号会抢在实车停稳前把仿真点着 |

`demo.launch` 里要让 `auto_ready` **跟随 `mode` 自动取值**，不要留两个独立开关——两个开关迟早会被配错。

---

## 三、最小改动清单（文件级，确认后才写）

| 类型 | 路径 | 作用 |
|---|---|---|
| **新增** | `src/sim_collab/scripts/voice_dispatch.py` | 订阅 `/question`；解析；按 mode 分派；发 `/sim_collab/ready`；订阅 `/sim_collab/announce` 触发播报 |
| **新增** | `src/sim_collab/config/voice_rules.yaml` | 三张词表 + `mode` + `default_target` + `confirm_required` |
| **新增** | `src/sim_collab/launch/voice.launch` | 启动 `voice_dispatch`；实车在连时一并拉起 `speech_command` |
| **修改** | `src/sim_collab/launch/demo.launch` | 增加 `voice` / `mode` 参数；`auto_ready` 改为跟随 `mode` |
| **不改** | `sim_collab_node.cpp` | 入口仍是 `/sim_collab/ready`（String），一行不动 |
| **不改** | `spawn_cubes.py`、`math.world`、`grasp_attach.py`、地图参数 | 比赛红线 |

**改动量：1 个新节点（约 200 行 Python）+ 2 个 launch + 1 个 yaml，业务逻辑零改动。**

---

## 四、验收用例（8 条，一句话对一种行为）

| # | 指令 | 期望 item | 期望 target | 期望动作 |
|---|---|---|---|---|
| 1 | 把食品送到仓库 | Food | 跟随配置 | 按配置执行 |
| 2 | 在仿真里把食品送到食品区 | Food | sim | 只发 ready |
| 3 | 让小车把电子产品送到仓库 | Electronics | real | 只走实车 |
| 4 | 实车先送日用品，仿真跟上 | Daily_Necessities | hybrid | 实车 → 停稳 → 仿真 |
| 5 | 送一下 | — | — | 播报「没听清送什么」，不执行 |
| 6 | 把电子产品和食品都送过去 | Electronics | 跟随配置 | 取先出现的，播报确认 |
| 7 | 仿真和实车一起跑食品 | Food | hybrid | 按协同处理 |
| 8 | （静默 / 空白） | — | — | 忽略，状态不变 |

验收标准：8/8 行为符合预期；且用例 3/4 在**实车未停稳时绝不出现 `/sim_collab/ready`**（订阅 `rostopic echo /sim_collab/ready` 旁证）。

---

## 五、风险与未决项

1. **VM 没有麦克风**：`vosk / pyaudio / speech_recognition` 都没装，只有 `aplay/paplay`。所以 VM 上语音输入只能靠 `rostopic pub /question "..."` 模拟；真实识别留在实车（讯飞 AIUI 在那个包里的 C++ 节点）。
2. **实车现在不在场**：`real` / `hybrid` 要么等实车接上，要么先写一个 stub 节点假装实车（发停车位姿 + 可选发 ready）。
3. **播报**：`~/ucar_ws/src/speech_command/voice_play.py` 用 pydub 播 mp3，但依赖 `pydub` 未必装了——需要确认，或退化为 `aplay` 播 wav。
4. **讯飞 AIUI 节点在 VM 上大概率跑不起来**（无麦克风、需授权），所以 `voice.launch` 要把 `speech_command` 做成可选 include。

---

## 六、需要你拍板的三件事

1. **实车现在接在这台 VM 上吗？** 没有的话，`hybrid` 先按 "stub 实车" 做，等硬件到位再换第 1 条判据。
2. **允许新增 `voice_dispatch.py` 节点吗？**（约 200 行，放在 `sim_collab` 包内，不动现有节点）
3. **演示时想要哪种交互？**
   - A：一句话同时驱动实车+仿真（`hybrid`）
   - B：两句分开说（"实车先送" → "仿真开始"）
   - C：默认只跑仿真，正式场合才切 `hybrid`

确认后我按第三章清单落地，先做 1、2 两个文件，跑通 8 条验收用例，再接播报。
