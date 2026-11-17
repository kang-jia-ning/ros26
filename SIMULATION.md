# 本项目是什么（2026 智能车竞赛仿真）

`~/gazebo_ws` 就是**比赛仿真**：机械臂夹爪取放（子任务 3 仿真协同）。
其他目录（catkin_ws / ucar_ws / wpr_simulation / carto_ws）都是**别的项目**，与本任务无关，不要启动它们。

## 特征识别（怎么确认你没开错）

- 工作空间：`~/gazebo_ws`，核心包 `car3`（机器人：底盘+5自由度机械臂+平行夹爪）
- 世界文件：`~/gazebo_ws/src/car3/world/math.world`（5.6×3.9 m 厂区，含隔断迷宫、
  三个仓库地贴 Food/Daily_Necessities/Electronics、10 个随机锥桶、3 个贴图物块）
- 协同包：`sim_collab`（子任务 3 节点：就绪信号 → 取货 → 搬运 → 放置 → 播报）
- 视觉特征：白色小车顶上装黑色机械臂，地面有蓝框仓库标线和中文标牌墙

## 与本机其他仿真的区别

| 目录 | 是什么 | 与本任务关系 |
|---|---|---|
| `~/gazebo_ws` | **2026 竞赛仿真（本任务）** | ✅ 唯一要操作的 |
| `~/catkin_ws` | ROS 教程练习包（话题/服务/雷达/SLAM 入门） | 无关，勿启动 |
| `~/ucar_ws` | 实车 ucar 的导航/语音包（mp3、航点） | 无关 |
| `~/wpr_simulation` | WPR 单轮自平衡车仿真 | 无关 |
| `~/carto_ws` | Cartographer SLAM 源码编译 | 无关 |

## 启动方式（GUI）

```bash
bash ~/start_sim.sh    # Gazebo 界面 + sim_collab + 物块生成
bash ~/start_nav.sh    # 地图 + 真值定位 + move_base + RViz
bash ~/run_task.sh     # 触发任务：Food / Electronics / Daily_Necessities
```

## 全流程验收标准

`/sim_collab/announce` 出现「仿真任务已完成，已将Food放入食品区」，
物块落在对应仓库地贴 0.25 m 半径内。

## 红线（比赛规则 + 已验证约束）

1. `spawn_cubes.py`、`math.world` 不可修改（裁判检查）
2. 地图 `scene.yaml` 的 resolution/origin 已标定，勿改
3. 不要升级 Ubuntu 22.04（会摧毁 Noetic 全栈）
4. 夹爪开度：开 1.30 / 关 0.76，勿用其他值（会失稳或挤飞物块）
5. 环境细节与踩坑清单见同目录 `AGENTS.md`
