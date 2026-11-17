# 项目识别（本目录 = 2026 智能车竞赛仿真）

> **调试经验包**：`~/gazebo_ws/ROS_DEBUG_GUIDE.md` —— 12 个让仿真跑起来的关键改动、调试方法论、
> Windows↔VM 工具坑、给 Codex 的工作约定。**排查任何导航/抓取问题前先读它。**
本目录 `~/gazebo_ws` 是**机械臂夹爪取放竞赛仿真**（子任务 3）。
**先读同目录的 `SIMULATION.md`** 了解项目特征、与其他仿真的区别、启动方式和验收标准。
# 运行位置判定（最先执行这一步！）

用 `hostname` 判断你运行在哪里：

- `hostname` 输出 **ucar** 且 `~/gazebo_ws` 存在 → **你已经在虚拟机本机上**。
  直接本地执行命令，**不要** `ssh gazebo-vm`（那是从 Windows 连过来时才用的）。
  每条 ROS 命令前先：`source /opt/ros/noetic/setup.bash; source ~/gazebo_ws/devel/setup.bash`
- 否则（你在 Windows 上）→ 所有命令通过 `ssh gazebo-vm "命令"` 执行，
  远程命令开头同样要先 source ROS 环境。

# AGENTS.md — Gazebo 仿真虚拟机操作指南

## 远程环境

所有 ROS/Gazebo 工作都在一台 Ubuntu 20.04 虚拟机上，通过 SSH 别名 `gazebo-vm` 访问：

```bash
ssh gazebo-vm "命令"          # 每条命令都要通过 ssh 执行
ssh gazebo-vm "bash 脚本"     # 长脚本用 base64 传输：见下
```

- 用户 `ucar`，免密公钥已配置，无需输入密码
- **Windows 上没有 sshpass**；需要 sudo 的命令用：`echo '<REDACTED>' | sudo -S 命令`
- SSH 会话没有 ROS 环境，远程命令开头必须先 source：

```bash
ssh gazebo-vm "source /opt/ros/noetic/setup.bash; source ~/gazebo_ws/devel/setup.bash; rostopic list"
```

复杂脚本先在本地写好，base64 传过去执行（避免引号转义问题）：

```bash
# PowerShell
$b64 = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes($script))
ssh gazebo-vm "echo $b64 | base64 -d | bash"
```

传文件用 scp：

```bash
scp 本地文件 gazebo-vm:/home/ucar/目标路径
scp gazebo-vm:/home/ucar/远程文件 本地路径
```

## 环境布局

| 路径 | 内容 |
|---|---|
| `~/gazebo_ws` | 主仿真工作空间：car3（机器人）、gazebo_nav、gazebo_map、pose_drive（底盘插件）、sim_collab（协同节点） |
| `~/carto_ws` | Cartographer 源码编译（勿动） |
| `~/gazebo_ws/src/sim_collab/maps/scene.yaml` | 导航地图（用户优化版，res 0.011255，勿改参数） |
| `~/gazebo_ws/src/car3/models/cube/` | 物块 SDF（已改软接触，有 .bak 备份） |

## 启动仿真（GUI，需在虚拟机桌面已登录状态下）

```bash
ssh gazebo-vm 'export DISPLAY=:0; nohup bash ~/start_sim.sh > /tmp/sim.log 2>&1 &'
# 等 30 秒后
ssh gazebo-vm 'export DISPLAY=:0; nohup bash ~/start_nav.sh > /tmp/nav.log 2>&1 &'
# 触发任务：Food / Daily_Necessities / Electronics
ssh gazebo-vm 'source /opt/ros/noetic/setup.bash; source ~/gazebo_ws/devel/setup.bash; rostopic pub -1 /sim_collab/ready std_msgs/String "data: Food"'
```

## 关键事实（勿重复踩坑）

1. **不要升级 Ubuntu 22.04**——已设 Prompt=never；整个栈基于 Noetic。
2. `odom.twist` 是位姿差分真实速度（已修复）；`pose_drive` 是位姿直写底盘，**可以穿墙**，别给穿墙轨迹。
3. 机械臂关节发命令必须走**最短路径归一化**（sim_collab 的 arm() 已实现），裸发绝对角度会绕圈。
4. 夹爪开度：开 1.30（勿用 1.50，会 PID 失稳飞转），关 0.76（勿用 0.60，会挤飞物块）。
5. 放置精度靠 TCP 闭环（已实现），不要依赖车体朝向。
6. `spawn_cubes.py`、`math.world` 是比赛文件，**不许修改**。
7. 地图 `scene.pgm`（500×350）是用户优化版，resolution 0.011255 / origin [-2.4476,-3.4330] 已验证，勿改。
8. Noetic 没有 ros-noetic-cartographer 包；Cartographer 已源码编译进 /usr/local（勿动）。

## 常用诊断

```bash
ssh gazebo-vm "source /opt/ros/noetic/setup.bash; source ~/gazebo_ws/devel/setup.bash; rostopic hz /scan"
ssh gazebo-vm "tail -30 /tmp/sim.log /tmp/nav.log"
ssh gazebo-vm "grep -a 'sim_collab' ~/.ros/log/latest/rosout.log | tail -20"
```
