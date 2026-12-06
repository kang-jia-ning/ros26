# ros26 · 智能车竞赛仿真协同（ROS Noetic + Gaze 11）

![ROS Noetic](https://img.shields.io/badge/ROS-Noetic-blue)
![Ubuntu 20.04](https://img.shields.io/badge/Ubuntu-20.04-orange)
![Gazebo 11](https://img.shields.io/badge/Gazebo-11-brightgreen)
![Python 3.8](https://img.shields.io/badge/Python-3.8-yellow)
![License](https://img.shields.io/badge/License-MIT%20%2F%20BSD-green)

## 1. 项目概述

本项目是 2026 智能车竞赛「仿真系统协同」子任务的 Gazebo 仿真工程：一台__麦克纳姆轮移动机器人 car3__（底盘 + 5 自由度机械臂 + 平行夹爪）在每局随机布局的厂区里接单，靠深度相机认出目标物块和仓库标牌，完成「取货 → 避障搬运 → 仓库放置 → 落点校验 → 语音播报」的完整流程。

一句「__小车，把食品送到仓库__」即可触发；没有麦克风时，一条 `rostopic pub` 等价。

__核心场景__：智慧工厂配送。操作员说的是品类（食品），场地上写的是物块（「食品物块」）和目的地（「食品加工车间」标牌），机器人要把三者对应起来，并把物块零接触地送进对应仓库区。

| 指标 | 结果（v73 随机布局验收） |
| --- | --- |
| 通过率 | __9/9__（3 轮 × 3 品类，每局重新随机生成布局） |
| 落点误差 | __15.0 – 44.2 mm__（验收容差 250 mm） |
| 接触 | 机器人与墙体 / 锥桶 __0 次__ |
| 仿真速率 | 0.44 – 0.59 sim/wall |
| 单轮耗时 | 260 – 350 s 墙钟 |

> 数据出处：`REPORT.md`「v73 最终随机验收」一节。场地每局随机，__单次跑通不算通过__，以上结论均来自多局验收；历次失败同样保留在 `REPORT.md` 中。

---

## 2. 效果展示

以下都是虚拟机桌面上真实运行的画面：`bash tools/start_all.sh --text` 启动，再用 `rostopic pub` 触发「小车 把 食品 送到 仓库」。场地每局随机，图片取自三次独立运行，所以各图里的锥桶位置并不相同；取图方法见 [`docs/images/README.md`](docs/images/README.md)。

![Gazebo 全景](docs/images/gazebo-overview.png)

> Gazebo 中的厂区：外圈围墙、内部隔墙、每局随机摆放的 10 个锥桶、三个蓝色分区框，以及停在起点工位里的 car3。

一次完整任务的四个时刻：

| ① 伸手抓取 | ② 夹起搬运 | ③ 放入仓库 | ④ 放置完成 |
| :---: | :---: | :---: | :---: |
| ![伸手抓取](docs/images/gazebo-grasp.png) | ![夹起搬运](docs/images/gazebo-carry.png) | ![放入仓库](docs/images/gazebo-place.png) | ![放置完成](docs/images/gazebo-done.png) |
| 取货相机认出「食品物块」，机械臂伸向物块 | 夹爪夹住物块并举起，随后导航前往仓库 | 在目标车间前停稳，机械臂把物块送进蓝框 | 物块停在「食品加工车间」蓝框内，机械臂收回 |

![RViz 调试界面](docs/images/rviz-navigation.png)

> RViz（配置文件 `car3_nav.rviz`）。中间是导航地图：深色为墙体，橙色为激光点，绿色为全局路径，红色箭头是导航目标，粉色和青色的带是代价地图。右侧是相机画面：机械臂相机里正夹着物块；下面两块是「最近一次识别成功」的帧——取货识别结果里的物块、仓库识别结果里框出的「食品」标牌。

仓库里已有的真实素材——物块标签和仓库标牌的贴图，视觉节点识别的就是它们：

| 品类 | 物块标签贴图 | 仓库标牌贴图 |
| --- | --- | --- |
| `Food` 食品 | ![食品物块](src/car3/models/cube/meshes/Food.png) | ![食品加工车间](src/car3/models/sign/meshes/FPW.png) |
| `Daily_Necessities` 日用品 | ![日用品物块](src/car3/models/cube/meshes/Daily_Necessities.png) | ![日用品加工车间](src/car3/models/sign/meshes/DNPW.png) |
| `Electronics` 电子产品 | ![电子物块](src/car3/models/cube/meshes/Electronics.png) | ![电子产品生产车间](src/car3/models/sign/meshes/EMW.png) |

---

## 3. 项目背景与任务定义

### 3.1 背景

智慧工厂的分拣订单同时涉及三种表述：操作员口头说的是__意图__（「取食品」），货架上是__实物__，生产区给出的是__目的地__。机器人只有把三者对应起来，才能给出可检查的交付结果。竞赛原型以采购任务为主线：实体车读码确定类别，到拣货区取货，等待仿真侧反馈，最后返回终点结算。

本仓库承担其中的__仿真端__：在 Gazebo 中复刻一套「语音接单 + 取放」任务，让整套交互流程可以先在仿真里反复验收，再迁移到实车。

### 3.2 场地

场地文件是 `src/car3/world/math.world`（竞赛规则保护的__比赛文件，不可修改__）：

- 厂区约 5.6 m × 3.9 m，内含隔断迷宫（17 个墙体碰撞盒）；
- 三个仓库区：食品区、日用品区、电子产品区，各有地贴和中文标牌墙；
- 每局由 `src/car3/scripts/spawn_cubes.py`（同样是比赛文件）随机生成：
  - 3 个边长 4 cm 的贴图物块，分别贴「食品物块」「日用品物块」「电子物块」标签，落入 3 个候选区域（区域与模型名的对应__每局打乱__，所以 `cube_0` 不一定在哪个区域）；
  - 10 个锥桶，间距不小于 0.62 m。

因为布局每局不同、路线难度差别很大，验收必须在多局上进行。

### 3.3 任务定义

- __正式口径__：一轮只跑一个品类。`Food` / `Daily_Necessities` / `Electronics` 是供选择的任务池，三选一。
- __流程__：语音或文字接单 → 前往取货观察位，多视角拍照识别目标物块 → 到取货点对位抓取 → 收臂搬运，避让随机锥桶和墙体 → 仓库标牌 OCR 确认 → 泊库 → TCP 导引放置 → 落点精度校验 → 出库并播报。

| 品类 | 中文 | 物块模型 | 仓库区 | 标牌文字 |
| --- | --- | --- | --- | --- |
| `Food` | 食品 | `cube_0` | 食品区 | 食品加工车间 |
| `Daily_Necessities` | 日用品 | `cube_1` | 日用品区 | 日用品加工车间 |
| `Electronics` | 电子产品 | `cube_2` | 电子产品区 | 电子产品生产车间 |

### 3.4 完成判据

一次任务__通过__需要同时满足：

1. `/sim_collab/done` 收到 `OK|品类|区`，例如 `OK|Food|食品区`；
2. `/sim_collab/announce` 收到「仿真任务已完成，已将Food放入食品区」；
3. 物块静止后落在对应仓库区中心 __0.25 m__ 范围内；
4. 全程机器人与墙体 / 锥桶__零接触__，无穿墙，无人工干预，不用 `rostopic pub` 补发 `ready` / `done` / `announce`。

任一阶段失败时发布 `FAIL|品类|阶段`，阶段取值见第 8.4 节。

---

## 4. 系统架构

### 4.1 总体设计

系统按「入口 → 编排 → 执行 → 仿真」四层组织，各层之间只用 ROS 话题、服务和 action 解耦。协同节点对外接口是冻结的：`/sim_collab/ready` 进，`/sim_collab/{status,done,announce}` 出，所以更换语音后端、更换地图都不需要改 `sim_collab_node.cpp`。

| 层级 | 组件 | 职责 |
| --- | --- | --- |
| __入口层__ | `voice_dispatch.py`、`voice_rules.py`、`scripts/asr/` | 语音识别或接收文字指令，解析品类，语音播报 |
| __编排层__ | `sim_collab_node`（C++） | 任务状态机：调度导航、视觉、机械臂，判定成败 |
| __执行层__ | `move_base`（`NavfnROS` + `CollabLocalPlanner`）、`ros_control`、`pickup_vision.py`、`warehouse_ocr.py` | 路径规划与避障、关节控制、视觉识别与定位 |
| __仿真层__ | Gazebo 11、`pose_drive` 插件、`map_server`、`odom_to_map.py`、`nav_scan.py` | 场景与传感器、底盘运动、定位、激光预处理 |

### 4.2 架构图

```
[入口]   麦克风 --arecord(16 kHz)--> asr/vosk_backend.py     离线识别（Vosk 小模型 + 命令语法）
         麦克风 --arecord---------> asr/xfyun_backend.py     在线识别（可选，密钥放仓库外）
         文字触发 ----------------> rostopic pub /question
                     |
                     v
         voice_dispatch.py   <---- config/voice_rules.yaml（唤醒词 + 同义词）
           |   解析品类；播报：espeak-ng（本地）/ asr/xfyun_tts.py（在线，可选）
           |   /sim_collab/ready  =  Food | Daily_Necessities | Electronics
           v
[编排]   sim_collab_node（C++，任务状态机 run()）
           |-- MoveBaseAction ------------> move_base
           |                                 全局规划 navfn/NavfnROS
           |                                 局部规划 sim_collab/CollabLocalPlanner（自研插件）
           |                                    '-- /cmd_vel --> [仿真] pose_drive 插件（位姿直写底盘）
           |-- /arm_controller/command ------> ros_control：5 轴机械臂（JointTrajectory）
           |-- /gripper_controller/command --> ros_control：平行夹爪（r_joint）
           |-- /sim_collab/detect_pickup ----> pickup_vision.py    底盘取货相机 RGB-D
           |-- /sim_collab/detect_warehouse -> warehouse_ocr.py    底盘仓库相机 RGB-D + RapidOCR
           |-- /scan ------------------------> nav_scan.py（去车体自回波）--> /scan_nav --> costmap_2d
           |-- /map <------------------------ map_server（maps/navigation_world.pgm）
           |   map->odom <------------------- odom_to_map.py（仿真真值，恒等变换）
           |-- /sim_collab/status | done | announce --> voice_dispatch.py 播报、RViz 观察
           v
[仿真]   Gazebo 11：math.world（迷宫厂区）+ spawn_cubes.py（每局随机 3 个物块 + 10 个锥桶）
```

<details>
<summary>Mermaid 版本（GitHub 可直接渲染）</summary>

```mermaid
graph LR
    MIC["麦克风 / 文字输入"] --> VD["voice_dispatch<br/>唤醒词 + 同义词解析"]
    VD -->|"sim_collab/ready"| NODE["sim_collab_node<br/>任务状态机"]
    NODE -->|"MoveBaseAction"| MB["move_base<br/>NavfnROS + CollabLocalPlanner"]
    MB -->|"cmd_vel"| PD["pose_drive 插件<br/>位姿直写底盘"]
    NODE -->|"关节指令"| ARM["ros_control<br/>5 轴臂 + 平行夹爪"]
    NODE -->|"detect_pickup / detect_warehouse"| VIS["pickup_vision / warehouse_ocr<br/>RGB-D + OCR"]
    NODE -->|"status / done / announce"| VD
    GZ["Gazebo 11<br/>math.world + 随机物块与锥桶"] --- PD
    GZ --- VIS
    GZ --- ARM
```

</details>

### 4.3 数据流

一次任务的数据流如下（以 Food 为例）：

1. __接单__：识别文本或人工输入发布到 `/question`；`voice_dispatch.py` 去掉空白和标点后按词表解析出品类，向 `/sim_collab/ready` 发布 `Food`，并播报「收到，正在前往取货」。
2. __取货观察__：`sim_collab_node` 收臂到行驶姿态，经 `move_base` 导航到取货观察位，转动车体到多个朝向拍照；`pickup_vision.py` 用底盘取货相机的 RGB-D 图像读出目标物块的标签并解算位姿（服务 `/sim_collab/detect_pickup`）。
3. __抓取__：导航到取货点，张开夹爪、伸展机械臂，按__ TCP 坐标闭环__对位后闭合；`grasp_attach.py` 报告 `GRASPING` 后提起并收臂到搬运姿态，`voice_dispatch.py` 播报「已抓取，正在运送」。
4. __仓库识别__：导航到仓库观察位，`warehouse_ocr.py` 用仓库相机识别标牌文字（同义词归一化，如「电子」也算 `Electronics`），结合深度值算出标牌和库位中心（服务 `/sim_collab/detect_warehouse`）。
5. __泊库与放置__：`parkAtWarehouse()` 在选站时检查机械臂展开弧线，停稳后展开机械臂，把 TCP 闭环导引到库位中心 0.05 m 以内，再降臂、开爪。
6. __校验与出库__：收臂后用同一台相机确认物块静止，计算落点误差（超过 0.25 m 判失败），然后驶离仓库。
7. __结案__：发布 `OK|Food|食品区` 与播报句，`voice_dispatch.py` 播报原文。

---

## 5. 功能特性

| 特性 | 说明 | 代码位置 |
| --- | --- | --- |
| __语音 / 文字接单__ | 必须带唤醒词（小车 / 开始 / 送货）；任务进行中拒绝新单；含「实车 / 真车」的句子被忽略 | `src/sim_collab/scripts/voice_dispatch.py`、`voice_rules.py`、`config/voice_rules.yaml` |
| __双识别后端__ | 离线 Vosk（默认）和在线讯飞（可选）；讯飞密钥只从仓库外的 `~/.config/voice/xfyun.yaml` 读取 | `src/sim_collab/scripts/asr/`（`base.py`、`vosk_backend.py`、`xfyun_backend.py`） |
| __双播报引擎__ | 讯飞在线 TTS（可选）失败时自动回退到本地 `espeak-ng` | `voice_dispatch.py`（`Speech`）、`asr/xfyun_tts.py` |
| __随机场景__ | 每局重新随机生成物块位置与锥桶布局 | `src/car3/scripts/spawn_cubes.py`（比赛文件） |
| __位姿直写底盘__ | 绕开 ODE 摩擦传力不稳定的问题；带外部传送检测和碰撞让步 | `src/pose_drive/src/pose_drive_plugin.cpp` |
| __自研局部规划器__ | `nav_core::BaseLocalPlanner` 插件，显式做足迹碰撞检查的全向跟踪，支持膨胀区内的逃逸步 | `src/sim_collab/src/collab_local_planner.cpp`、`local_planner_plugin.xml` |
| __激光自回波过滤__ | 用碰撞网格在激光平面上的截面，剔除车身自身的回波而不清除被遮挡空间 | `src/sim_collab/scripts/nav_scan.py` |
| __仿真真值定位__ | `map → odom` 恒等变换（实测与 Gazebo 真值差为 0）；保留 AMCL 全向轮模型配置备选 | `scripts/odom_to_map.py`、`src/ground_truth_tf.cpp`、`gazebo_nav/launch/config/amcl/amcl_omni.launch` |
| __深度相机视觉__ | 取货物块标签识别 + 定位；仓库标牌 OCR + 深度定位 | `scripts/pickup_vision.py`、`scripts/warehouse_ocr.py`、`urdf/warehouse_camera.urdf.xacro`、`srv/DetectWarehouse.srv` |
| __机械臂抓取与放置__ | 关节最短路径归一化、TCP 闭环对位与导引、搬运姿态收拢 | `src/sim_collab/src/sim_collab_node.cpp`（`arm()`、`alignAndClose()`、`run()`） |
| __卡死兜底__ | 停滞监督、横移 / 倒车恢复、换观察位重试 | `sim_collab_node.cpp`（`moveBaseTo()`、`strafeWarehouseEntrance()`） |
| __一键启动__ | 一条命令拉起 Gazebo、导航、语音与协同节点，启动前清理残留实例 | `tools/start_all.sh` |
| __验收工具链__ | 单局 / 批次自动运行、接触审计、仿真速率健康判据 | `tools/entrance_acceptance/` |

---

## 6. 环境依赖

| 项 | 版本 / 说明 |
| --- | --- |
| 操作系统 | Ubuntu 20.04 LTS（__不要升级到 22.04__，整个栈基于 ROS 1） |
| ROS | Noetic（`ros-noetic-desktop-full`） |
| Gazebo | 11（参考环境为 11.15.1） |
| Python | 3.8（系统自带；参考环境 3.8.10） |
| OpenCV / PyYAML | 系统包 `python3-opencv`（4.2.0）、`python3-yaml`（5.3.1），`cv_bridge` 依赖它们 |
| OCR | `rapidocr-onnxruntime` 1.4.4、`onnxruntime` 1.16.3、`numpy` 1.24.4 等，版本锁定在 `src/sim_collab/config/warehouse_ocr_requirements.txt` |
| 语音识别 | `vosk`（参考环境 0.3.45）+ Vosk 中文小模型；在线后端另需 `websocket-client` |
| 音频工具 | `alsa-utils`（`arecord` 录音、`aplay` 播放）、`espeak-ng`（本地中文播报） |
| ROS 功能包 | `move_base`、`navfn`、`map_server`、`amcl`、`costmap_2d`、`nav_core`、`base_local_planner`、`pluginlib`、`gazebo_ros`、`gazebo_ros_control`、`ros_control`（`controller_manager`、`position_controllers`、`joint_state_controller`）、`robot_state_publisher`、`cv_bridge`、`message_filters`、`tf2_ros`、`tf2_geometry_msgs`、`xacro` |
| 图形会话 | 必须有运行中的 Xorg（已登录桌面）：Gazebo 相机插件依赖它 |

参考环境：VMware 虚拟机，Ubuntu 20.04.6，12 vCPU，8 GB 内存。

---

## 7. 快速开始

> ⚠️ __克隆路径必须是 `/home/ucar/gazebo_ws`。__ `src/car3/urdf/car3.urdf` 第 969 行用绝对路径加载底盘插件（`/home/ucar/gazebo_ws/devel/lib/libpose_drive_plugin.so`），换路径或换用户名后插件加载不到，表现为__小车不动__。受保护地图 `src/sim_collab/maps/scene.yaml` 第 1 行同样是绝对路径（默认启动入口不使用它）。这两个文件在验收中使用，仓库未作改动；如需迁移请自行同步修改。`tools/start_all.sh` 本身不写死路径。

```bash
# 1) 克隆
git clone https://github.com/kang-jia-ning/ros26.git ~/gazebo_ws
cd ~/gazebo_ws

# 2) 系统依赖
sudo apt install -y ros-noetic-desktop-full ros-noetic-navigation ros-noetic-navfn \
    ros-noetic-ros-control ros-noetic-gazebo-ros-control \
    ros-noetic-position-controllers ros-noetic-joint-state-controller \
    alsa-utils espeak-ng

# 3) Python 依赖
python3 -m pip install --user --no-deps -r src/sim_collab/config/warehouse_ocr_requirements.txt
python3 -m pip install --user vosk websocket-client
# Vosk 中文小模型（16 kHz），解压为 ~/voice/vosk-model
mkdir -p ~/voice && tar -xzf vosk-model-small-cn-0.22.tar.gz -C ~/voice \
    && mv ~/voice/vosk-model-small-cn-0.22 ~/voice/vosk-model

# 4) 编译
source /opt/ros/noetic/setup.bash
catkin_make -j4
source devel/setup.bash

# 5) 启动（先在 VMware 窗口登录 Ubuntu 桌面）
bash tools/start_all.sh            # Gazebo + RViz + 离线语音识别
# bash tools/start_all.sh --text   # 没有麦克风时：不启用语音识别，用文字触发
```

启动脚本提示约 90 秒后就绪，实际以终端出现「__仿真就绪，语音任务入口已接通__」为准（虚拟机桌面上开着 Gazebo 和 RViz 实测约 12 秒）。这句话是语音入口确认 Gazebo 模型、关节控制器、move_base 和 `map → base_link` 变换都可用之后才打印的。看到它以后触发任务：

```bash
#    语音：对麦克风说「小车，把食品送到仓库」
#    文字（等价，另开一个终端）：
source /opt/ros/noetic/setup.bash; source ~/gazebo_ws/devel/setup.bash
rostopic pub -1 /question std_msgs/String "data: '小车 把 食品 送到 仓库'"
```

任务结束时 `/sim_collab/done` 输出 `OK|Food|食品区`，终端播报「仿真任务已完成，已将Food放入食品区」。验收记录里一轮 260 – 350 s 墙钟（第 12.1 节）；开着 Gazebo 和 RViz 的桌面环境更慢，整理本仓库时实测 6 – 8 分钟（见第 12.4 节）。

`tools/start_all.sh` 的其他用法：

```bash
bash tools/start_all.sh --help     # 查看用法
bash tools/start_all.sh --no-gui   # 不开 Gazebo / RViz 窗口，省 CPU
```

---

## 8. 使用说明

### 8.1 语音指令

| 你说的话（示例） | 解析结果 |
| --- | --- |
| 「小车，把食品送到仓库」「小车，把食物送过去」「小车，把水果送一下」 | `Food` |
| 「小车，把日用品送一下」「小车，把生活用品送到仓库」「小车，把毛巾 / 纸巾送过去」 | `Daily_Necessities` |
| 「小车，把电子产品送过去」「小车，把电脑 / 电器送到仓库」 | `Electronics` |

规则（`config/voice_rules.yaml`，同义词表可自行增删）：

- __必须带唤醒词__（`小车`、`开始`、`送货`），否则不派单；
- 空白和标点会被忽略，「小车 把 食品 送到 仓库」和「小车，把食品送到仓库」等价；
- 一句话里出现多个品类时，取__先提到__的那个；
- 含「实车」「真车」的句子被忽略，避免把发给实体车的指令当成仿真任务；
- 任务执行中再来一句，播报「上一单还在执行」；没解析出品类时播报「没听清要送什么」。

### 8.2 文字触发

```bash
rostopic pub -1 /question std_msgs/String "data: '小车 把 食品 送到 仓库'"
rostopic pub -1 /question std_msgs/String "data: '小车 把 日用品 送到 仓库'"
rostopic pub -1 /question std_msgs/String "data: '小车 把 电子产品 送到 仓库'"
```

`/question` 是语音识别和人工输入共用的入口，调度节点不区分来源。

### 8.3 话题与服务

| 名称 | 类型 | 方向（对协同节点） | 说明 |
| --- | --- | --- | --- |
| `/question` | `std_msgs/String` | — | 指令原文，`voice_dispatch.py` 订阅 |
| `/sim_collab/ready` | `std_msgs/String` | 入 | 任务派单：`Food` / `Daily_Necessities` / `Electronics` |
| `/sim_collab/status` | `std_msgs/String` | 出 | 阶段状态文本 |
| `/sim_collab/done` | `std_msgs/String` | 出 | 终态：`OK\|品类\|区` 或 `FAIL\|品类\|阶段` |
| `/sim_collab/announce` | `std_msgs/String` | 出 | 完成播报原文 |
| `/sim_collab/detect_pickup`、`/sim_collab/detect_warehouse` | `sim_collab/DetectWarehouse` | 调用 | 视觉识别与定位 |
| `/scan` → `/scan_nav` | `sensor_msgs/LaserScan` | 订阅 | 去自回波后的激光，供代价地图使用 |
| `/pickup_camera/*`、`/warehouse_camera/*` | RGB + 深度 | — | 底盘两路深度相机 |
| `/cmd_vel` | `geometry_msgs/Twist` | 发布 | 底盘速度指令，由 `pose_drive` 插件执行 |

观察任务进度：

```bash
rostopic echo /sim_collab/status
rostopic echo /sim_collab/done
rostopic echo /sim_collab/announce
```

### 8.4 终态与失败阶段

| 终态 | 含义 |
| --- | --- |
| `OK\|Food\|食品区` | 任务通过 |
| `FAIL\|Food` | 抓取失败 |
| `FAIL\|Food\|arm_interlock` | 机械臂联锁未满足 |
| `FAIL\|Food\|nav_pick` | 取货阶段导航失败 |
| `FAIL\|Food\|warehouse_ocr` | 没能识别出仓库标牌 |
| `FAIL\|Food\|nav_warehouse` | 泊库失败或停稳超时 |
| `FAIL\|Food\|place` | 放置导引、释放或落点校验失败 |
| `FAIL\|Food\|warehouse_exit` | 放置后驶离仓库失败 |

失败即停：一次任务内不自动跳过阶段，也不伪造成功。

### 8.5 启动参数

默认入口是 `roslaunch sim_collab voice_debug.launch`（`tools/start_all.sh` 封装了它），可用的 launch 参数：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `gui` | `true` | 是否显示 Gazebo 界面 |
| `rviz` | `true` | 是否启动 RViz（配置 `rviz/car3_nav.rviz`） |
| `asr_enabled` | `true` | 是否启用麦克风识别；`false` 时只保留文字入口 |
| `asr_backend` | `xfyun` | `vosk`（离线）或 `xfyun` / `xun`（在线）；`tools/start_all.sh` 固定传 `vosk` |
| `mic_device` | `default` | ALSA 录音设备，如 `plughw:CARD=AudioPCI,DEV=0` |
| `speech_engine` | `tts_xfyun` | `tts_xfyun`（在线）或 `tts_local`（`espeak-ng`） |
| `xfyun_config` | `~/.config/voice/xfyun.yaml` | 讯飞凭据文件，__只放在仓库外__ |
| `pickup_backend` | `ocr` | 取货识别后端：`ocr` 或 `template` |

其他 launch 文件：

| 文件 | 用途 |
| --- | --- |
| `demo.launch` | Gazebo + 两路视觉 + 协同节点（不含导航和语音），30 秒后发一次模拟就绪信号（默认 `Food`），用于单独调试仿真与视觉 |
| `sim_collab.launch` | 只起协同节点 |
| `nav_scene.launch` | 地图 + 真值定位 + `move_base`（`use_amcl:=true` 可切到 AMCL） |
| `voice.launch` | 只起语音调度节点 |

---

## 9. 核心算法与实现要点

每一条都对应真实的失败现场，归因过程和原始日志见 `REPORT.md` 与 `ROS_DEBUG_GUIDE.md`。

### 9.1 位姿直写底盘

Gazebo 自带的 `libgazebo_ros_planar_move` 靠速度驱动，转向依赖地面摩擦传力。在这个轻质底盘 + 运动臂的系统里实测：`wz=0.30` 转 1.5 s 只转了 __0.012 rad__。`pose_drive` 插件改为__每帧直接写回位姿__（`PoseDrivePlugin::OnUpdate`）：

- 位姿状态由插件自己持有（`cmd_pose_`），不每帧从物理引擎读回，避免机械臂的反作用力把车推着漂移；
- 检测外部传送（位移超过 0.30 m 或转角超过 0.60 rad）才采纳世界位姿；
- 发生接触时沿被推方向让出最多 4 mm，物块只会被推开而不会被弹飞；
- `odom.twist` 用位姿差分计算而不是回填指令值——回填会让局部规划器的速度窗口判空，表现为 `cmd_vel` 恒为零。

> 副作用：位姿直写意味着底盘__可以穿墙__。任何「绕不过去就穿过去」的兜底都是错的，必须如实报 `FAIL`。

代码：`src/pose_drive/src/pose_drive_plugin.cpp`。

### 9.2 自研局部规划器 `CollabLocalPlanner`

`move_base` 的局部规划器换成自研的 `sim_collab/CollabLocalPlanner`（`nav_core::BaseLocalPlanner` 插件）：沿全局路径方向行驶，按__足迹净空__调速，而不是只依赖代价地图栅格。要点：

- 车体矩形与 TCP（工具中心点）扫掠__联合校验__，搬运时按实际臂形判断能否通过；
- 车心已落在膨胀区内时，`clearance()` 返回的是哨兵值 `-1.0` 而不是距离，此时改用不含锥桶预留的几何距离，只在__不更靠近障碍__时输出逃逸步；
- 净空为负时给速度设下限，避免速度线性塌陷成蠕动（实测曾塌到 0.03 m/s，低于位姿噪声，车原地抖动直到无有效路径）；
- 对外提供 5 个 `nav_msgs/GetPlan` 服务供协同节点做恢复规划：`check_recovery`、`plan_forward_escape`、`check_forward`、`plan_parking_approach`、`plan_parking_detour`。

代码：`src/sim_collab/src/collab_local_planner.cpp`；纯逻辑部分抽成头文件 `checked_lateral_turn.h`、`parking_turn_clearance.h`，带单元测试。

### 9.3 麦克纳姆轮横移兜底

底盘是麦轮，可以__保持车头朝向纯横移__，不需要转动净空，是窄通道里最省空间的动作。`strafeWarehouseEntrance()` 在倒车之前先尝试横移：按 0.40 / 0.30 / 0.22 / 0.16 / 0.10 m 递减，左右两侧都试，每一步都做完整的车体与 TCP 扫掠检查；都失败再回退到「转头 + 倒车」。没有放宽任何碰撞余量。

实测（v66，注入死锁场景）：指令横移 0.400 m，实测 0.394 m，`vx` 与 `wz` 全程为 0，朝向变化 0.0000 rad，任务通过，落点误差 40.9 mm。

### 9.4 TCP 闭环抓取与放置

- __抓取__：判定条件是 TCP 到物块中心的三维距离不超过 0.02 m，而不是「车停到位了应该差不多」；车离物块太近时先退车再伸臂，避免把物块铲飞。
- __放置__：先把 TCP 闭环导引到库位中心正上方 0.05 m 以内，再降臂开爪。只靠车体朝向「向前放」实测偏出 __0.44 m__，改用闭环后压到 __0.062 m__；v73 随机验收的落点误差为 15.0 – 44.2 mm。
- __关节归一化__：`arm()` 把每个关节目标折算成离当前角最近的等价角。位置控制器不做角度环绕，裸发绝对角度实测让关节 3 转到 24.83 rad。
- __搬运姿态__：`carry_pose_ = {0.0, 0.20, -0.96, 0.80, 1.30}` 把 TCP 收回到车身中心上方（TCP 前伸由 0.173 m 降为 0.000 m）。原姿态下「车身 + TCP」的扫掠长度约 0.8 m，在锥桶密集区几乎必然误判碰撞。

### 9.5 目标物自身的遮挡

- 抓取对位时，目标物块自己的激光回波会被当成障碍，导致对位在起点就被否决。`clearBaseMotion()` 增加可选的 `IgnoreTarget`：只有当格子距测量中心 0.075 m 以内、当前指令正在缩短剩余距离、且确实是车体 / TCP 命中这三个条件同时成立时才忽略它。
- 放置前的展开预检原来只采样车头正前方三个距离，而机械臂展开后 TCP 会转向库位方向。改为沿「停车朝向 → 库位方位」扫 9 个角度 × 3 个距离，并把同样的检查放进 `parkAtWarehouse()` 的选站循环：弧线被堵就换下一个站位，而不是停好之后判整个任务失败。

### 9.6 静止判定：仿真钟窗口 + 墙钟预算

`waitForStoppedBase()` 的静止窗口按__仿真时间__计（0.5 s 内速度低于 1 cm/s），但预算按__墙钟__计（20 s）。踩过的坑：搬运时仿真会降到约 0.13 倍实时，0.5 s 仿真时间要花约 3.8 s 墙钟，原来 5 s 的预算在车已经停稳的情况下超时判负。`GetModelState` 报告的真实速度不超过 0.004 m/s 时，窗口可缩短到 0.25 s。

### 9.7 视觉判据

- 底盘__取货相机__（1280 × 960，俯视物块）读物块标签并定位；底盘__仓库相机__（640 × 480）读仓库标牌并用深度值解算标牌平面。
- 仓库文字先做 NFKC 归一化，再按同义词表匹配（如「电子」「电器」都算 `Electronics`），不依赖某一个固定写法。
- 机械臂腕部相机只用于 RViz 观察，__不参与__任何判定。

### 9.8 其他关键改动

| 改动 | 原因 |
| --- | --- |
| Gazebo 插件里用 `tf2_ros::TransformBroadcaster` 发 TF | `tf1` 的广播器在插件里静默不发布 |
| `map → odom` 用节点直接发布 `/tf` | `static_transform_publisher` 会建出两棵不连通的 tf 树 |
| 激光高度降到 `z=0.0874` | 原高度 0.30 m 与迷宫墙齐平，720 线只有 87 线有回波；调整后 720/720 |
| 夹爪开度只用 1.30（开）/ 0.76（关） | 0.60 会把物块挤飞 0.24 m，1.50 会让 PID 失稳 |
| 物块 SDF 软接触，质量 0.02 → 0.2 kg | 20 g 的物块被底盘一碰会弹飞 |
| 关节控制器改用 `JointTrajectoryController` | 原位置接口运动学传送关节、绕过限位，误差按 2π 环绕后越转越远 |

---

## 10. 目录结构

```
ros26/
├── tools/
│   ├── start_all.sh                   # 一键启动（默认入口）
│   └── entrance_acceptance/           # 验收工具链：单局 / 批次运行、接触审计、汇总
├── docs/images/                       # README 配图：6 张真实运行截图（说明见其中 README）
├── src/
│   ├── car3/                          # 机器人模型与场地
│   │   ├── urdf/car3.urdf             # 底盘 + 5 轴臂 + 平行夹爪 + 传感器 + Gazebo 插件
│   │   ├── world/math.world           # 比赛场地（比赛文件，勿改）
│   │   ├── models/cube, models/sign/  # 物块、标牌模型与贴图
│   │   ├── launch/                    # gazebo.launch、display.launch
│   │   ├── config/                    # 关节控制器增益、机械臂初始姿态
│   │   └── scripts/                   # spawn_cubes.py、grasp_attach.py（比赛文件）、gripper_mimic.py
│   ├── sim_collab/                    # 核心包
│   │   ├── src/sim_collab_node.cpp    # 协同主节点：任务状态机 + 机械臂 / 夹爪控制
│   │   ├── src/collab_local_planner.cpp        # move_base 局部规划器插件
│   │   ├── src/checked_lateral_turn.h          # 可单测的纯逻辑
│   │   ├── src/parking_turn_clearance.h        # 可单测的纯逻辑
│   │   ├── src/ground_truth_tf.cpp    # 备选的真值定位节点
│   │   ├── scripts/                   # voice_dispatch / voice_rules / nav_scan / odom_to_map
│   │   │                              #   pickup_vision / warehouse_ocr / fake_ready_pub
│   │   ├── scripts/asr/               # Vosk、讯飞识别后端与讯飞 TTS
│   │   ├── config/voice_rules.yaml    # 唤醒词与同义词
│   │   ├── config/warehouse_ocr_requirements.txt
│   │   ├── launch/                    # voice_debug（默认入口）、demo、nav_scene、voice
│   │   ├── maps/                      # navigation_world.*（导航地图）、scene.*（受保护地图）
│   │   ├── urdf/warehouse_camera.urdf.xacro   # 在 car3 上加装两路底盘深度相机
│   │   ├── rviz/car3_nav.rviz
│   │   ├── srv/DetectWarehouse.srv
│   │   └── test/                      # C++ 纯逻辑单元测试
│   ├── pose_drive/                    # 位姿直写底盘 Gazebo 插件
│   ├── gazebo_nav/                    # move_base 代价地图参数、AMCL 配置
│   ├── gazebo_map/                    # 建图工具与早期地图
│   └── roboticsgroup_gazebo_plugins/  # 第三方：夹爪 mimic 关节插件（BSD）
├── REPORT.md                          # 完整实验记录：各版本实测数据与问题归因
├── ROS_DEBUG_GUIDE.md                 # 调试经验：关键改动、方法论、工具坑
├── SIMULATION.md                      # 项目识别、启动方式、验收标准、红线
├── AGENTS.md                          # 虚拟机操作与环境约定
├── VOICE_DEMO.md                      # 语音演示与讯飞后端说明
└── README.md
```

说明：

- `build/`、`devel/` 已被 `.gitignore` 排除，不在仓库中。
- 开发过程中留下了一批 `*.bak*` 备份文件并已被跟踪，属于历史遗留，不影响运行。
- 部分文档和 `tools/entrance_acceptance/` 里的脚本写死了原开发机的路径（`/home/ucar/gazebo_ws`、`/home/ucar/gazebo_evidence`），它们引用的证据目录只在原开发机上存在。

---

## 11. 关键参数表

### 11.1 协同节点（`demo.launch` 中的 `sim_collab` 节点）

| 参数 | 值 | 说明 |
| --- | --- | --- |
| `robot_model` | `car3` | Gazebo 模型名 |
| `pick_standoff` | 0.46 | 取货时车与物块的停靠距离（m） |
| `max_speed` | 0.16 | 节点自行导引底盘时的最大速度（m/s） |
| `nudge_speed` | 0.02 | 微调速度（m/s） |
| `joint_limit` | 3.10 | 关节角度限幅（rad） |
| `holonomic` | `true` | 允许全向运动 |
| `use_move_base` | `true` | 导航交给 `move_base`；不可用时直接失败，不让底盘绕过代价地图 |

### 11.2 机械臂姿态与夹爪

| 名称 | 关节角（arm_joint1 … 5，rad） | 用途 |
| --- | --- | --- |
| 行驶 `travel_pose_` | `0, 0, 0, 0, 0` | 行驶时全零收拢 |
| 接近 `approach_pose_` | `0, 1.08, 0, 1.87, -0.27` | 对位时把张开的手指抬到激光上方 |
| 搬运 `carry_pose_` | `0, 0.20, -0.96, 0.80, 1.30` | TCP 收回到车身中心上方 |
| 放置接近 `placement_approach_pose_` | `0, 1.20, -0.20, -0.30, 1.30` | 泊库后展开 |
| 放置 `place_pose_` | `0, 2.22, -0.35, -0.30, 1.30` | 降臂释放 |
| 夹爪 | 开 `1.30` / 关 `0.76` | 不要使用其他值 |

### 11.3 导航（`nav_scene.launch`）

| 参数 | 值 |
| --- | --- |
| 全局规划器 | `navfn/NavfnROS`（`allow_unknown: false`） |
| 局部规划器 | `sim_collab/CollabLocalPlanner`，`max_speed: 0.52` |
| `planner_frequency` / `controller_patience` | 3.0 Hz / 5.0 s |
| 恢复行为 | 关闭（恢复由协同节点负责） |
| 局部代价地图 | 5 m × 5 m 滚动窗口，分辨率 0.025 m，膨胀半径 0.23 m |
| 全局代价地图 | 静态地图 + 障碍层，八边形足迹（半径 0.185 m），膨胀半径 0.29 m |
| 局部足迹 | `[[0.19,-0.133],[0.19,0.133],[-0.165,0.133],[-0.165,-0.133]]`（车体长 0.35 m、宽 0.238 m） |
| 障碍层输入 | `/scan_nav`，观测保留 2.0 s |
| 地图 | `maps/navigation_world.yaml`，分辨率 0.011255 m，原点 `[-2.4476, -3.4330, 0]` |

### 11.4 相机（`urdf/warehouse_camera.urdf.xacro`）

| 相机 | 分辨率 | 水平视场 | 安装（相对 `base_link`） | 用途 |
| --- | --- | --- | --- | --- |
| `/pickup_camera` | 1280 × 960 | 1.36 rad | `(0.12, 0, 0.42)`，俯仰 0.58 rad | 取货标签识别与定位 |
| `/warehouse_camera` | 640 × 480 | 1.12 rad | `(0.21, 0, 0.25)`，俯仰 0.13 rad | 仓库标牌 OCR 与定位 |

两路均为 8 Hz 深度相机，量程 0.06 – 3.5 m。

### 11.5 验收阈值

| 项 | 阈值 |
| --- | --- |
| 落点误差 | ≤ 0.25 m（物块到仓库区中心） |
| TCP 导引到位 | 距库位中心 < 0.05 m，期限 18 s 仿真时间 |
| 停滞判定 | 连续 15 s 仿真时间内位置包围盒对角线 < 0.05 m |
| 仿真速率健康线 | `sim/wall` ≥ 0.20，低于则标记 `DEGRADED`、结论无效 |

---

## 12. 实测数据与验证结果

第 12.1 – 12.3 节的数字全部来自 `REPORT.md`，未作改写；第 12.4 节是整理本仓库时重新运行得到的。

### 12.1 v73 最终随机验收（9/9）

3 轮 × 3 品类共 9 个 run，每个 run 独立启动 Gazebo、重新随机生成布局、只跑一个品类：

| run | 品类 | 结果 | 落点误差 | 仿真 / 墙钟 |
| --- | --- | --- | ---: | ---: |
| 1 | Food | 通过 | 32.7 mm | 0.45 |
| 2 | 日用品 | 通过 | 44.2 mm | 0.50 |
| 3 | 电子 | 通过 | 19.7 mm | 0.44 |
| 4 | Food | 通过 | 34.9 mm | 0.59 |
| 5 | 日用品 | 通过 | 15.0 mm | 0.52 |
| 6 | 电子 | 通过 | 17.1 mm | 0.51 |
| 7 | Food | 通过 | 37.2 mm | 0.50 |
| 8 | 日用品 | 通过 | 34.1 mm | 0.51 |
| 9 | 电子 | 通过 | 17.2 mm | 0.49 |

__9/9 通过__，全部零接触、零卡死、零横移兜底，速率 0.44 – 0.59 均处于健康区间；单 run 用时 260 – 350 s 墙钟。

### 12.2 版本演进

| 版本 | 随机布局通过率 | 主要改动 |
| --- | --- | --- |
| v66 | 2/8 | 首次实测触发横移兜底；暴露三个真实 bug |
| v68 | 8/9 | 墙钟预算、安全包络一致性、侵入后速度下限 |
| v71 | 7/9 | 主机核隔离；两个失败均为「把目标自身当成障碍」 |
| v73 | __9/9__ | 抓取对位忽略目标物回波；放置展开弧线检查并入选站 |

### 12.3 其他已记录的验证

| 验证 | 结果 |
| --- | --- |
| v63 固定与随机布局回放（8 次启动） | 严格口径 22/22 任务通过，接触 0 |
| v65 三品类连续任务（同一次 Gazebo 会话） | 三品类全部通过，落点 30.4 / 13.2 / 16.8 mm |
| v66 横移兜底（注入死锁场景） | 通过，落点 40.9 mm；实测横移 0.394 m，朝向变化 0 |
| v70 固定困难布局（`eastwall-stall`） | 修复前必卡，修复后 3/3 通过，36.9 / 25.1 / 45.4 mm |

口径说明：正式任务是__一轮一个品类__；v65 的三品类连跑属于能力上限验证，不计入正式通过率。

### 12.4 图形界面下重新运行（整理仓库时实测）

整理本仓库时，在虚拟机桌面（VMware 中的 Ubuntu 20.04，Gazebo 和 RViz 都开着）按第 7 节的步骤重新跑了三轮：每轮都用 `bash tools/start_all.sh --text` 重新启动，等出现「仿真就绪」后用 `rostopic pub` 下同一个 Food 订单，三轮全部通过。

| 轮次 | 结果 | 物块落点偏移 | 任务用时（仿真 / 墙钟） | 仿真 / 墙钟 |
| --- | --- | ---: | --- | ---: |
| 1 | `OK\|Food\|食品区` | 34 mm | 152 s / 421 s | 0.36 |
| 2 | `OK\|Food\|食品区` | 66 mm | 140 s / 374 s | 0.37 |
| 3 | `OK\|Food\|食品区` | 34 mm | 186 s / 486 s | 0.38 |

口径说明：

- __落点偏移__按 Gazebo 真值坐标计算，是物块中心到「食品加工车间」蓝框中心 (1.0, −2.98) 的距离，和第 12.1 节验收脚本给出的落点误差不是同一个量，不要直接比较。
- __任务用时__从语音入口收到 `/question` 算起，到 `/sim_collab/done` 发布为止。三轮的实时率（0.36 – 0.38）都低于第 12.1 节的 0.44 – 0.59，墙钟用时也更长：图形界面占用了 CPU，截图时还在反复调用系统截图。
- 三轮布局各自随机，样本很少，只能说明__默认启动入口在图形界面下能跑通__，不构成通过率结论。第 2 节的截图取自这三轮。

### 12.5 已知限制

- __地图偏移__：`scene.pgm` 与 `navigation_world.pgm` 的墙体位置相差约 0.225 m，全局占用差异 13.2%。两者分别用于碰撞检查和导航，是若干边界案例的共同背景；因为属于受保护地图文件，未改动。
- __极窄缝__：生成器的 `CONE_MIN_DIST=0.62` 允许出现「合法但极窄」的布局。v71 第 9 个 run 两个锥桶间距只有 0.651 m，而车体斜穿需要 0.619 m，余量 3 cm，任何姿态误差都会卡住。
- __横移兜底__只实测了「向右横移 0.400 m 一次成功」这一条分支，递减步长、向左横移、两路皆堵后的安全停止等分支在自然布局下极少触发。
- __实车未适配__：当前范围只有 Gazebo 仿真。`/question` 入口对实车和仿真通用，「实车停稳后再触发仿真」的正式模式只有设计方案（见 `BASELINE_AND_VOICE.md`、`VOICE_PLAN.md`），代码未实现，实体车未测试。

---

## 13. 常见问题（FAQ）

__启动后车停在原点不动，`/question` 没有订阅者，仿真时钟倒退__
叠了两套实例，新的连到了旧的 `rosmaster` 上。`tools/start_all.sh` 启动前会清理残留；手动启动时请先执行：

```bash
pkill -9 -f 'gzserver\|rosmaster\|sim_collab_node\|roslaunch'
```

__任务一直卡在取货阶段，日志反复出现 `no fresh synchronized pickup RGB-D frame`__
Xorg 没有运行（虚拟机停在登录界面），Gazebo 的相机插件加载不出来。在 VMware 窗口登录 Ubuntu 桌面即可恢复；`tools/start_all.sh` 会在启动前检查并拒绝启动。

__RViz 一启动就弹出「ROS Noetic goes end-of-life」对话框__
ROS Noetic 已于 2025 年 5 月停止维护，RViz 每次启动都会提示一次，关掉即可，不影响运行。不想再看到，就在启动前执行 `export DISABLE_ROS1_EOL_WARNINGS=1`。Gazebo 顶部的「This version of Gazebo reaches end-of-life in January 2025」是同类提示。

__没有麦克风__
用文字模式启动（`bash tools/start_all.sh --text`），再用第 8.2 节的 `rostopic pub` 触发。

__识别后端没启动__
检查 Vosk 模型目录 `~/voice/vosk-model` 是否存在、`vosk` 包是否已安装。识别后端不可用时文字入口 `/question` 仍然可用。

__pip 提示 `rapidocr-onnxruntime` 需要 `opencv-python>=4.5.1.48` 和 `six>=1.15.0`__
这是预期的。依赖按 `--no-deps` 安装，是为了保留 ROS Noetic 的 `cv_bridge` 所依赖的系统 OpenCV、PyYAML 和 six，不要按提示去装 `opencv-python`。

__想用讯飞在线识别或播报__
在 `~/.config/voice/xfyun.yaml` 填入 `appid`、`api_key`、`api_secret`（权限 600），再用 `asr_backend:=xfyun` 启动。凭据__只放在仓库外__，不要提交。

__机械臂绕圈、关节角跑到几十弧度__
不要绕过协同节点直接发绝对角度，`arm()` 已做最短路径归一化。

__车能穿墙__
`pose_drive` 是位姿直写底盘。看到穿墙说明某处兜底放松了碰撞检查，应当修复而不是利用。

__换了克隆路径后小车不动__
见第 7 节开头的「路径要求」。

__脚本里 `source /opt/ros/noetic/setup.bash` 报「未绑定的变量」__
`set -u` 与 ROS 的 `setup.bash` 冲突。用 bash 执行脚本，并去掉 `-u`（可用 `set -eo pipefail`）。

__仿真变得很慢__
先算一下 `task_sim_s / task_wall_s`。低于 0.20 说明主机资源被抢占（其他实例、接触观察器占满多核、图形会话缺失），这时的失败__不能__当代码回归来定位。另外，开着 Gazebo 和 RViz 时实时率本来就会低一些（虚拟机里约 0.36 – 0.38，见第 12.4 节），属于正常。

__跑通一次就算完成了吗__
不算。场地每局随机，必须多局验收，并且保留失败记录。

---

## 14. 开发与调试

动手前先读这三份文档：`AGENTS.md`（环境约定）、`SIMULATION.md`（项目识别与红线）、`ROS_DEBUG_GUIDE.md`（踩过的坑和调试方法）。

### 14.1 红线：不能修改的文件

以下文件受竞赛规则保护，验收前后会做 SHA-256 校验：

```text
src/car3/scripts/spawn_cubes.py      src/car3/world/math.world
src/car3/scripts/grasp_attach.py     src/sim_collab/maps/scene.yaml、scene.pgm
src/sim_collab/maps/navigation_world.*       src/sim_collab/scripts/voice_*.py
```

夹爪开度只用 1.30 / 0.76；不要升级 Ubuntu 22.04。需要改行为时，改配置和自己写的节点。

### 14.2 快速自检

```bash
source /opt/ros/noetic/setup.bash; source ~/gazebo_ws/devel/setup.bash

rostopic hz /scan                      # 约 15 Hz（URDF 里 update_rate 为 15），720 线大多数距离 > 1 m
rosrun tf tf_echo map base_link        # 应与 Gazebo 真值一致
rostopic echo -n1 /cmd_vel             # 任务中不应恒定
rosservice call /gazebo/get_model_state "{model_name: 'cube_0', relative_entity_name: 'world'}"
```

### 14.3 语音规则回归

改动 `config/voice_rules.yaml` 或 `voice_rules.py` 后运行，8 条参考用例应全部通过：

```bash
python3 src/sim_collab/scripts/voice_rules_test.py
```

### 14.4 调试方法

- __先量，别猜__：位姿取三源（`map→base_link` TF、`odom`、`/gazebo/get_model_state`）交叉核对，再看激光、代价地图、`cmd_vel` 和全局路径。
- __用日志时间轴代替记忆__：从 `~/.ros/log/latest/rosout.log` 里按时间抽出 `/sim_collab` 的状态消息，还原阶段序列。
- __一次只改一个变量__，先留回滚点，改完立刻做最小验证。
- 报结论必须带原始日志路径和时间戳；缺证据的项写「未验证」。

### 14.5 自动验收

`tools/entrance_acceptance/` 提供单局和批次运行：每个 run 使用独立的 ROS 端口和全新的 Gazebo 会话，自动完成接触审计、受保护文件哈希校验、落点统计和速率健康判据。

```text
tools/entrance_acceptance/run-layout.sh <标签> <ROS 端口> [random | one | recorded:<布局.json>]
tools/entrance_acceptance/run-batch.sh  <前缀> <起始端口> <轮数> [布局]
```

这些脚本写死了原开发机的工作空间和证据目录（`/home/ucar/gazebo_ws`、`/home/ucar/gazebo_evidence`），并依赖 `rg`；在别的机器上使用前需要先调整路径。各版本验收产出的证据目录同样只在原开发机上存在。

### 14.6 更多文档

| 文档 | 内容 |
| --- | --- |
| `REPORT.md` | 完整实验记录：各版本实测数据、失败现场、问题归因、验收口径 |
| `ROS_DEBUG_GUIDE.md` | 让仿真跑起来的 12 个关键改动、调试方法论、Windows ↔ 虚拟机工具坑 |
| `VOICE_DEMO.md` | 语音演示流程、讯飞后端切换与返回码 |
| `BASELINE_AND_VOICE.md` | 基线复核、失败根因、语音驱动改造方案 |
| `VOICE_PLAN.md` | 语音指令解析与正式模式的设计方案 |
| `CAMERA_AND_OBSERVATION.md` | 相机链路与观察动作的裁定 |
| `PARKING_EXIT_VERIFICATION.md` | 泊车位退出修复的验证记录 |
| `EVIDENCE_ARCHIVE_README.md` | 证据归档说明 |

---

## 15. 贡献 · 致谢 · 许可证

### 15.1 贡献

- 不修改第 14.1 节列出的受保护文件；
- 涉及导航或抓取的改动，按 `REPORT.md` 的口径在随机布局上做多局验收后再提交；
- 不提交任何密钥、token 或密码；在线语音服务的凭据只放在仓库外；
- 提交说明里写清楚改了什么、用什么证据验证。

### 15.2 致谢

- 竞赛组织方提供的场地与物块生成等比赛文件；
- [ROS Navigation](https://wiki.ros.org/navigation)（`move_base`、`navfn`、`costmap_2d`）与 Gazebo；
- [roboticsgroup_gazebo_plugins](https://github.com/roboticsgroup/roboticsgroup_gazebo_plugins)（机械爪 mimic 关节插件，BSD）；
- [Vosk](https://alphacephei.com/vosk/)（离线语音识别）与 [RapidOCR](https://github.com/RapidAI/RapidOCR)（OCR）；
- 讯飞开放平台（可选的在线识别与语音合成）。

### 15.3 许可证

仓库根目录没有统一的 `LICENSE` 文件，各功能包在 `package.xml` 中声明的许可证如下：

| 包 | 声明的许可证 |
| --- | --- |
| `sim_collab` | MIT |
| `pose_drive` | MIT |
| `car3` | BSD |
| `roboticsgroup_gazebo_plugins` | BSD-3-Clause（第三方组件，版权归原权利人，见其目录下的 `LICENSE`） |
| `gazebo_nav`、`gazebo_map` | 未声明 |

`spawn_cubes.py`、`math.world`、`grasp_attach.py` 等比赛文件权利归原提供方，本仓库按竞赛约定原样保留。

> 本仓库用于学习与竞赛备赛。在线语音服务、OCR 与语音识别模型等归各自权利人所有。
