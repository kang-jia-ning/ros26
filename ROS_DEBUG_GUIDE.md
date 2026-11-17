# ROS 仿真调试经验包（给 Codex / 后续接手的人）

> 这份文档只写「踩过的坑 + 有效的招式」，不讲 ROS 教程。
> 对应工程：`~/gazebo_ws`（car3 麦轮底盘 + 5 轴臂 + 平行夹爪，Gazebo 11 + Noetic）
> 每一条都标注了「症状 → 原因 → 处置」，可直接照做。

---

## 第一部分：让这套仿真真正跑起来的 12 个关键改动

### 1. 底盘用「位姿直写」而不是物理驱动

- **症状**：麦轮差速插件控制的车在 Gazebo 里打滑、被机械臂反作用力推着漂、到点精度只有几厘米抖。
- **原因**：ODE 求解器在轻质底盘 + 运动臂的系统里不稳定。
- **处置**：自己写 `pose_drive` 插件，每帧 `SetWorldPose`。
  - 关键 1：插件内部**必须保存 `cmd_pose_` 状态**，不能每帧从世界位姿读回来算增量（否则机械臂一动车就被带跑）。
  - 关键 2：给「传送跳变」做检测（位移 >0.30 m 或转角 >0.60 rad 视为外部 teleport），才采纳外部位姿。
  - **副作用**：位姿直写 = **能穿墙**。任何"绕不过去就穿过去"的兜底都是错的，必须如实 `FAIL`。

### 2. `odom.twist` 必须用位姿差分，不能回显 cmd_vel

- **症状**：`move_base` 的局部规划器一直发同一个速度（实测 `-0.0010526` 恒定），车不动。
- **原因**：插件里 `odom.twist` 直接抄了 `cmd_vel`，速度反馈和实际运动脱节，规划器自激。
- **处置**：`twist = (pose_now - pose_prev) / dt`。改完 DWA 仍异常（另见第 10 条），但这是必要条件。

### 3. Gazebo 插件里 TF 要用 `tf2_ros::TransformBroadcaster`

- **症状**：`tf1` 的 `TransformBroadcaster` 在 Gazebo 插件里静默不发布（无报错、`rostopic hz /tf` 为 0）。
- **处置**：一律换 `tf2_ros`。

### 4. `map→odom` 用**动态发布节点**，不要 `static_transform_publisher`

- **症状**：`static_transform_publisher` 会建出两棵不连通的 tf 树，`move_base` 报 "Timed out waiting for transform"。
- **处置**：写一个节点，直接 `rospy.Publisher('/tf', TFMessage)` 发 `map→odom`（`TransformBroadcaster` 在某次 roslaunch 场景下也没发出来，直发 `/tf` 最稳）。
- **本工程特例**：`pose_drive` 是位姿直写，`odom` 就是真值（实测 map 与 Gazebo 真值差 **0.0000**），所以 `map→odom` 用**恒等变换**。

### 5. 机械臂关节必须做「最短路径归一化」

- **症状**：关节 3 跑到 **24.83 rad**（转了 4 圈），TCP 落到物块另一侧；`arm()` 发绝对角度就绕圈。
- **原因**：`PositionJointController` 不会 wrap 角度，控制器会走完整个多圈。
- **处置**：在 `arm()` 里，对每个关节把目标角折到「离当前角最近」的等价角：
  `target = current + wrap(target - current)`。joint1 单独用最短路径（实测日志：`6297.29° → 6450.01°`）。
- **附带**：夹爪关节会出现 `-21.9 rad` 的"缠绕"状态，启动时要先安全回绕（`unwinding safely`）再干活。

### 6. 夹爪开度只有两个安全值

| 值 | 结果 |
|---|---|
| 1.30 | 张开（安全） |
| **0.76** | 闭合（手册值，夹住 4 cm 物块刚好） |
| 0.60 | **把物块挤飞 0.24 m**，`ready` 从 True 变 False |
| 1.50 | PID 失稳，夹爪飞转 |

**且闭合命令必须发固定值 0.76，不能发「当前位置反馈」**——反馈值是浮动的，一抖就夹空。

### 7. 抓取用「TCP 坐标闭环」，不要用车体朝向

- 判定 `ready = TCP 到物块中心的三维距离 ≤ 0.02 m`（用 `grasp_attach.py` 的既有接口，不自己另起炉灶）。
- j1 用「物块方位角 1:1 校准表」：`j1 ≈ -29.99°` 当物块方位角是 `-29.99°`。
- 放置也一样：**先把 TCP 移到库位中心（err < 0.05 m）再降臂开爪**，不要靠"车停到位了应该差不多"。实测这条把落点误差从 0.44 m 压到 **0.062 m**。

### 8. 伸臂前必须先退车（backup-before-extend）

- **症状**：物块被踢飞 0.35 m，有一次直接飞了 87 m 出界。
- **原因**：车离物块太近时伸臂，夹爪从物块上方扫过去把它铲飞；底盘又硬锚定，冲击全给物块。
- **处置**：`cube 距离 < 0.435 m` 时，先把车退到 `0.42 m` 再伸臂。

### 9. 物块 SDF 要「软接触」

```xml
<surface><contact><ode>
  <kp>1e4</kp><kd>1e3</kd><max_vel>0.05</max_vel><min_depth>0.002</min_depth>
</ode></contact></surface>
```
质量从 0.02 kg 提到 0.2 kg。**否则**：20 g 的物块被 28 kg 车一碰就弹飞。

### 10. DWA 恒定零速 → 换 TrajectoryPlannerROS

- **症状**：`local_plan` 永远 1 个点，`cmd_vel` 恒为 `-0.0010526`。我逐个实验排除了 **14 个假设**（costmap 配置、footprint、goal tolerance、路径、TF、时间戳、odom、分辨率、可视化…）都没解。
- **处置**：`base_local_planner/TrajectoryPlannerROS` + `dwa: false` + `meter_scoring: true`。当次设定下 0.03 m 精度到点。
- **教训**：**当一个组件被排除 10 次以上仍有问题，换实现比继续挖更快。**

### 11. 激光高度必须低于墙高

- **症状**：激光在 `z=0.3000`，720 线只有 **87 线**有回波。
- **原因**：迷宫墙高正好 0.30 m，射线从墙顶掠过。
- **处置**：`laser_joint` 回到 `z=0.0874`（前移到 x=0.14621），命中率 **720/720**，这一步是导航能跑起来的分水岭。

### 12. 机械臂姿态与底盘的关系

- 搬运姿态不能用 `arm_init_pose.yaml` 里的初始化姿态——**会和底盘干涉**。
- 用 `TRAVEL_POSE = [0,0,0,0,0]`（全零收拢）行走，`APPROACH_POSE = [0, 2.30, -0.30, -0.30, 1.30]`（TCP 在车体前 0.41 m、高 0.034 m）抓取。

---

## 第二部分：调试方法论（这部分比上面更值钱）

### A. 永远先「量」，别猜

本次排查的完整动作，可以直接照抄：

```text
1. 拿位姿：tf map→base_link、tf odom→base_link、Gazebo get_model_state   ← 三源交叉
2. 拿感知：/scan 逐线打印（每 6° 一个数），看"碗形"还是"墙形"
3. 拿代价图：把 local_costmap 打成 ASCII（5 cm 一格，±0.9 m），一眼看死不死
4. 拿控制：/cmd_vel 采样 6 s，算净位移 → 得到真实速度
5. 拿路径：/move_base/TrajectoryPlannerROS/global_plan 的 first/last/长度
6. 拿日志：rosout 按时间抽 /sim_collab 的消息，还原阶段序列
```

**"三源交叉"是判断定位对不对的最快方法**：`odom`、`tf map→base_link`、`Gazebo 真值` 三者一致 → 定位没问题，问题在几何/规划；不一致 → 先修定位。

### B. PGM 地图第 0 行是 **最大 y**

我差点被这条坑死：把激光点投到地图上算命中率，忘了翻转行序，得到"720 点全部落在自由格"的荒谬结论，白追半小时。

```python
j = h - 1 - int((y - origin_y) / resolution)   # 正确
j =     int((y - origin_y) / resolution)       # 上下镜像，错
```
同理 `imshow(..., origin='lower')` 也会镜像。**写任何地图采样代码，先画一张对得上的图再算。**（第 0 行 y 最大是 ROS `map_saver` 的约定。）

### C. 状态里有「不可能的解释」时，先怀疑自己的采样代码

上面 B 就是例子。判据：结论如果和"车明显在动"矛盾，先查工具，不要急着建理论。

### D. 用日志时间轴代替记忆

```bash
# 抽 sim_collab 的所有状态消息，按时间排
python3 - <<'PY'
p='/home/ucar/.ros/log/latest/rosout.log'
for line in open(p, errors='ignore'):
    if '/sim_collab ' not in line: continue
    i=line.rfind('] ')
    print(line.split()[0], line[i+2:].strip()[:120])
PY
```
本次就是靠这条**证明"跑通那次"确实存在**（`2062.891 cube dropped 0.0624092 m`），而不是凭印象说"跑通过"。

### E. 把「参数里的错误认知」当 bug 线索

`min_vel_x: 0.02  # 必须 > 0，否则不前进` —— 这句注释就是根因。**中文注释里凡是"必须/不能/否则"的断言，都应该被复核一遍。** TrajectoryPlannerROS 完全支持负 `min_vel_x`。

### F. 一次只改一个变量，并且留回滚点

- 改 URDF/SDF 一律先 `cp x x.bak_$(date +%H%M)`；本工程 `car3.urdf` 已积累十几个 `.bak_*`。
- 每次改完立刻跑最小验证（`rostopic hz /scan`、`rosrun tf tf_echo map base_link`），别攒着一起测。

### G. 接口冻结法

把"外部世界"和"业务逻辑"之间的边界钉死：
`/sim_collab/ready` (String 物品名) 进，`/sim_collab/{status,done,announce}` 出。
这样换语音、换实车、换地图都不用动 `sim_collab_node.cpp`。本次语音改造方案能"只加 1 个节点"，靠的就是这个边界。

### H. 比赛文件红线用「文件名清单」管，不靠自觉

不改：`spawn_cubes.py`、`math.world`、`grasp_attach.py`、地图 `scene.yaml` 的 `resolution/origin`。
需要改行为时，改**配置**和**自己写的节点**，不去碰这几个。

---

## 第三部分：环境与工具的坑（Windows ↔ VM）

| 症状 | 原因 | 处置 |
|---|---|---|
| PowerShell 报"已指定 command 参数" / 变量 `${...}` 无效 | PowerShell 里 `\` **不是**转义符，`"` 会提前结束字符串；`$c:` 被当成驱动器 | 脚本走 base64：`$b64=[Convert]::ToBase64String(...)`，远端 `echo $b64 \| base64 -d \| bash` |
| ssh 后命令里带 `$(...)` 被本地展开 | 双引号 | 改单引号字符串，或整体 base64 |
| `diff` 整文件不同 | 参考包是 CRLF，VM 是 LF | `diff -w` |
| 子进程 `ETXTBSY` | 二进制正在被运行中的进程占用，**不是磁盘问题** | 关掉占用进程再装，或 `rm` 后重装 |
| Cartographer 编译失败：`abseil` 要 GCC≥10 | abseil master | `apt install g++-10`，`-DCMAKE_CXX_STANDARD=17` |
| Cartographer 运行即崩「potential deadlock」 | abseil **Debug** 的 deadlock 检测误报 | abseil 用 **Release**（`NDEBUG`）重编 |
| `GMOCK_LIBRARY NOTFOUND` | 缺包 | `apt install libgmock-dev` |
| Noetic 装不到 `ros-noetic-cartographer` | 官方不发 | 源码编译到 `/usr/local`，勿动 |
| `/tmp` 重启清空 | VM 重启 | 持久化目录 `~/codex-install/` |

---

## 第四部分：给 Codex 的工作约定（照这个顺序做，效率差 3 倍）

```text
1. 先读 ~/gazebo_ws/{SIMULATION.md, AGENTS.md, BASELINE_AND_VOICE.md}
2. 判断自己在哪：hostname=ucar → 就在 VM 上，不要 ssh 自己
3. 查在途任务再动手：/sim_collab/status、/done 最后一条、rosout 最近记录
   —— 有在途任务只观察，不重发、不重启
4. 动手前先取证：位姿 / 激光 / 代价图 / cmd_vel / 路径，三源交叉
5. 一次只改一个变量，先备份，立刻做最小验证
6. 不伪造结果：不用 rostopic pub 补发、不改比赛文件、缺证据写「未验证」
7. 报结论必须带原文日志路径与时间戳
```

**最容易犯的三个错（我这次都犯了）：**

1. 看到"失败"就重启重跑 —— 其实失败现场就是最好的证据，先把尸体解剖完再动。
2. 单次通过就宣布"跑通" —— 场地是随机的（`spawn_cubes.py` 三块区域 + 模型名打乱），必须多局验收。
3. 用推测代替测量 —— "地图应该是准的 / 定位应该没问题"，都要用数字验证一遍。

---

## 第五部分：快速自检清单（每次改完跑一遍）

```bash
source /opt/ros/noetic/setup.bash; source ~/gazebo_ws/devel/setup.bash

rostopic hz /scan                      # 应 ~10 Hz，且 720 线大多数 >1 m
rosrun tf tf_echo map base_link        # 应与 Gazebo get_model_state 一致
rostopic echo -n1 /move_base/TrajectoryPlannerROS/local_plan | grep -c pose_id   # 应 >10 个点
rostopic echo -n1 /cmd_vel             # 不应恒定
rosservice call /gazebo/get_model_state "{model_name: 'cube_0', relative_entity_name: 'world'}"
```
