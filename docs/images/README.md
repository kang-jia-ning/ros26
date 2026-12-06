# docs/images — README 配图

本目录存放仓库 `README.md` 引用的截图。全部是虚拟机桌面上真实运行的画面，没有示意图，也没有拼接或修改画面内容；只做了两步处理：从整屏截图里裁出窗口客户区，再等比缩小到 1600 px 宽（原始为 2770 × 1453）。

## 文件一览

| 文件 | 内容 | 取自 |
| --- | --- | --- |
| `gazebo-overview.png` | Gazebo 全景：围墙、隔墙、10 个锥桶、三个蓝色分区框和起点处的小车 | 第 1 轮，任务开始前 |
| `gazebo-grasp.png` | 机械臂伸向取货相机认出的物块 | 第 1 轮 |
| `gazebo-carry.png` | 夹爪夹住「食品物块」并举起 | 第 2 轮 |
| `gazebo-place.png` | 在目标车间前展开机械臂，把物块送进蓝框 | 第 3 轮 |
| `gazebo-done.png` | 物块停在「食品加工车间」蓝框内，机械臂收回 | 第 3 轮 |
| `rviz-navigation.png` | RViz：导航地图、路径、激光、代价地图和相机图像面板 | 第 2 轮 |

三轮是三次独立启动，每局布局随机，所以各图里的锥桶位置不同。三轮结果都是 `OK|Food|食品区`，数据见 `README.md` 第 12.4 节。

## 怎么拍的

1. 在 VMware 窗口登录 Ubuntu 桌面（`pgrep -x Xorg` 有输出）。
2. 启动并触发任务：

   ```bash
   cd ~/gazebo_ws
   bash tools/start_all.sh --text
   # 另开一个终端，等出现「仿真就绪，语音任务入口已接通」后：
   source /opt/ros/noetic/setup.bash; source ~/gazebo_ws/devel/setup.bash
   rostopic pub -1 /question std_msgs/String "data: '小车 把 食品 送到 仓库'"
   ```

3. 调整窗口。RViz 默认窗口不够大，最大化后三维视图才会展开。RViz 启动时的「ROS Noetic goes end-of-life」对话框关掉即可，或启动前 `export DISABLE_ROS1_EOL_WARNINGS=1`。
4. Gazebo 视角可以直接发消息设置用户相机，全景图用的是这个机位：

   ```bash
   gz topic -p /gazebo/default/user_camera/joy_pose \
     -m 'position: {x: 0.30 y: -6.50 z: 5.80} orientation: {x: -0.2875 y: 0.2875 z: 0.6460 w: 0.6460}'
   ```

   Gazebo 11.15 的 `gz topic` 里，`-p` 后面是话题名，消息文本放在 `-m`，消息类型按话题自动识别。
5. 截图用系统自带的 `gnome-screenshot -f 整屏.png`，再按窗口位置裁剪。不要用 `xwd`：在这台虚拟机上它抓 Gazebo / RViz 这类 OpenGL 窗口会出现成片黑块，颜色通道也会读反。
6. 桌面空闲 5 分钟会自动锁屏，需要连续截图时先保持会话活跃。
