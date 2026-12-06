# docs/images — README 配图（截图待补）

本目录用于存放仓库 `README.md` 引用的截图。

**目前没有仿真截图。** 截图必须在虚拟机桌面（Xorg）登录后运行仿真才能获得；整理本仓库时虚拟机停在登录界面，所以这里只放说明，不放示意图冒充。仓库里已有的真实素材（物块标签、仓库标牌贴图）在 `src/car3/models/` 下，`README.md` 第 2 节直接引用原路径，没有复制到本目录。

## 待补清单

| 文件名 | 内容 | 建议时机 |
| --- | --- | --- |
| `gazebo-overview.png` | Gazebo 中的厂区迷宫、随机锥桶与 car3 机器人 | `bash tools/start_all.sh` 启动就绪后 |
| `rviz-navigation.png` | RViz：导航地图、全局/局部路径、代价地图与相机图像面板 | 任务执行途中 |
| `task-sequence.png` | 一次完整任务的抓取、搬运、放置过程（可拼图或 GIF） | 一次任务完成前后各截几张 |

补齐后，把 `README.md` 第 2 节对应的「截图待补」引用块换成图片链接，例如：

```markdown
![Gazebo 仿真界面](docs/images/gazebo-overview.png)
> 图示：Gazebo 中的迷宫场地、随机锥桶与 car3 机器人
```

## 获取步骤

1. 在 VMware 窗口登录 Ubuntu 桌面。`pgrep -x Xorg` 有输出才算登录成功；停在登录界面时 Gazebo 的相机插件不会加载，任务会卡在取货阶段。
2. 启动仿真：

   ```bash
   cd ~/gazebo_ws
   bash tools/start_all.sh
   ```

3. 等终端出现「仿真就绪，语音任务入口已接通」，触发一次任务（语音或 `rostopic pub`）。
4. 用系统截图工具或 `gnome-screenshot` 截取 Gazebo、RViz 窗口，图片按上表命名放入本目录。
5. 提交图片并更新 `README.md`。
