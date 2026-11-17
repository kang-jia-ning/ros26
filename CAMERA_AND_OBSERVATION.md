# 相机与停稳观察（2026-11-18）

项目运行于 ROS Noetic / Gazebo 11。没有迁移 ROS2。

## 当前裁定（2026-11-18，覆盖下文历史观察方案）

**腕部 OCR 不采用，本轮结案。** v22 的 4 次实际 RGB-D 查询，0 次确认，根因未定位；腕部 OCR 不再参与位置、标签、抓取、任务成功/失败的任何判定，也不再是验收项。协同节点仅查询底盘相机 OCR；默认 launch 不再启动腕部 OCR 节点，也不再为 OCR 展开/收回腕部观察姿态。没有新增腕部识别算法。

RViz 保留机械臂原始 RGB `/camera/rgb/image_raw`，并显示原始深度 `/depth_camera/depth/image_raw`，供人观察。底盘取货与仓库相机 OCR 是任务视觉判据。深度面板配置已加入；本轮验收使用rviz:=false，因此新增深度面板实际GUI显示效果未验证。

原始失败现场留档：`/home/ucar/gazebo_evidence/parking-resume-20261116/camera-v22-food.HYA3CX/wrist-ocr-incident.json`。原始图像与查询记录继续保留，不以整局成功替代腕部识别确认。

以下相机修正、观察动作和 v20/v22 反馈数据为历史记录；其中腕部 OCR 与观察动作已退出当前自动任务路径。

## 实际相机链路

- 底盘取货 RGB-D：`/pickup_camera`，1280×960，原取货 OCR 输入。
- 底盘仓库 RGB-D：`/warehouse_camera`，仓库文字 OCR 输入。
- 机械臂相机挂在 arm_link4。原 RGB `/camera/rgb/image_raw`；同一深度插件的 RGB-D 现在分别为 `/depth_camera/rgb/image_raw`、`/depth_camera/depth/image_raw`。
- 修复前，后一话题混发 RGB8 和 32FC1（4秒实测66帧/65帧），且光学TF前向与真实视线相反。修复后，同一插件 RGB 与深度分开；optical +Z 与传感器 +X 一致。原始腕 RGB 仍保留。
- 腕部 OCR 为独立 `wrist_pickup_vision`，读取同插件配对帧；帧必须均晚于请求、frame相同、时间差≤1ms。内参配置HFOV=1.288，640×480，计算fx≈426.224，与实测CameraInfo一致。深度点使用图像时间的TF转到map。

## 观察动作与导航边界

行驶仍收臂全零。到取货观察点停稳后，先读底盘相机；只有原有碰撞检查再增加4cm净空、底盘roll/pitch均≤.03rad时，才做腕部观察。净空不足会写status并保留行驶姿态，不缩小碰撞余量。

单关节分段（rad），逆序收回：

`[0,0,0,0,0] → [0,-.20,0,0,0] → [0,-.20,-.10,0,0] → [0,-.20,-.10,2.60,0] → [0,0,-.10,2.60,0]`

腕相机视线向前下约53°，名义中心落在前方约.404m物块高度。不能直接从全零插值到终态：离线模型显示该路径会伸出前沿约19mm。

原关节控制器在全零也持续振荡。每段结束要求新鲜JointState逐帧满足各轴误差边界 `[.04,.06,.16,.13,.02]rad` 连续.5仿真秒；目标肘关节为-.10时，该轴按本次实测使用.24，收回零位仍要求.16；这表示有界反馈，不表示关节速度为零。扩大肘关节过渡误差后，12,928个离线姿态样本被增加净空后的包络包含（含约11mm伸出原足迹的样本），动作期间每周期复查净空；丢失净空时终止轨迹并保持当前关节；连续极值、动态自碰撞和三维悬空障碍未验证，不能声称严格保证安全。

腕部实际读印刷文字；与底盘相机的位置差>.05m则拒绝这个视点。腕部未识别时保留已获得的底盘结果。展开/收回期间底盘持续停止；收回未经确认则失败并锁住后续接单导航，需检查后重启。抓取前重新读取底盘位姿。

## RViz

`voice_debug.launch` 默认 `rviz:=true`，加载 `car3_nav.rviz`。右侧四个图像面板：机械臂原始画面、取货OCR输入、底盘取货最近成功识别帧、仓库最近成功识别帧。识别结果是带时间戳的成功帧留存，未识别前显示无图像；不能当作实时视频。腕部调试结果可手动选择`/wrist_pickup_vision/recognized_image`；本轮腕部没有确认成功，不把它放成默认成功结果。地图全局路径话题已改为当前使用的 `/move_base/NavfnROS/plan`。

## 已有证据与限制

诊断目录 `/home/ucar/gazebo_evidence/camera-observation-20261118`。真实观察姿态收到32FC1中心深度.462852m，修正TF后中心点约(.40880,-.00406,.00596)m，支持地面方向正确。姿态诊断没有订单，不能计作任务通过。接触、OCR和全流程验收结论以REPORT.md为准。

v22四次分段观察动作完成，底盘位移/命令均0；腕部4次查询确认0次，近处原图可见食品标签，仍不能宣称腕部OCR已通过。两次新增整项Food订单通过，靠底盘相机保留结果；最终误差.02429/.02654m，接触0。腕部未确认原因未验证。旧Food失败发生在抓取微调的碰撞保护阶段，未能精确复现；这次相机改动不等于已经修复该问题。底盘导航失败仍需单独取证。夹爪采用用户裁定：仅约束协同节点只下发1.30/0.76；受保护grasp_attach.py附着时既有0.60不算违规。

启动完整交互栈：

```bash
cd /home/ucar/gazebo_ws
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch sim_collab voice_debug.launch asr_backend:=vosk gui:=true rviz:=true
```

就绪后说“小车，把食品送到仓库”。这是启动入口，不保证所有随机布局成功；REPORT中的未通过/未验证项仍需处理。

## 官方资料

- [MoveIt手眼标定](https://moveit.picknik.ai/main/doc/examples/hand_eye_calibration/hand_eye_calibration_tutorial.html)：区分固定相机与臂端相机，强调内参与准确坐标系。
- [ROS2 tf2教程](https://docs.ros.org/en/humble/Tutorials/Intermediate/Tf2/Introduction-To-Tf2.html)：查询随时间变化的坐标变换。
- [Nav2 Costmap2D](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/costmap_2d/)：机器人外形参与碰撞判断；本工程沿用ROS1自身检查。
- [ROS2 RViz ImageDisplay](https://docs.ros.org/en/humble/p/rviz_default_plugins/generated/classrviz__default__plugins_1_1displays_1_1ImageDisplay.html)：图像显示原理；本工程用ROS1 `rviz/Image` 插件。
