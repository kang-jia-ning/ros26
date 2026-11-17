# 泊车位退出修复验证（2026-11-17）

最终实现已编译。布局 1 与另外两种锥桶布局分别在同一次
`voice_debug.launch` 启动中连续执行食品、日用品、电子产品三条原始语音，
共 9 次配送完成放置及安全出库；最大独立落点误差 8.46 cm。

另有一种随机布局，食品在仓库入口局部导航卡住，返回
`FAIL|Food|warehouse_ocr`，尚未放置；该局后两条指令未执行。
因此目前不能认定所有随机布局都能成功配送。

10 个任务终止记录均有 Gazebo 原生物理接触审计覆盖，未记录到车与墙或锥桶接触。
三组连续成功测试及失败测试使用相同实现；原语音音频、比赛文件、地图和语音规则
校验通过。测试进程已停止，原始证据保留。

- [完整报告](/home/ucar/gazebo_evidence/parking-resume-20261116/REPORT.md)
- [OCR 时间顺序、耗时与落点](/home/ucar/gazebo_evidence/parking-resume-20261116/acceptance.csv)
- [完整结构化结果](/home/ucar/gazebo_evidence/parking-resume-20261116/acceptance.json)
- [文件与测试证据校验](/home/ucar/gazebo_evidence/parking-resume-20261116/integrity.json)
- [轨迹图](/home/ucar/gazebo_evidence/parking-resume-20261116/routes.png)
- [本次续接改动补丁](/home/ucar/gazebo_evidence/parking-resume-20261116/resume-changes.patch)

复现实验使用 `/home/ucar/gazebo_evidence/parking-resume-20261116/run-layout.sh`，
参数为新记录名、未占用的隔离 ROS 端口及 `one`、`random` 或
`recorded:<initial-layout.json绝对路径>`。原音频经虚拟麦克风送入 Vosk，
没有注入 ready/done/announce。
