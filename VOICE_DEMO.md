# Gazebo 竞赛仿真语音演示

## 一键启动 Gazebo、RViz 和语音

在虚拟机的桌面终端执行：

```bash
source /opt/ros/noetic/setup.bash
source /home/ucar/gazebo_ws/devel/setup.bash
roslaunch sim_collab voice_debug.launch
```

等终端显示「识别后端 xfyun 已启动，可以说……」，对着接入虚拟机的麦克风说「小车，把食品送到仓库」。终端会打印识别原文。收单、确认抓取和成功完成时会自动在线播报，默认发音人为小燕。按 `Ctrl+C` 关闭这一套。

已有 Gazebo 在运行时，可在同一桌面终端用独立端口另开一套：

```bash
ROS_MASTER_URI=http://127.0.0.1:11357 GAZEBO_MASTER_URI=http://127.0.0.1:11367 ROS_HOSTNAME=127.0.0.1 roslaunch sim_collab voice_debug.launch
```

默认麦克风为 ALSA `default`，可传 `mic_device:=plughw:CARD=AudioPCI,DEV=0` 指定虚拟声卡。如果麦克风还未透传，可用 `asr_enabled:=false` 启动后通过下方文本脚本测试，在线播报仍启用。讯飞配置使用本机权限为 `600` 的 `/home/ucar/.config/voice/xfyun.yaml`。

## 启动

先载入工作空间。在三个终端分别启动仿真、导航和语音节点。等 Gazebo 生成物块后再启动导航。

```bash
source /opt/ros/noetic/setup.bash
source /home/ucar/gazebo_ws/devel/setup.bash
```

```bash
roslaunch sim_collab demo.launch voice:=true
roslaunch sim_collab nav_scene.launch
roslaunch sim_collab voice.launch asr_enabled:=false
```

第三条启用文本演示。麦克风恢复后，把第三条换成 `roslaunch sim_collab voice.launch` 即可使用默认 Vosk。可用 `mic_device:=plughw:0,0` 指定设备。`voice:=true` 会禁用仿真的 `fake_ready_pub`。默认中文 Vosk 模型目录为 `/home/ucar/voice/vosk-model`。

## 30 秒演示脚本

| 时间 | 台词或操作 | 查看与试听 |
|---|---|---|
| 0–5 秒 | 麦克风正常时说「小车，把食品送到仓库」。文本模式执行下方命令。 | `/question` 显示原文，`/sim_collab/ready` 出现一次 `Food`，播报「收到，正在前往取货」。 |
| 5–12 秒 | 第一次任务运行时再说「把食品送到仓库」，或再执行同一条文本命令。 | 播报「上一单还在执行」，`/sim_collab/ready` 无新增消息。 |
| 12–20 秒 | 切到实录的抓取片段，或在现场继续等待取货。 | 协同节点确认 `GRASPING` 后播报「已抓取，正在运送」。 |
| 20–30 秒 | 切到实录的放置和播报片段。 | `/sim_collab/done` 为 `OK\|Food\|食品区`，播放 `/sim_collab/announce` 原文。 |

30 秒是展示脚本。现场若直播任务全程，抓取和完成播报需等 Gazebo 到达对应阶段。

```bash
bash /home/ucar/gazebo_ws/src/sim_collab/scripts/voice_demo.sh "把食品送到仓库"
```

脚本按当前规则补齐唤醒词并打印实际发布文本。观察话题时可分别运行 `rostopic echo /question`、`rostopic echo /sim_collab/ready`、`rostopic echo /sim_collab/announce`。

## 切换识别后端

1. 在 `/home/ucar/.config/voice/xfyun.yaml` 填入 `appid`、`api_key`、`api_secret`，文件权限保持 `600`。默认 URL 是讯飞流式听写 v2。
2. 运行 `python3 /home/ucar/gazebo_ws/src/sim_collab/scripts/asr_selftest.py --backend xfyun`。自检以静音 PCM 请求服务端完成一次会话，打印实际服务端返回码。密钥为空时会明确提示。
3. 在第三个终端执行 `roslaunch sim_collab voice.launch asr_backend:=xfyun`。`xun` 是同一后端的别名。解析和 Gazebo 接口继续使用 `/question`。

| 返回值 | 讯飞流式听写 v2 文档含义 |
|---|---|
| JSON `0` | 请求成功 |
| HTTP `401` | 检查鉴权参数和签名 |
| HTTP `403` | 检查系统时间或 IP 白名单 |
| JSON `10005` | APPID 授权失败 |
| JSON `10139` | 参数错误 |
| JSON `10163` | 缺少必传参数或参数非法 |

[讯飞流式听写 v2 接口文档](https://www.xfyun.cn/doc/asr/voicedictation/API.html)

## 本机实测

- 麦克风以 16 kHz、16 bit、单声道录 3 秒，共 48,000 样本，RMS 为 `0`，PEAK 为 `1`。低于验收阈值 `50`，现场麦克风八条用例未验证。
- `aplay` 播放系统 WAV 和 `espeak-ng -v cmn` 中文测试均退出 `0`。实际听感未验证。
- Vosk 使用真实模型解码八条离线合成 WAV，静音无输出。Food 主用例把原样识别文本送入 ROS，Gazebo 只收到一条 `Food`，成功停止、抓取、放置并播报，最终距离食品区中心 `0.11152 m`。第 2、3、5 条的派单在隔离 ROS 中验证，第 8 条在 Food 任务执行中验证。
- 讯飞空密钥提示及协议模拟已验证，真实握手和讯飞八条用例待密钥，未验证。

[离线 WAV 识别记录](/tmp/sim-asr-wav-vant1i7w/result_final.jsonl) · [Gazebo 运行记录](/tmp/sim-voice-evidence.CBYeF8/live.jsonl) · [ready 旁证](/tmp/sim-voice-evidence.CBYeF8/ready.echo) · [隔离派单记录](/tmp/sim-voice-evidence.CBYeF8/isolated_dispatch.jsonl)
