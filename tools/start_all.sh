#!/usr/bin/env bash
# ============================================================================
# 一键启动：Gazebo + 导航 + 语音（ASR/TTS）+ 协同节点
#
# 用法：
#   bash tools/start_all.sh              # 带界面，语音模式（默认）
#   bash tools/start_all.sh --no-gui     # 无 Gazebo 界面（省 CPU，跑批量时用）
#   bash tools/start_all.sh --text       # 不启用麦克风，用文字指令触发
#   bash tools/start_all.sh --help       # 显示本帮助
#
# 任务触发（脚本启动后会打印提示）：
#   语音说：「小车，把食品送到仓库」  ← 前缀「小车」是唤醒词，必须说
#   品类还支持：电子 / 电子产品、日用品 / 生活用品
#
# 前置条件：
#   1. 已在 VMware 窗口登录 Ubuntu 桌面（Xorg 必须在运行，否则相机插件加载不出来）
#   2. 已执行过 catkin_make，devel/setup.bash 存在
#   3. 语音播报走讯飞在线 TTS，需要联网；离线模型 vosk 在 ~/voice/vosk-model
# ============================================================================
set -eo pipefail

GUI=true
ASR=true
for arg in "$@"; do
  case "$arg" in
    --no-gui) GUI=false ;;
    --text)   ASR=false ;;
    -h|--help) sed -n '2,19p' "$0"; exit 0 ;;
    *) echo "未知参数: $arg（可用：--no-gui / --text / --help）" >&2; exit 1 ;;
  esac
done

# ---------------------------------------------------------------------------
# 定位工作空间：脚本位于 <ws>/tools/start_all.sh，向上一级即为工作空间根目录。
# 这样 clone 到任何路径都能用，不写死 /home/<user>/gazebo_ws。
# ---------------------------------------------------------------------------
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd -- "$SCRIPT_DIR/.." && pwd)"

if [[ ! -f "$WS_ROOT/devel/setup.bash" ]]; then
  echo "[start_all] 错误：找不到 $WS_ROOT/devel/setup.bash" >&2
  echo "           请先在工作空间根目录执行：" >&2
  echo "             source /opt/ros/noetic/setup.bash && catkin_make -j4" >&2
  exit 1
fi

# ---------------------------------------------------------------------------
# 图形会话是 Gazebo 相机插件的前提。
# VM 重启后若停在登录界面，Xorg 不会运行，相机插件加载不出来，表现为
# pickup_vision 一直报 "no fresh synchronized pickup RGB-D frame"，
# 任务会稳定卡在 nav_pick。
# ---------------------------------------------------------------------------
if ! pgrep -x Xorg >/dev/null 2>&1; then
  echo "[start_all] 错误：Xorg 未运行。" >&2
  echo "           请先在 VMware 窗口登录 Ubuntu 桌面，再运行本脚本。" >&2
  exit 1
fi
export DISPLAY="${DISPLAY:-:0}"
if [[ -f /run/user/1000/gdm/Xauthority ]]; then
  export XAUTHORITY=/run/user/1000/gdm/Xauthority
fi

source /opt/ros/noetic/setup.bash
source "$WS_ROOT/devel/setup.bash"

# ---------------------------------------------------------------------------
# 彻底清掉上一次的实例。
#
# 只 pkill roslaunch 是不够的：它的子进程（gzserver、sim_collab_node、
# voice_dispatch、rosmaster）会变成孤儿继续运行。叠了两套实例之后，
# 新实例会连到旧的 rosmaster 上，表现是车停在原点不动、/question 没有
# 订阅者、仿真时钟倒退——看起来像代码退化，实际是环境被污染。
# ---------------------------------------------------------------------------
cleanup_previous() {
  local patterns=(
    'roslaunch sim_collab'
    'gzserver'
    'sim_collab_node'
    'voice_dispatch'
    'move_base'
    'nav_scan'
    'pickup_vision'
    'warehouse_ocr'
    'grasp_attach'
    'rosmaster'
    'rosout'
  )
  local found=0
  for pat in "${patterns[@]}"; do
    if pkill -f "$pat" 2>/dev/null; then found=1; fi
  done
  if [[ "$found" == 1 ]]; then
    echo "[start_all] 清理上一次残留的仿真进程 ..."
    sleep 4
    for pat in "${patterns[@]}"; do
      pkill -9 -f "$pat" 2>/dev/null || true
    done
    sleep 3
  fi
  if pgrep -f 'gzserver|rosmaster' >/dev/null 2>&1; then
    echo "[start_all] 错误：仍有 Gazebo/ROS master 残留，请手动执行：" >&2
    echo "           pkill -9 -f 'gzserver|rosmaster|sim_collab_node|roslaunch'" >&2
    exit 1
  fi
}
cleanup_previous

echo "[start_all] 工作空间 : $WS_ROOT"
echo "[start_all] Gazebo GUI=$GUI   语音 ASR=$ASR"
echo "[start_all] 启动中，约 90 秒后就绪（标志：出现「仿真就绪，语音任务入口已接通」）"
echo "----------------------------------------------------------------"
if [[ "$ASR" == true ]]; then
  echo "[start_all] 触发方式（语音）：说「小车，把食品送到仓库」"
else
  echo "[start_all] 触发方式（文字）：另开终端执行"
  echo "  source /opt/ros/noetic/setup.bash; source $WS_ROOT/devel/setup.bash"
  echo "  rostopic pub -1 /question std_msgs/String \"data: '小车 把 食品 送到 仓库'\""
fi
echo "----------------------------------------------------------------"

exec roslaunch sim_collab voice_debug.launch \
  gui:="$GUI" rviz:="$GUI" asr_enabled:="$ASR" asr_backend:=vosk \
  mic_device:=default
