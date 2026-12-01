#!/usr/bin/env bash
# run_demo.sh —— AGC 一键演示入口
#
# ./run_demo.sh # 默认：full 后端 + yard 地图 + 主场景 s04 + GUI
# ./run_demo.sh --docker # Docker 默认无头 EGL；--gui / accept_gui 使用本机 X11
# ./run_demo.sh --docker doctor # 容器内预检，不启动仿真
# ./run_demo.sh --headless # 无 Gazebo 客户端；默认不启动 RViz，--viz 可显式开启
# ./run_demo.sh --map sparse_map # 地图名（custom 默认 yard）
# ./run_demo.sh --scene sparse_scene # 功能验证预设（默认 custom）
# ./run_demo.sh --entities target --target-motion maneuver # 只生成目标并验证圆周运动
# --entities target|air|all # 目标、双方无人机、三实体（默认）
# --planner hybrid_astar --trajectory-tracker onboard # 地面导航算法
# --air-follower radial_standoff --air-controller lqr # 空中导航算法（仅 full）
# --safety-enforce off # 安全层只判定不执行（评估臂：诊断照发、命令透传，**不可部署**）
# ./run_demo.sh --backend lightweight # full（默认）| lightweight
# ./run_demo.sh --duration 90 # 到时触发 stop（默认跟到终态）
# ./run_demo.sh --escape # 显式启用目标逃逸
# ./run_demo.sh --gui-render-backend software # auto（默认）| software（显式强制软件渲染）
# ./run_demo.sh --allow-software-render # 允许软件渲染（仅调试，不作为硬件验收）
# ./run_demo.sh --fidelity-preset accept_gui # 保真预设；可用 --gui/--headless 显式覆盖
# ./run_demo.sh --px4-sim-model gz_agc_x500 # 换机型（默认已是带相机的 gz_agc_x500_nadir）
# ./run_demo.sh --blackbox ring # MCAP 黑盒录包：off | ring（失败自动落盘，默认）| always
# ./run_demo.sh --blackbox-window 45 # 环形缓存时长（秒，建议 30–60）
# --blackbox-grids | --safety-replay-trace | --task-replay-trace # 按需采集
# --nadir-camera-type depth|rgbd --nadir-resolution 1152|768|512 --nadir-update-rate-hz 6
# --enable-shadows auto|true|false --enable-nadir-seg --sim-rtf auto|2.0
# ./run_demo.sh --dry-run # 只落参数与证据，不启进程
# ./run_demo.sh --ready-timeout 240 # 就绪门超时（s）；另有 --start-timeout / --follow-timeout
# ./run_demo.sh --spawn-verify-timeout 180 # 世界实体就绪上界（s）；dense_map 需调大
# ./run_demo.sh --reset-max-attempts 240 --reset-timeout 240 # 复位就绪门（取先到者）
# ./run_demo.sh stop|status|doctor|test|fast|compare # 见各子命令
# ./run_demo.sh test --fast [--base REF] # 只读差异冒烟
# ./run_demo.sh fast [--base REF] # 增量构建、C++ 单测及差异冒烟
#
# 薄封装：不复制 launch 编排，参数透传 main.launch.py（ADR-0020）。
# 不新增命令者：不写 /agc/ground/cmd_vel、不写模型位姿（ADR-0020）。
# 进程回收只按记录的 PID/PGID，禁止 pkill -f；stop 不删证据目录。

set -o pipefail

# 原始命令行（写进证据，便于复现；在任何 shift 之前捕获）
ORIG_ARGV="$0 $*"
ORIG_ARGS=("$@")

# 项目根按脚本位置自定位，保证 clone 到任意路径都操作当前仓库。
ROOT="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
DEMO_PY="${ROOT}/scripts/demo"
ROS_SETUP="/opt/ros/jazzy/setup.bash"
WS_SETUP="${ROOT}/install/setup.bash"

# ---------------------------- 人话错误 ----------------------------
fail() { # fail <标题> <第1行> [第2行…]
  local title="$1"; shift
  echo "" >&2
  echo "======================================================================" >&2
  echo "[run_demo] 错误：${title}" >&2
  echo "----------------------------------------------------------------------" >&2
  local line
  for line in "$@"; do echo "  ${line}" >&2; done
  echo "======================================================================" >&2
}

usage() {
  # 打印文件头注释块：第 2 行起，到**第二个空 `#` 行**之前（第一个空行紧跟标题，是分隔）。
  # **不写死行号**——原先写死 `2,14p`，新增参数后帮助就静默漏项（实测 --scene 因此不可见）。
  awk 'NR<2{next}
       /^#$/ { blanks++; if (blanks >= 2) exit; next }
       { sub(/^# ?/, ""); print }' "$0"
}

# ---------------------------- 解析参数 ----------------------------
MODE="start"
HEADLESS=""
DOCKER_MODE=0
FIDELITY_PRESET=""
WORLD_MAP=""
SCENE=""
DURATION=""
BACKEND=""
GUI_RENDER_BACKEND=""
ENTITIES=""
TARGET_MOTION=""
PLANNER=""
TRAJECTORY_TRACKER=""
AIR_FOLLOWER=""
AIR_CONTROLLER=""
SAFETY_ENFORCE=""
EXTRA=()
ARGS_REST=()

while [ $# -gt 0 ]; do
  case "$1" in
    test)
      [ "$DOCKER_MODE" = 0 ] || { fail "--docker 不支持 test"; exit 2; }
      shift
      exec python3 "${ROOT}/scripts/run/run_smoke.py" "$@" ;;
    fast)
      [ "$DOCKER_MODE" = 0 ] || { fail "--docker 不支持 fast"; exit 2; }
      shift
      exec python3 "${ROOT}/scripts/run/run_affected.py" "$@" ;;
    stop|doctor|status|compare)
      MODE="$1"; shift
      while [ $# -gt 0 ]; do ARGS_REST+=("$1"); shift; done
      break ;;
    -h|--help) usage; exit 0 ;;
    --docker) DOCKER_MODE=1; shift ;;
    --headless) HEADLESS=1; shift ;;
    --gui) HEADLESS=0; shift ;;
    --viz) EXTRA+=("viz:true"); shift ;;
    --no-viz) EXTRA+=("viz:false"); shift ;;
    --allow-software-render) export AGC_ALLOW_SOFTWARE_RENDER=1; shift ;;
    --blackbox-grids) EXTRA+=("blackbox-grids:true"); shift ;;
    --task-replay-trace) EXTRA+=("task-replay-trace:true"); shift ;;
    --safety-replay-trace) EXTRA+=("safety-replay-trace:true"); shift ;;
    --fidelity-preset|--step-mode|--car-enable-lidar|--nadir-camera-type|--nadir-resolution|--nadir-update-rate-hz|--enable-shadows|--sim-rtf|--px4-graph-stable-hold-s|--air-odom-window-s)
      if [ $# -lt 2 ] || [[ "$2" == -* ]] || [ -z "$2" ]; then
        fail "$1 需要一个值"; exit 2
      fi
      if [ "$1" = --fidelity-preset ]; then FIDELITY_PRESET="$2"; fi
      KEY="${1#--}"
      EXTRA+=("${KEY//-/_}:=$2"); shift 2 ;;
    --enable-nadir-seg) EXTRA+=("enable_nadir_seg:=true"); shift ;;
    --disable-nadir-seg) EXTRA+=("enable_nadir_seg:=false"); shift ;;
    --map) WORLD_MAP="${2:-}"; [ -z "$WORLD_MAP" ] && { fail "--map 需要一个值" "可用：见 agc_sim/agc_sim/world_map.py 的 MAP_GEOMETRY_FILES"; exit 2; }; shift 2 ;;
    --scene) SCENE="${2:-}"; shift 2 ;;
    --duration) DURATION="${2:-}"; shift 2 ;;
    --backend)
      if [ $# -lt 2 ] || [[ "$2" == -* ]] || [ -z "$2" ]; then
        fail "--backend 需要一个值"; exit 2
      fi
      BACKEND="$2"; shift 2 ;;
    --entities|--target-motion|--planner|--trajectory-tracker|--air-follower|--air-controller|--safety-enforce)
      if [ $# -lt 2 ] || [[ "$2" == -* ]] || [ -z "$2" ]; then
        fail "$1 需要一个值"; exit 2
      fi
      case "$1" in
        --entities) ENTITIES="$2" ;;
        --target-motion) TARGET_MOTION="$2" ;;
        --planner) PLANNER="$2" ;;
        --trajectory-tracker) TRAJECTORY_TRACKER="$2" ;;
        --air-follower) AIR_FOLLOWER="$2" ;;
        --air-controller) AIR_CONTROLLER="$2" ;;
        --safety-enforce)
          case "$2" in
            on|true) SAFETY_ENFORCE="on" ;;
            # 关闭执行层 = 只判定不执行（评估臂）。诊断照发，命令透传，**不可部署**。
            off|false) SAFETY_ENFORCE="off" ;;
            *) fail "--safety-enforce 只接受 on | off" \
                     "实际：$2" ; exit 2 ;;
          esac ;;
      esac
      shift 2 ;;
    --gui-render-backend)
      GUI_RENDER_BACKEND="${2:-}"
      case "$GUI_RENDER_BACKEND" in
        auto|software) ;;
        *) fail "--gui-render-backend 只接受 auto | software"; exit 2 ;;
      esac
      shift 2 ;;
    # 透传既有 launch 参数 `px4_sim_model`（机型/资产选择，非路线分支）。
    # 不新增 launch 参数、不改编排：经 EXTRA → main.py opts['extra'] → launch_argv 的
    # argv.extend(extra) 原样成为 ros2 launch 实参。仅放行已知机型，拒绝乱传。
    --px4-sim-model)
      PX4_MODEL="${2:-}"
      case "$PX4_MODEL" in
        gz_agc_x500|gz_x500|gz_x500_mono_cam|gz_agc_x500_nadir) ;;
        *) fail "--px4-sim-model 只接受已知机型" \
             "可用：gz_agc_x500_nadir（默认，带相机）| gz_agc_x500（旧默认，无相机）| gz_x500 | gz_x500_mono_cam" \
             "实际：${PX4_MODEL:-<空>}"; exit 2 ;;
      esac
      EXTRA+=("px4_sim_model:=${PX4_MODEL}"); shift 2 ;;
    # P0-1 干净 LiDAR 消融开关：仅关闭车载 GPU LiDAR 插件，保持整套地面栈运行。
    --no-car-lidar) EXTRA+=("car_enable_lidar:=false"); shift ;;
    # ADR-0022 P1 研究臂（仅研究复跑需要）；空 = 不覆盖主链行为。
    --research-arm) EXTRA+=("research_arm:=$2"); shift 2 ;;
     --escape) EXTRA+=("escape"); shift ;;
     --dry-run) EXTRA+=("dry-run"); shift ;;
    --follow-timeout) EXTRA+=("follow-timeout:$2"); shift 2 ;;
    --ready-timeout) EXTRA+=("ready-timeout:$2"); shift 2 ;;
    # 世界 spawn 门限（**上界，不是延时**）。密障碍地图（dense_map，620 个障碍）
    # 实测 create 会连续超时约 50 s 才恢复应答，agc_car 需 +68 s —— 默认 60 s 不够。
    # 这是数值参数，不是路线分支。
    --spawn-verify-timeout) EXTRA+=("spawn-verify-timeout:$2"); shift 2 ;;
    # 场景复位就绪门（**两个上界取先到者**）。dense_map 实测实体上线需 90 s+，
    # 默认 60 次 × 1 s = 60 s 必然失败。数值参数，不是路线分支。
    --reset-max-attempts) EXTRA+=("reset-max-attempts:$2"); shift 2 ;;
    --reset-timeout) EXTRA+=("reset-timeout:$2"); shift 2 ;;
    --start-timeout) EXTRA+=("start-timeout:$2"); shift 2 ;;
    --blackbox)
      BB_MODE="${2:-}"
      case "$BB_MODE" in
        off|ring|always) ;;
        *) fail "--blackbox 只接受 off | ring | always" "实际：${BB_MODE:-<空>}"; exit 2 ;;
      esac
      EXTRA+=("blackbox:${BB_MODE}"); shift 2 ;;
    --blackbox-window) EXTRA+=("blackbox-window:$2"); shift 2 ;;
    --inject-missing-env) EXTRA+=("inject-missing-env"); shift ;;
    *) fail "不认识的参数：$1" "见 ./run_demo.sh --help"; exit 2 ;;
  esac
done

# Route containers before sourcing ROS or the host build tree.
if [ "$MODE" = doctor ]; then
  _doctor_args=()
  for arg in "${ARGS_REST[@]}"; do
    if [ "$arg" = --docker ]; then DOCKER_MODE=1; else _doctor_args+=("$arg"); fi
  done
  ARGS_REST=("${_doctor_args[@]}")
elif [ "$MODE" != start ]; then
  for arg in "${ARGS_REST[@]}"; do
    if [ "$arg" = --docker ]; then DOCKER_MODE=1; fi
  done
fi
if [ "$DOCKER_MODE" = 1 ]; then
  if [ "${AGC_IN_CONTAINER:-0}" = 1 ]; then fail "已在 AGC 容器内"; exit 2; fi
  _docker_args=()
  case "$MODE" in
    start)
      for arg in "${ORIG_ARGS[@]}"; do
        if [ "$arg" != --docker ]; then _docker_args+=("$arg"); fi
      done ;;
    doctor)
      for ((i=0; i<${#ARGS_REST[@]}; i++)); do
        case "${ARGS_REST[i]}" in
          --headless) HEADLESS=1 ;;
          --gui) HEADLESS=0 ;;
          --allow-software-render) export AGC_ALLOW_SOFTWARE_RENDER=1 ;;
          --gui-render-backend|--gui-render-backend=*)
            if [[ "${ARGS_REST[i]}" == *=* ]]; then
              GUI_RENDER_BACKEND="${ARGS_REST[i]#*=}"
            else
              i=$((i+1))
              GUI_RENDER_BACKEND="${ARGS_REST[i]:-}"
            fi
            case "$GUI_RENDER_BACKEND" in
              auto|software) ;;
              *) fail "--gui-render-backend 只接受 auto | software"; exit 2 ;;
            esac ;;
          *) _docker_args+=("${ARGS_REST[i]}") ;;
        esac
      done
      if [ -n "$GUI_RENDER_BACKEND" ]; then
        _docker_args+=(--gui-render-backend "$GUI_RENDER_BACKEND")
      fi ;;
    *) fail "--docker 只支持演示和 doctor"; exit 2 ;;
  esac
  _docker_flags=()
  if [[ " ${EXTRA[*]-} " == *" dry-run "* ]]; then _docker_flags+=(--dry-run); fi
  exec python3 "${ROOT}/docker/container_runtime.py" --mode "$MODE" --headless "$HEADLESS" \
    --preset "$FIDELITY_PRESET" --backend "${GUI_RENDER_BACKEND:-auto}" "${_docker_flags[@]}" -- "${_docker_args[@]}"
fi

# ---------------------------- 环境 ----------------------------
# 自动 source（这是**脚本自身的职责**；"少 source 的故障提示"另用隔离 env 测试，见 doctor 的 inject 项）
source_ros() {
  if [ ! -f "$ROS_SETUP" ]; then
    fail "ROS 2 Jazzy 未安装" "缺少 ${ROS_SETUP}" "先装 ROS 2 Jazzy：https://docs.ros.org/en/jazzy/"
    exit 1
  fi
  # shellcheck disable=SC1090
  . "$ROS_SETUP" >/dev/null 2>&1
}
source_ws() {
  if [ ! -f "$WS_SETUP" ]; then
    fail "工作区未构建" "缺少 ${WS_SETUP}" "先构建：cd ${ROOT} && colcon build --symlink-install"
    exit 1
  fi
  # shellcheck disable=SC1090
  . "$WS_SETUP" >/dev/null 2>&1
}

source_ros
source_ws

# Enclose preflight, supervisor, launch and sidecars together; retain the host PID/PGID.
if [ "$MODE" = start ] && [ "${AGC_DEMO_ENVELOPE_ENTERED:-}" != 1 ] && [[ " ${EXTRA[*]-} " != *" dry-run "* ]]; then
  _envelope_flags=()
  _headless="$HEADLESS"
  _backend="$BACKEND"
  case "$FIDELITY_PRESET" in
    eval_headless|train_headless) _headless="${_headless:-1}" ;;
    minimal_ground) _headless="${_headless:-1}"; _backend="${_backend:-lightweight}" ;;
  esac
  if [ "${AGC_IN_CONTAINER:-0}" != 1 ] && [ "${_backend:-full}" = full ] &&
     [ -z "${AGC_WORKER_ID:-}" ] && [ "$FIDELITY_PRESET" != eval_headless ]; then
    _envelope_flags+=(--host-discovery)
    if [ "$_headless" = 1 ]; then _envelope_flags+=(--isolate); fi
  fi
  if [ "${#_envelope_flags[@]}" != 0 ] || [ -n "${AGC_RUN_MEMORY_MAX:-}${AGC_RUN_CPU_QUOTA:-}" ]; then
    export AGC_DEMO_ENVELOPE_ENTERED=1
    exec python3 "${ROOT}/scripts/tools/runtime_envelope.py" "${_envelope_flags[@]}" -- \
      bash "${ROOT}/run_demo.sh" "${ORIG_ARGS[@]}"
  fi
fi

# DDS 发现范围 / 传输由 scripts/demo/dds_transport.py 按 lo 能力探测（ADR-0020）；
# 不写死 LOCALHOST。需要钉死时：AGC_DDS_TRANSPORT_POLICY=localhost-udp|subnet-shm|subnet-udp|discovery-server
# 取环境走该模块的**命令行入口**，不在 shell 里内嵌 Python 源码（内嵌写法无法被测试直接调用，
# 且嵌套引号极易在批量改名中被打坏）。
_dds_env="$(python3 "${DEMO_PY}/dds_transport.py")" || exit 2
echo "[run_demo] ${_dds_env%%$'\n'*}"
unset ROS_AUTOMATIC_DISCOVERY_RANGE FASTDDS_BUILTIN_TRANSPORTS FASTRTPS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
while IFS= read -r _line; do
  case "$_line" in *=*) export "${_line?}";; esac
done <<< "${_dds_env#*$'\n'}"
if [ -z "${ROS_DOMAIN_ID:-}" ]; then export ROS_DOMAIN_ID=0; fi
export GZ_SIM_SYSTEM_PLUGIN_PATH="${ROOT}/install/agc_sim/lib${GZ_SIM_SYSTEM_PLUGIN_PATH:+:${GZ_SIM_SYSTEM_PLUGIN_PATH}}"

# 故障注入：模拟"少 source"（仅用于证明提示链路，**不影响**正常路径）
if [[ " ${EXTRA[*]-} " == *" inject-missing-env "* ]]; then
  EXTRA=("${EXTRA[@]/inject-missing-env}")
  unset AMENT_PREFIX_PATH
  export AMENT_PREFIX_PATH=""
  export COLCON_PREFIX_PATH=""
fi

export PYTHONPATH="${DEMO_PY}:${PYTHONPATH:-}"

# ---------------------------- 子命令 ----------------------------
case "$MODE" in
  doctor)
    exec python3 "${DEMO_PY}/main.py" doctor "${ARGS_REST[@]}"
    ;;
  stop)
    exec python3 "${DEMO_PY}/main.py" stop
    ;;
  status)
    exec python3 "${DEMO_PY}/main.py" status
    ;;
  compare)
    exec python3 "${DEMO_PY}/main.py" compare "${ARGS_REST[@]}"
    ;;
esac

# 预检与 start 共用显式参数，避免预设展开后检查了不同的运行形态。
EXTRA_ARGS=()
for e in "${EXTRA[@]-}"; do [ -n "$e" ] && EXTRA_ARGS+=("$e"); done
python3 "${DEMO_PY}/main.py" preflight --headless "$HEADLESS" --backend "$BACKEND" \
  --entities "$ENTITIES" --gui-render-backend "$GUI_RENDER_BACKEND" "${EXTRA_ARGS[@]}" || exit $?

export AGC_DEMO_OWNER="$ROOT"
exec python3 "${DEMO_PY}/main.py" start \
  --headless "$HEADLESS" \
  --map "${WORLD_MAP}" \
  --scene "${SCENE}" \
  --duration "${DURATION}" \
  --backend "${BACKEND}" \
  --entities "${ENTITIES}" \
  --target-motion "${TARGET_MOTION}" \
  --planner "${PLANNER}" \
  --trajectory-tracker "${TRAJECTORY_TRACKER}" \
  --air-follower "${AIR_FOLLOWER}" \
  --air-controller "${AIR_CONTROLLER}" \
  --safety-enforce "${SAFETY_ENFORCE}" \
  --gui-render-backend "${GUI_RENDER_BACKEND}" \
  --argv "${ORIG_ARGV}" \
  ${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"}
