#!/usr/bin/env bash
# lock_px4_failsafe_params —— ADR-0010 运行时 PX4 failsafe 参数锁定。
#
# 用途：把 `COM_OF_LOSS_T` / `COM_OBL_RC_ACT` / `NAV_DLL_ACT` 的**确定性值**注入 SITL 启动
# 参数文件，使**每次 SITL 启动**的 failsafe 行为确定化（不以源码默认代填运行值）。
# 配置文件：src/agc_task/config/px4_failsafe_lock.yaml（**配置文件**，非 ROS 节点参数）。
# 仅写 launch 提供的私有 etc。命令失败会阻止 PX4 就绪门继续。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
YAML="${AGC_PX4_LOCK_YAML:-${ROOT}/src/agc_task/config/px4_failsafe_lock.yaml}"
ETC_DIR="$(realpath -e "${AGC_PX4_ETC_DIR:?必须提供 PX4 私有 etc}")"
PARAMS_DIR="$(realpath -e "${ETC_DIR}/init.d-posix")"
OUT="${PARAMS_DIR}/px4-rc.params"

case "${PARAMS_DIR}/" in
  */toolchain/PX4-Autopilot/build/*) echo "拒绝写入共享 PX4 构建目录" >&2; exit 1 ;;
esac
if [[ -L "${OUT}" ]]; then
  echo "PX4 参数文件不能是符号链接：${OUT}" >&2
  exit 1
fi

python3 - "${YAML}" "${OUT}" <<'PY'
import os
import sys
import tempfile
import yaml

yaml_path, out_path = sys.argv[1], sys.argv[2]
with open(yaml_path) as f:
    cfg = yaml.safe_load(f)
cot = cfg['com_of_loss_t']
cob = cfg['com_obl_rc_act']
dll = cfg['nav_dll_act']
synct = cfg.get('uxrce_dds_synct')
magsim = cfg.get('sensor_en_magsim')
ptcfg_env = os.environ.get('AGC_UXRCE_DDS_PTCFG', '').strip()
ptcfg = int(ptcfg_env) if ptcfg_env else cfg.get('uxrce_dds_ptcfg')
lines = (
    "# 本文件由 scripts/tools/lock_px4_failsafe_params.sh 生成（ADR-0010）。\n"
    "# 单一来源：src/agc_task/config/px4_failsafe_lock.yaml（勿手改本文件）。\n"
    "param set COM_OF_LOSS_T %s\n"
    "param set COM_OBL_RC_ACT %s\n"
    "param set NAV_DLL_ACT %s\n"
    % (cot, cob, dll)
)
if synct is not None:
    # 取证（2026-10-19）：仿真下关闭 uXRCE-DDS 桥时间同步 → `/clock` 为唯一时间源
    # （否则 PX4 时间戳尺度跳变 → 产生离奇/负 stamp，见 px4_failsafe_lock.yaml 注释）。
    lines += "param set UXRCE_DDS_SYNCT %s\n" % synct
if magsim is not None:
    # 2026-11-03：gz x500 机型无 magnetometer 传感器；sensor_mag_sim 默认不启动（定义值 0）
    # → EKF 无航向约束 → `Yaw estimate error` → 不发布 odometry → 目标机永不 ARM。
    # 本行必须在 `px4-rc.simulator` 被 source **之前**生效：rcS 第 232 行 source 本文件、
    # 第 239 行才 source px4-rc.simulator，故此处注入的时机是对的。
    lines += "param set SENS_EN_MAGSIM %s\n" % magsim
if ptcfg is not None:
    # 启用 Discovery Server 时设为 2（Custom），使 PX4 走 create_participant_ref("px4_participant")
    # 命中 FastDDS XML profile（而非默认 create_by_xml 覆盖掉 Discovery Server/transport 配置）。
    lines += "param set UXRCE_DDS_PTCFG %s\n" % ptcfg
with tempfile.NamedTemporaryFile(mode='w', dir=os.path.dirname(out_path), delete=False) as f:
    try:
        f.write(lines)
        f.close()
        os.replace(f.name, out_path)
    except BaseException:
        os.unlink(f.name)
        raise
print("COM_OF_LOSS_T=%s" % cot)
print("COM_OBL_RC_ACT=%s" % cob)
print("NAV_DLL_ACT=%s" % dll)
if synct is not None:
    print("UXRCE_DDS_SYNCT=%s" % synct)
if magsim is not None:
    print("SENS_EN_MAGSIM=%s" % magsim)
if ptcfg is not None:
    print("UXRCE_DDS_PTCFG=%s" % ptcfg)
PY
