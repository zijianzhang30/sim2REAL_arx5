#!/usr/bin/env bash
# BiForge V5, L1-04. Uses an existing Host. Post-trial reset requires separate operator confirmation.
set -euo pipefail
umask 077
check_only=0
from_ready=0
case "$#:${1-}" in
  0:) ;;
  1:--check-only) check_only=1 ;;
  1:--from-ready) from_ready=1 ;;
  1:--help|1:-h)
    printf '%s\n' '运行方式  bash ~/桌面/启动套杯实验.sh [--check-only | --from-ready]' \
      '--from-ready 用于已有静止保持的工作站，复核当前实测起点，仍需单独输入 START。' \
      '默认先检查未使能的工作台。起点异常时退出，不调用模型或发送动作。' \
      '--check-only 只做未使能检查，不调用模型，不发送动作。'
    exit 0 ;;
  *) echo '参数错误。仅支持 --check-only、--from-ready 或 --help。' >&2; exit 64 ;;
esac
fail() { printf '停止  %s\n' "$*" >&2; exit 1; }
[[ "$EUID" != 0 ]] || fail '请使用工作站日常账户，不能使用 sudo。'
repo="$HOME/桌面/sim2REAL_arx5-biforge"
station="$HOME/llm4robot-v2/third-party/GPT6-ARX5"
runtime="/run/user/$UID/r5-bench"
[[ -x "$repo/biforge-v5-bench" && -x "$repo/.venv/bin/python" && -x "$station/station" ]] ||
  fail '找不到本机 BiForge 项目、虚拟环境或原工作站。'
cd -- "$repo"
unset PYTHONPATH PYTHONHOME
[[ -d "$runtime" && -O "$runtime" && ! -L "$runtime" && -f "$runtime/owner" ]] ||
  fail '未找到已连接的原工作台会话。'
exec 9>"$runtime/biforge-L1-04.lock"
flock -n 9 || fail '已有一个套杯启动程序正在运行。'
owner=$(cat "$runtime/owner")
[[ -n "$owner" ]] || fail '工作台会话标识为空。'
if (( from_ready )); then
  [[ -t 0 && -t 1 && -S "$runtime/host.sock" && ! -L "$runtime/host.sock" ]] || fail '仅可在现场交互终端复核已保持的 Host。'
  identity=$(stat -c '%d:%i' "$runtime/host.sock")
else
  [[ ! -e "$runtime/host.sock" && ! -L "$runtime/host.sock" ]] || fail '检测到既有 Host。请先现场核对状态，不会接管或停止已有任务。'
fi
mkdir -p "$repo/runs"
session=$(mktemp -d "$repo/runs/L1-04-base-$(date +%Y%m%d-%H%M%S)-XXXXXX")
printf 'BiForge V5 · L1-04 套杯 · Base Harness · 无 Skill\n记录目录  %s\n' "$session"
if (( from_ready )); then
  echo '当前双臂状态复测。确认其他程序已结束、双臂静止保持，现场有人值守、人员已撤离、空爪、急停及全程净空正常。'
  .venv/bin/python -B - "$station" "$session" <<'CHECK'
from pathlib import Path
import sys
from harnesses.biforge.ready_pose import require_current
from harnesses.biforge.v5_station import StationWorld
from harnesses.biforge.v5_bridge import Halt, geometry
from harnesses.biforge.v5 import write
station, session = map(Path,sys.argv[1:])
report = {}
try:
    require_current(station,StationWorld(station),geometry(),report)
except Halt as exc:
    sys.exit(str(exc))
finally:
    write(session/"held-check.json",report)
CHECK
  echo '请复核两只杯子和现场状态，输入 START 单独开始套杯实验。其他输入或超时取消。'
else
printf '%s\n' '首先检查双臂状态、起始姿态与三路相机。此阶段不使能、不请求动作。'
"$station/station" status
rc=0
./biforge-v5-bench --station "$station" --task L1-04 --output "$session/preflight" >"$session/preflight.log" 2>&1 || rc=$?
metrics="$session/preflight/episode_metrics.json"
if [[ ! -s "$metrics" ]]; then
  tail -n 10 "$session/preflight.log" >&2
  fail '预检未完成。未启动套杯任务。'
fi
.venv/bin/python -IB - "$metrics" "$rc" <<'PY'
import json,sys
with open(sys.argv[1], encoding='utf-8') as f:
    m=json.load(f)
c=m.get("clearance") or {}
if m.get("status")=="blocked_clearance" or c.get("warnings"):
    print("起始状态检查未通过，未进入正式实验。",file=sys.stderr)
    for w in c.get("warnings",[]):
        print({"left_self":"左臂自身干涉预警","right_self":"右臂自身干涉预警","arms_close":"双臂距离预警","left_gripper_not_near_closed":"左爪开度异常","right_gripper_not_near_closed":"右爪开度异常"}.get(w,w),file=sys.stderr)
    print("检查记录  "+sys.argv[1],file=sys.stderr)
    sys.exit(2)
if not (sys.argv[2]=="0" and m.get("phase")=="disabled_preflight" and m.get("status")=="checked"
        and m.get("task")=="L1-04" and m.get("condition")=="none" and m.get("skill") is False
        and m.get("service")==dict(model="gpt-6.2-sol",reasoning_effort="high",service_tier="priority")
        and m.get("recording_verified") is True and c.get("clear") is True and c.get("warnings")==[]
        and m.get("model_calls")==0 and m.get("dispatched_actions")==0):
    sys.exit("预检不完整、模型配置不符或录像异常。未启动实验。")
print("只读检查通过。仍需现场核实实际净空、人员和急停。")
PY
if (( check_only )); then exit 0; fi
[[ -t 0 && -t 1 ]] || fail '正式实验必须使用有人值守的交互终端。'
printf '%s\n' '请现场操作员确认夹爪空载、连杆无受压或刮碰、两臂和线缆路径有净空、人员撤离、急停可用。' \
 '仅在现场确认后按原规程在独立终端准备 v3 Host。此脚本不会启动 Host。' \
 'Host 已就绪且双臂静止保持时，输入 START 确认本轮。其他输入或超时取消。'
fi
IFS= read -r -t 120 answer || fail '等待取消或超时。若 Host 已启动，请现场核对保持状态。'
[[ "$answer" == START ]] || fail '已取消。若 Host 已启动，请现场核对保持状态。'
[[ "$(cat "$runtime/owner")" == "$owner" && -S "$runtime/host.sock" && ! -L "$runtime/host.sock" ]] ||
  fail '工作站会话已改变或 v3 Host 未就绪。'
if (( from_ready )); then
  [[ "$(stat -c '%d:%i' "$runtime/host.sock")" == "$identity" ]] || fail '准备后 Host 已变更，取消本轮。'
fi
"$station/station" status
printf '正式实验目录  %s\n' "$session/trial"
printf '%s\n' '逐项按终端提示核对新画面和动作。退出本程序不会解除使能，异常时按现场应急规程处置。'
exec ./biforge-v5-bench --station "$station" --task L1-04 --output "$session/trial" --execute
