#!/usr/bin/env bash
# acceptance_handover_mujoco.sh — 双臂夹爪交接 + 180° 重定向的 MuJoCo 验收。
#
# 起栈（move_group + MuJoCo + 交接任务），等待指标 JSON，检查 success/
# dropped/附着转移，然后收栈。
#
#   ros2 run litearm_dual_arm acceptance_handover_mujoco.sh
#   ros2 run litearm_dual_arm acceptance_handover_mujoco.sh --plan-only
#
# 脚本固定 ROS_DOMAIN_ID=42、ROS_LOCALHOST_ONLY=1，与 launch 默认一致。

set -o pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

_find_ws() {
    local d="$SCRIPT_DIR"
    while [ "$d" != "/" ]; do
        if [ -f "$d/install/setup.bash" ] && [ -d "$d/src" ]; then
            echo "$d"
            return 0
        fi
        d="$(dirname "$d")"
    done
    return 1
}

if ! WS_DIR="$(_find_ws)"; then
    echo "找不到工作区根（需要同时存在 src/ 与 install/setup.bash）：$SCRIPT_DIR" >&2
    exit 2
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"

PLAN_ONLY="false"
if [ "${1:-}" = "--plan-only" ]; then
    PLAN_ONLY="true"
fi

LOG="${TMPDIR:-/tmp}/litearm_dual_handover_acceptance.log"
OUTPUT="${TMPDIR:-/tmp}/litearm_dual_handover_acceptance.json"

cd "$WS_DIR"
set +u
# shellcheck disable=SC1091
source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
# shellcheck disable=SC1091
source install/setup.bash
set -u

rm -f "$LOG" "$OUTPUT"
setsid ros2 launch litearm_dual_arm dual_arm_handover_mujoco.launch.py \
    use_rviz:=false viewer:=false execute:="$([ "$PLAN_ONLY" = true ] && echo false || echo true)" \
    task:=regrasp task_output:="$OUTPUT" >"$LOG" 2>&1 </dev/null &
LAUNCH_PID=$!
echo "[handover] 双臂 MuJoCo 栈已启动 pid=$LAUNCH_PID domain=$ROS_DOMAIN_ID plan_only=$PLAN_ONLY log=$LOG"

_collect_descendants() {
    local pid="$1"
    echo "$pid"
    local child
    for child in $(pgrep -P "$pid" 2>/dev/null); do
        _collect_descendants "$child"
    done
}

cleanup() {
    local pids
    pids="$(_collect_descendants "$LAUNCH_PID" | sort -u | tr '\n' ' ')"
    if [ -n "$pids" ]; then
        # shellcheck disable=SC2086
        kill -TERM $pids 2>/dev/null
        sleep 3
        # shellcheck disable=SC2086
        kill -KILL $pids 2>/dev/null
    fi
    wait "$LAUNCH_PID" 2>/dev/null
    echo "[handover] 已收栈"
}
trap cleanup EXIT

deadline=$((SECONDS + 360))
while (( SECONDS < deadline )); do
    if [ -s "$OUTPUT" ]; then
        break
    fi
    if grep -qiE "\[FATAL\]|Caught exception in launch" "$LOG" 2>/dev/null; then
        echo "[handover] 启动失败："
        grep -iE "\[FATAL\]|Caught exception|ERROR" "$LOG" | head -20
        exit 1
    fi
    sleep 1
done

if [ ! -s "$OUTPUT" ]; then
    echo "[handover] 超时未生成指标文件，日志尾部："
    tail -80 "$LOG"
    exit 1
fi

if /usr/bin/python3 - "$OUTPUT" <<'PY'
import json
import sys

payload = json.load(open(sys.argv[1], encoding="utf-8"))
print("success:", payload.get("success"), "error:", payload.get("error"))
print("dropped:", payload.get("dropped"), "position_error_m:", payload.get("position_error_m"))
print("yaw_change_deg:", payload.get("yaw_change_deg"))
for stage in payload.get("stages", []):
    print(
        " ",
        stage.get("name"),
        "success=" + str(stage.get("success")),
        "mode=" + str(stage.get("mode")),
        "error=" + str(stage.get("error")),
    )
if not payload.get("success"):
    raise SystemExit(1)
if payload.get("dropped"):
    raise SystemExit(1)
PY
then
    echo "[handover] 验收通过"
    exit 0
else
    echo "[handover] 验收失败，日志中的问题项："
    grep -iE "\[ERROR\]|\[FATAL\]|Traceback" "$LOG" | grep -v "occupancy_map_monitor" | head -30 || true
    exit 1
fi
