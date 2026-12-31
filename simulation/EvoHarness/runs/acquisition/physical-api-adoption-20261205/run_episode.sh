#!/usr/bin/env bash
# Launch one independent, recorded PhysLadder/R5 benchmark episode.
set -euo pipefail

if [[ $# -lt 3 || $# -gt 4 || ( $# -eq 4 && $4 != --smoke ) ]]; then
    echo "Usage: run_episode.sh TASK RUN_ID PHYSICAL_GPU [--smoke]" >&2
    exit 2
fi
task=$1
run_id=$2
gpu=$3
smoke=${4:-}
if [[ ! "$run_id" =~ ^[A-Za-z0-9][A-Za-z0-9._-]*$ || ! "$gpu" =~ ^[0-9]+$ ]]; then
    echo "RUN_ID must be a filename component and PHYSICAL_GPU a nonnegative integer." >&2
    exit 2
fi

launcher_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
root=$(cd -- "${PYRUALEAN_JOB_ROOT:-$launcher_dir}" && pwd)
r5_source=$(cd -- "${PYRUALEAN_R5_SOURCE_DIR:-$root/src}" && pwd)
shared=$(dirname -- "$root")
aspires="$shared/aspire/outputs/llm4robot-20261118"
followup="$aspires/followup_20261119"
benchmark="$shared/PhysLadder"
runtime="$shared/physladder-runtime"
official="${PYRUALEAN_UPSTREAM:-$shared/pyrualean-baseline/PyRUA-Lean}"
sim_python="$runtime/isaac51/bin/python"
policy_python="$shared/pyrualean-baseline/envs/policy/bin/python"

seed=${PYRUALEAN_SEED:-0}
if [[ ! "$seed" =~ ^(0|[1-9][0-9]*)$ ]]; then
    echo "PYRUALEAN_SEED must be a nonnegative integer." >&2
    exit 2
fi
layout="seed${seed}"
budget_s=5400
native_wall_s=0
decisions=60
case "$task" in
    L1-03|L2-02|L2-05|L2-06|L3-02) ;;
    L2-01)
        benchmark="$followup/l2_01/native_payload_overlay_v1"
        layout="seed${seed}_marker_payload"
        ;;
    L3-01) layout="seed${seed}_gravity_on" ;;
    L3-03)
        budget_s=18120
        native_wall_s=18000
        decisions=150
        ;;
    L3-04)
        layout="seed${seed}_gravity_on"
        native_wall_s=18000
        ;;
    *) echo "Unknown benchmark task $task" >&2; exit 2 ;;
esac
if [[ -n "${PYRUALEAN_LAYOUT:-}" ]]; then
    if [[ "$task" != L2-02 || "$PYRUALEAN_LAYOUT" != l2_p01 ]]; then
        echo "PYRUALEAN_LAYOUT accepts l2_p01 for L2-02." >&2
        exit 2
    fi
    layout="${PYRUALEAN_LAYOUT}_seed${seed}"
fi
if [[ -n "${PYRUALEAN_MAX_DECISIONS:-}" ]]; then
    [[ "$PYRUALEAN_MAX_DECISIONS" =~ ^[1-9][0-9]*$ ]] || {
        echo "PYRUALEAN_MAX_DECISIONS must be a positive integer." >&2
        exit 2
    }
    decisions=$PYRUALEAN_MAX_DECISIONS
fi
if [[ -n "$smoke" ]]; then
    model=${PYRUALEAN_MODEL:-smoke-no-model}
    phase=smoke
elif [[ -n "${PYRUALEAN_FIXED_PROGRAM:-}" ]]; then
    model=fixed-program-no-model
    phase=develop
else
    model=${PYRUALEAN_MODEL:?Set PYRUALEAN_MODEL to the verified model for this suite.}
    phase=eval
fi
runner="$r5_source/run_pyrualean_r5.py"
test -r "$runner"
test -d "$official/src/pyrualean"
test -r "$benchmark/src/robot_tasks/registry.py"
test -x "$sim_python"
test -x "$runtime/r5-curobo/bin/python"

name="${task}_${run_id}"
output="$root/runs/$phase/$name"
log="$root/logs/$phase/$name.log"
metadata="$root/logs/$phase/$name.launch.json"
scratch="$root/scratch/$phase/$name"
cache="$root/cache/gpu$gpu"
if [[ "$task" == L2-01 ]]; then
    cache="$root/cache/marker_payload/gpu$gpu"
fi
overlay="$root/deps/isaac51"
mkdir -p "$root/locks" "$root/logs/$phase" "$root/runs/$phase"

exec 9>"$root/locks/gpu$gpu.lock"
flock -n 9 || { echo "GPU $gpu already has a PyRUA-Lean episode." >&2; exit 3; }
exec 8>"$root/locks/$phase-$name.lock"
flock -n 8 || { echo "Episode $name is already being launched." >&2; exit 3; }
if [[ -e "$output" || -e "$log" || -e "$metadata" ]]; then
    echo "Run $phase/$name already exists. Use a fresh run ID." >&2
    exit 3
fi
used=$(nvidia-smi -i "$gpu" --query-gpu=memory.used --format=csv,noheader,nounits)
pids=$(nvidia-smi -i "$gpu" --query-compute-apps=pid --format=csv,noheader)
if (( used > 1024 )) || [[ -n "$pids" ]]; then
    echo "GPU $gpu is occupied ($used MiB, compute PIDs: $pids)." >&2
    exit 3
fi

mkdir -p "$scratch"/{tmp,runtime} "$cache"/{assets,planner,xdg,cuda,benchmark} "$overlay"
chmod 700 "$scratch/runtime"
if [[ ! -d "$cache/assets/curobo" ]]; then
    cp -a "$shared/PhysLadder/build/tuojing_lab/." "$cache/assets/"
fi
if [[ -z "$(ls -A "$cache/planner")" ]]; then
    cp -a "$runtime/cache/planner/." "$cache/planner/"
fi

if [[ "$phase" == eval ]]; then
    # Use the existing benchmark policy environment for MCP/network packages.
    # Only these packages enter Isaac, leaving its scientific/NVIDIA packages intact.
    site=$("$policy_python" -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')
    exec 7>"$root/locks/deps.lock"
    flock 7
    for module in \
        mcp httpx httpcore httpx_sse sse_starlette starlette uvicorn \
        pydantic_settings dotenv jsonschema jsonschema_specifications \
        referencing rpds
    do
        test -d "$site/$module"
        ln -sfn -- "$site/$module" "$overlay/$module"
    done
    for distribution in \
        mcp httpx httpcore httpx_sse sse_starlette starlette uvicorn \
        pydantic_settings python_dotenv jsonschema jsonschema_specifications \
        referencing rpds_py
    do
        for metadata_dir in "$site/$distribution"-*.dist-info; do
            test -d "$metadata_dir"
            ln -sfn -- "$metadata_dir" "$overlay/$(basename -- "$metadata_dir")"
        done
    done
    flock -u 7
    exec 7>&-
fi

if [[ "$phase" == eval ]]; then
    # Let an operator rebalance the existing three-trial queue across the local proxies.
    routes="$root/scratch/seed0_sol62_complete3.proxy_routes"
    if [[ "$run_id" =~ ^seed0_sol62_round[23](-retry[0-9]+)?$ && -r "$routes" ]]; then
        route_port=$(awk -v gpu="$gpu" '$1 == gpu { print $2; exit }' "$routes")
        if [[ "$route_port" =~ ^(17890|17892)$ ]]; then
            export PYRUALEAN_PROXY_URL="http://127.0.0.1:$route_port"
            export PYRUALEAN_RECORDED_PROXY_PORT="$route_port"
        fi
    fi
    if [[ -n "${PYRUALEAN_PROXY_URL:-}" ]]; then
        export HTTPS_PROXY="$PYRUALEAN_PROXY_URL" HTTP_PROXY="$PYRUALEAN_PROXY_URL"
        export https_proxy="$PYRUALEAN_PROXY_URL" http_proxy="$PYRUALEAN_PROXY_URL"
        exclusions="${NO_PROXY:-${no_proxy:-}}"
        export NO_PROXY="${exclusions:+$exclusions,}localhost,127.0.0.1,::1"
        export no_proxy="$NO_PROXY"
    elif [[ -r "$runtime/proxy/proxy.env" && "${PYRUALEAN_USE_SERVER_PROXY:-1}" == 1 ]]; then
        source "$runtime/proxy/proxy.env"
    fi
fi

runtime_config="$scratch/runtime.toml"
python3 - "$runtime_config" "$sim_python" "$cache/benchmark" "$root/runs/$phase" <<'PY'
import json
import sys
from pathlib import Path

config, python, cache, results = sys.argv[1:]
encoded_python, encoded_cache, encoded_results = (
    json.dumps(value, ensure_ascii=False) for value in (python, cache, results)
)
Path(config).write_text(
    f"[isaacsim]\npython = {encoded_python}\n[paths]\ncache_dir = {encoded_cache}\n"
    f"output_dir = {encoded_results}\n",
    encoding="utf-8",
)
PY

export PYTHONPATH="$r5_source:$official/src:$benchmark/src:$aspires/deploy/adapter:$overlay"
export PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
export GPT_BENCHMARK_RUNTIME_CONFIG="$runtime_config"
export GPT_BENCHMARK_ASSET_CACHE="$cache/assets"
export GPT_BENCHMARK_PLANNER_PYTHON="$runtime/r5-curobo/bin/python"
export GPT_BENCHMARK_PLANNER_CACHE="$cache/planner"
export GPT_BENCHMARK_PLANNER_REFERENCE="$shared/PhysLadder/assets/r5/planner_reference/geometry.json"
export TMPDIR="$scratch/tmp" XDG_RUNTIME_DIR="$scratch/runtime"
export XDG_CACHE_HOME="$cache/xdg" CUDA_CACHE_PATH="$cache/cuda"
export CUDA_HOME=/usr/local/cuda CUDA_PATH=/usr/local/cuda
export OMNI_KIT_ACCEPT_EULA=YES ACCEPT_EULA=Y OMNI_KIT_ALLOW_ROOT=1
export LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libgcc_s.so.1:/usr/lib/x86_64-linux-gnu/libstdc++.so.6
# Isaac/RTX enumerates the physical device. CUDA sees only that GPU and indexes it as 0.
export SWEEP_RTX_INDEX="$gpu" CUDA_VISIBLE_DEVICES="$gpu"

if [[ "$phase" == eval ]]; then
    case "${PYRUALEAN_RUNTIME:-codex}" in
        codex)
            export PYRUALEAN_CODEX_BIN="${PYRUALEAN_CODEX_BIN:-$runtime/codex-client/node_modules/.bin/codex}"
            export PYRUALEAN_CODEX_HOME="${PYRUALEAN_CODEX_HOME:-$root/private/codex}"
            if [[ ! -x "$PYRUALEAN_CODEX_BIN" ]]; then
                echo "Codex CLI unavailable at $PYRUALEAN_CODEX_BIN." >&2
                exit 2
            fi
            "$sim_python" -c 'import mcp.server.streamable_http_manager, uvicorn'
            ;;
        openai) "$sim_python" -c 'import httpx';;
        *) echo "Unsupported runtime $PYRUALEAN_RUNTIME" >&2; exit 2;;
    esac
fi

python3 - "$metadata" "$task" "$run_id" "$model" "$phase" "$layout" "$gpu" \
    "$budget_s" "$native_wall_s" "$decisions" "$benchmark" "$official" "$seed" "$r5_source" "$runner" <<'PY'
from datetime import datetime, timezone
from hashlib import sha256
import json
import os
from pathlib import Path
import sys

(
    path, task, run_id, model, phase, layout, gpu, budget, native_wall, decisions,
    benchmark, official, seed, source, runner,
) = sys.argv[1:]
checkpoint = os.getenv("PYRUALEAN_SAM3_CHECKPOINT")
policy_python = os.getenv("PYRUALEAN_SAM3_PYTHON")
values = dict(
    started_utc=datetime.now(timezone.utc).isoformat(), task=task, run_id=run_id,
    model=None if phase == "smoke" else model, reasoning=os.getenv("PYRUALEAN_REASONING", "high"),
    runtime=None if phase == "smoke" else os.getenv("PYRUALEAN_RUNTIME", "codex"),
    phase=phase, layout=layout, seed=int(seed), gpu=int(gpu), process_budget_s=int(budget),
    native_wall_limit_s=int(native_wall), motion_decision_limit=int(decisions),
    policy_use_remaining_budget=os.getenv("PYRUALEAN_USE_REMAINING_BUDGET") == "1",
    local_proxy_port=os.getenv("PYRUALEAN_RECORDED_PROXY_PORT"),
    benchmark_root=benchmark, upstream_source=official,
    r5_source_dir=source, runner_sha256=sha256(Path(runner).read_bytes()).hexdigest(),
    sam3_checkpoint=str(Path(checkpoint).resolve()) if checkpoint else None,
    sam3_python=policy_python or None,
)
if os.getenv("PYRUALEAN_FIXED_PROGRAM"):
    values.update(model=None, reasoning=None, runtime="fixed_program",
                  fixed_program=os.environ["PYRUALEAN_FIXED_PROGRAM"])
if os.getenv("PYRUALEAN_SKILL_FILE"):
    values["skill_file"] = os.environ["PYRUALEAN_SKILL_FILE"]
if os.getenv("PYRUALEAN_ROBOT_TOOL_ONLY") == "1":
    values["policy_robot_tool_only"] = True
Path(path).write_text(json.dumps(values, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
PY

cd "$benchmark"
args=(--task "$task" --seed "$seed" --max-decisions "$decisions" --output "$output"
    --budget-s "$budget_s" --native-wall-s "$native_wall_s" --model "$model")
if [[ -n "$smoke" ]]; then
    args+=(--smoke)
fi
if [[ "${PYRUALEAN_USE_REMAINING_BUDGET:-0}" == 1 ]]; then
    args+=(--use-remaining-budget)
fi
if [[ -n "${PYRUALEAN_FIXED_PROGRAM:-}" ]]; then
    args+=(--fixed-program "$PYRUALEAN_FIXED_PROGRAM")
fi
if [[ -n "${PYRUALEAN_SKILL_FILE:-}" ]]; then
    args+=(--skill-file "$PYRUALEAN_SKILL_FILE")
fi
if [[ -n "${PYRUALEAN_LAYOUT:-}" ]]; then
    args+=(--layout "$PYRUALEAN_LAYOUT")
fi
# Internal deadline leaves a bounded window to write native results and close Isaac.
exec timeout --signal=TERM --kill-after=30s "$(( budget_s + 30 ))s" \
    "$sim_python" "$runner" "${args[@]}" > "$log" 2>&1
