#!/usr/bin/env bash
set -euo pipefail
umask 077
repo="$HOME/桌面/sim2REAL_arx5-biforge"
station="$HOME/llm4robot-v2/third-party/GPT6-ARX5"
runtime="/run/user/$UID/r5-bench"
case "$#:${1-}" in
    0:|1:--check-only) mode=--check-only ;;
    1:--prepare) mode=--prepare ;;
    1:--help|1:-h)
        echo '默认 --check-only 只读。--prepare 要求现场值守、已有保持中的工作站和逐段复核。不会自动使能、回零、拖动或启动实验。'
        exit 0 ;;
    *) echo '仅支持 --check-only 或 --prepare' >&2; exit 64 ;;
esac
cd -- "$repo"
unset PYTHONPATH PYTHONHOME
[[ -d "$runtime" && -O "$runtime" && ! -L "$runtime" && -f "$runtime/owner" ]] || { echo '没有有效工作台会话'; exit 1; }
exec 9>"$runtime/biforge-L1-04.lock"
flock -n 9 || { echo '实验或准备流程正在使用工作站'; exit 1; }
mkdir -p runs
session=$(mktemp -d "$repo/runs/ready-$(date +%Y%m%d-%H%M%S)-XXXXXXXX")
exec .venv/bin/python -B -m harnesses.biforge.prepare_pair --station "$station" --output "$session/review" "$mode"
