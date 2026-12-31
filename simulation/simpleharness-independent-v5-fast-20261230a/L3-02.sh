#!/usr/bin/env bash
# Run on the R5 host. The model stays on the client end of the SSH stream.
set -euo pipefail
[[ "$1" == L3-02 && "$PWD" == */simpleharness-biforge-acd30-20261228a-* ]] || exit 2
[[ "$R5_NUT_START" == one_turn && "$R5_CONTACT_PROFILE" == grip_v1 && "$R5_SUITE" == december ]] || exit 2

base=$(dirname "$PWD")
export PYRUALEAN_JOB_ROOT="$PWD" PYRUALEAN_R5_SOURCE_DIR="$(dirname "$0")"
default_decisions=60
if [[ ${R5_SUITE:-december} == original16 || $1 == L3-02 ]]; then default_decisions=120; fi
export PYRUALEAN_SEED="${R5_DEV_SEED:-73000}" PYRUALEAN_MAX_DECISIONS="${R5_MAX_DECISIONS:-$default_decisions}" PYRUALEAN_USE_SERVER_PROXY=0
[[ $PYRUALEAN_MAX_DECISIONS == 60 || $PYRUALEAN_MAX_DECISIONS == 120 ]] || exit 2
export PYRUALEAN_MODEL=gpt-6.2-sol PYRUALEAN_REASONING=high
export PYRUALEAN_CODEX_BIN="$base/pyrua_lean/deps/codex-0.171.0/node_modules/.bin/codex"
export R5_REFERENCE="$base/llm4robot-continual-20261206"
unset PYRUALEAN_SKILL_FILE PYRUALEAN_FIXED_PROGRAM PYRUALEAN_SAM3_CHECKPOINT PYRUALEAN_SAM3_PYTHON
exec 6<"$base/pyrua_lean/locks/gpu$3.lock"
flock -n 6
exec 4<&0 5>&1
launcher="$base/EvoHarness/runs/acquisition/physical-api-adoption-20261205/run_episode.sh"
exec bash "$launcher" "$@" >&2
