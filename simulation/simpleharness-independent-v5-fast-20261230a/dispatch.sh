#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
for task in L3-02 L3-03; do
  old=" bash tools/llm4robot/launch.sh $task "
  if [[ "$1" == *"$old"* ]]; then
    sha256sum -c --quiet frozen.sha256
    repl=" bash $PWD/$task.sh $task "
    exec bash -c "${1/"$old"/"$repl"}"
  fi
done
[[ "$1" == *' && cat result.json' ]]
exec bash -c "$1"
