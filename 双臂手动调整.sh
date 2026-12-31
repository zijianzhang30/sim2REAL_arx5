#!/usr/bin/env bash
set -euo pipefail
umask 077
cd -- "$HOME/桌面/sim2REAL_arx5-biforge"
unset PYTHONPATH PYTHONHOME
case "$#:${1-}" in
  0:|1:--panel) exec .venv/bin/python -B -m harnesses.biforge.manual_panel ;;
  1:--manual) exec .venv/bin/python -B -m harnesses.biforge.manual_pair --manual ;;
  *) echo '默认打开本机提议服务。--manual 仅供现场交互终端逐段复核。' >&2;exit 64 ;;
esac
