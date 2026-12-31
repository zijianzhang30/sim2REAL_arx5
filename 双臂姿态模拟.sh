#!/usr/bin/env bash
set -euo pipefail
umask 077
cd -- "$HOME/桌面/sim2REAL_arx5-biforge"
exec .venv/bin/python -IB scripts/manual_preview/server.py
