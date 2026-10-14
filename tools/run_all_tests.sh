#!/usr/bin/env bash
# CellGuard: host C++ tests + Python tests (no hardware needed).
# Author: Yongho Ahn <nanhosoft@gmail.com>
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
make -s -C "$ROOT/tests/host" all
"$ROOT/tests/host/build/test_main"
python3 -m pytest -q "$ROOT/tests/python"
