#!/usr/bin/env bash
# TASK-027 climb_test 构建并烧录
set -euo pipefail
cd "$(dirname "$0")/../.."
pio run
pio run -t upload
