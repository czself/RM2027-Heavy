#!/usr/bin/env bash
# 在电脑模拟 SWD 会话，验证连接诊断、直连更新及旧A/B槽迁移。
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
PYTHONDONTWRITEBYTECODE=1 python3 "$here/test_flash_tools.py"
