#!/usr/bin/env bash
# 使用临时工作区构建当前项目的 Debug/板1 和 Release/板2，不打开调试器。
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
CUBEIDE_HOME="${CUBEIDE_HOME:-/opt/st/stm32cubeide_1.19.0}"
if [[ "${1:-}" == "--help" ]]; then
    printf '%s\n' '用法 CUBEIDE_HOME=/opt/st/stm32cubeide_1.19.0 bash scripts/Python/build_cubeide.sh' \
        '使用独立临时工作区，不访问正在打开的 IDE 工作区。'
    exit 0
fi
if [[ ! -x "$CUBEIDE_HOME/headless-build.sh" ]]; then
    printf '%s\n' '未找到 CubeIDE，请用 CUBEIDE_HOME 指定安装目录。' >&2
    exit 1
fi
WORKSPACE="$(mktemp -d)"
trap 'rm -rf "$WORKSPACE"' EXIT
"$CUBEIDE_HOME/headless-build.sh" -data "$WORKSPACE" -import "$ROOT" \
    -cleanBuild RM2027_Heavy/Debug -cleanBuild RM2027_Heavy/Release 2>&1 | tee "$WORKSPACE/build.log"
# Eclipse 对未匹配的构建配置也可能返回 0，必须检查两种配置确实生成了链接输出。
if grep -Eq 'No Config matched|doesn.t appear to be a CDT|fatal error:|undefined reference|Build Failed' "$WORKSPACE/build.log"; then
    exit 1
fi
for role in Debug Release; do
    test -f "$ROOT/$role/RM2027_Heavy.elf"
done
