#!/usr/bin/env bash
# 进程崩溃自动重启包装器
# 用法: _restart_wrapper.sh <command> [args...]
# Ctrl+C 正常退出，不会重启

RESTART_DELAY="${RESTART_DELAY:-3}"

# 颜色定义
RED='\033[1;31m'
GREEN='\033[1;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

trap 'exit 0' INT TERM

while true; do
    echo -e "${GREEN}[$(date '+%H:%M:%S')] Starting: $*${NC}"
    "$@"
    EXIT_CODE=$?
    if [ "$EXIT_CODE" -eq 0 ]; then
        echo -e "${YELLOW}[$(date '+%H:%M:%S')] Exited normally (code 0), restarting in ${RESTART_DELAY}s...${NC}"
    else
        echo -e "${RED}[$(date '+%H:%M:%S')] CRASHED with code $EXIT_CODE, restarting in ${RESTART_DELAY}s...${NC}"
    fi
    sleep "$RESTART_DELAY"
done
