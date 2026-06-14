#!/usr/bin/env bash
# 进程崩溃自动重启包装器
# 用法: _restart_wrapper.sh <command> [args...]
# Ctrl+C 正常退出，不会重启
#
# 环境变量:
#   LOG_NAME  - 日志文件名 (不含路径和后缀)
#               日志写入 $LOG_DIR/$LOG_NAME.log
#               不设置则不记录日志

RESTART_DELAY="${RESTART_DELAY:-1}"

# 颜色定义
RED='\033[1;31m'
GREEN='\033[1;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

trap 'exit 0' INT TERM

# ---------- 日志设置 ----------
# LOG_DIR 由 start_all 传入
if [ -n "${LOG_NAME:-}" ]; then
    mkdir -p "${LOG_DIR:-/tmp}"
    LOG_FILE="${LOG_DIR:-/tmp}/$LOG_NAME.log"
fi

_ts() {
    date '+%Y-%m-%d %H:%M:%S'
}

while true; do
    echo -e "${GREEN}[$(_ts)] Starting: $*${NC}"

    if [ -n "${LOG_NAME:-}" ]; then
        # 合并 stderr+stdout，通过 awk 添加时间戳，tee 到日志文件和终端
        "$@" 2>&1 | while IFS= read -r line; do
            ts="$(_ts)"
            echo "[$ts] $line"
            echo "[$ts] $line" >> "$LOG_FILE"
        done
        EXIT_CODE=${PIPESTATUS[0]}
    else
        "$@"
        EXIT_CODE=$?
    fi

    # 只有 SIGINT (Ctrl+C, 130) 才退出不重启，其他信号都重启
    if [ "$EXIT_CODE" -eq 130 ]; then
        exit 0
    fi

    if [ "$EXIT_CODE" -eq 0 ]; then
        echo -e "${YELLOW}[$(_ts)] Exited normally (code 0), restarting in ${RESTART_DELAY}s...${NC}"
    else
        echo -e "${RED}[$(_ts)] CRASHED with code $EXIT_CODE, restarting in ${RESTART_DELAY}s...${NC}"
    fi
    sleep "$RESTART_DELAY"
done
