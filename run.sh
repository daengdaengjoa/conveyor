#!/usr/bin/env bash
cd "$(dirname "$0")" || exit 1
if ! python3 -c "import tkinter, serial" 2>/dev/null; then
    echo "필요한 패키지가 없습니다. 아래를 실행한 뒤 다시 켜세요."
    echo "  sudo apt install python3-tk python3-serial"
    exit 1
fi
exec python3 conveyor_ui.py "$@"
