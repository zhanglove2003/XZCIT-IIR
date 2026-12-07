#!/bin/sh
# piper-tts ships a console script for this entry point, but it disappeared from
# the board's venv while the package stayed installed; the interaction service
# spawns `piper` by name, so a missing wrapper turns every announcement into a
# 502. install.sh installs this file next to the venv interpreter as `piper`.
# piper-tts 自带同名命令，但板端 venv 里的入口脚本丢失过（包还在），而交互服务按
# 名字调用 piper，入口一丢所有播报就变成 502。install.sh 会把本文件以 piper 之名
# 装到 venv 解释器旁。
exec "$(dirname "$0")/python" -m piper "$@"
