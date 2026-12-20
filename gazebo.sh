#!/usr/bin/env bash
# Attach a Gazebo Classic GUI to an existing TurtleBot3 demo. No server is started.
set -eo pipefail
mode=${1,,}
case "$mode" in
  pid|mpc|bc) ;;
  *) echo "用法：bash gazebo.sh pid | mpc | bc" >&2; exit 2 ;;
esac
cd "${MPC_PROJECT:-$(dirname "$(readlink -f "$0")")}"
domain=$(/usr/bin/python3 - "$mode" <<'PY'
import os, sys
from pathlib import Path
mode = sys.argv[1]
found = []
# Inspect only the current user's ROS launchers for this project's live demo.
for proc in Path('/proc').glob('[0-9]*'):
    try:
        if proc.stat().st_uid != os.getuid() or (proc/'cwd').readlink() != Path.cwd():
            continue
        args = (proc/'cmdline').read_bytes().decode(errors='replace').split(chr(0))
        if not {'launch','course_tracking','tracking.launch.py','live:=true',
                'controller:='+mode, 'case_id:=demo_'+mode}.issubset(args):
            continue
        d = next((x.split(b'=',1)[1] for x in (proc/'environ').read_bytes().split(bytes(1))
                  if x.startswith(b'ROS_DOMAIN_ID=')), b'')
        if d.isdigit() and 65 <= int(d) <= 99:
            found.append((int(proc.name),int(d)))
    except OSError:
        continue
if not found:
    sys.exit(f'没有找到运行中的 {mode.upper()}。请先用 bash demo.sh 开始仿真，已结束时按 R 重跑。')
if len(found)>1:
    sys.exit('检测到多个演示窗口。请仅保留要查看的那一轮，或按域号手动连接。')
print(found[0][1])
PY
)
export ROS_DOMAIN_ID="$domain"
source scripts/env.sh
printf '连接 %s  ·  ROS 域 %s  ·  %s\n' "${mode^^}" "$ROS_DOMAIN_ID" "$GAZEBO_MASTER_URI"
export LIBGL_ALWAYS_SOFTWARE=1 __GLX_VENDOR_LIBRARY_NAME=mesa
exec gzclient --gui-client-plugin="$PWD/install/course_tracking/lib/libpath_overlay.so"
