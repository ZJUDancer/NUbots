#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
server=${RCSSSERVERMJ_REPO:-"$root/../dancer-rcssservermj"}
python=${RCSSSERVERMJ_PYTHON:-"$server/.venv/bin/python"}
host=127.0.0.1 aport=60000 mport=60001 rules=mf_26 render=--render vision=rgb kickoff=
while (($#)); do
    case $1 in
        --players) case $2 in 3) rules=mf_26;; 5) rules=ma_26;; *) echo "Expected 3 or 5" >&2; exit 2;; esac; shift;;
        --host) host=$2; shift;;
        --aport) aport=$2; shift;;
        --mport) mport=$2; shift;;
        --vision) vision=$2; shift;;
        --kickoff) kickoff=$2; shift;;
        --no-render|--render) render=$1;;
        *) echo "Unknown option $1" >&2; exit 2;;
    esac
    shift
done
if [[ -n $kickoff ]]; then
    exec python3 - "$host" "$mport" "$kickoff" <<'PY'
import socket, struct, sys
host, port, side = sys.argv[1:]
if side not in ("left", "right"):
    sys.exit("Expected --kickoff left or right")
data = f"(kickOff {side})".encode()
with socket.create_connection((host, int(port)), timeout=5) as monitor:
    monitor.sendall(struct.pack("!I", len(data)) + data)
PY
fi
camera=()
case $vision in
    rgb) camera=(--rgbd --rgbd-interval 2 --rgbd-latency 2);;
    see) ;;
    *) echo "Expected --vision see or rgb" >&2; exit 2;;
esac
[[ -x $python && -f $server/src/rcsssmj/__main__.py ]] || { echo "Check RCSSSERVERMJ_REPO and RCSSSERVERMJ_PYTHON" >&2; exit 1; }
if [[ $render == --render ]]; then export MUJOCO_GL=glfw; else export MUJOCO_GL=egl; fi
mkdir -p "$root/build-rcss"
cd "$root/build-rcss"
export PYTHONPATH="$server/src${PYTHONPATH:+:$PYTHONPATH}"
exec "$python" -B -u -m rcsssmj --field hsl_m_26 --rules "$rules" --sync --sequential --no-realtime \
    --host "$host" --aport "$aport" --mport "$mport" "$render" "${camera[@]}"
