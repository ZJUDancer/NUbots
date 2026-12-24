#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
cd "$root"
image=${NUBOTS_IMAGE:-$USER/nubots:generic}
if [[ -z ${NUBOTS_IMAGE:-} ]] && docker image inspect local/nubots-rcss:gpu &>/dev/null; then
    image=local/nubots-rcss:gpu
fi
options=()
case ${RCSS_VISION:-} in
    rgb) options+=(--gpus all -e ROBOT_HOSTNAME=rcss-rgb);;
    # The unmodified Yolo module loads a model on startup even without Image messages.
    see) options+=(-e ROBOT_HOSTNAME=rcss-see);;
esac
mkdir -p build-rcss
exec docker run --init --rm --network host "${options[@]}" --user "$(id -u):$(id -g)" \
    -v "$root:/home/booster/NUbots" -w /home/booster/NUbots \
    -e PYTHONPATH=/home/booster/NUbots/build-rcss/python \
    -e UV_CACHE_DIR=/tmp/uv -e http_proxy -e https_proxy "$image" "$@"
