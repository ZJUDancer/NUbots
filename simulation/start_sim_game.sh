#!/usr/bin/env bash
set -euo pipefail
export RCSS_VISION=rgb
args=("$@")
for ((i=0; i<${#args[@]}; i++)); do
    case ${args[i]} in
        --vision) RCSS_VISION=${args[i+1]:-};;
        --vision=*) RCSS_VISION=${args[i]#*=};;
        -h|--help) RCSS_VISION=; break;;
    esac
done
exec "$(dirname "$0")/container.sh" python3 -u simulation/start_team.py "$@"
