#!/usr/bin/env bash
set -euo pipefail
exec "$(dirname "$0")/container.sh" bash -ec '
    if ! python3 -c "import google.protobuf, casefy, xxhash, PIL, natsort" 2>/dev/null; then
        uv pip install --target build-rcss/python protobuf==5.27.0 casefy==1.1.0 xxhash==3.5.0 Pillow==11.1.0 natsort==8.4.0
    fi
    cmake -GNinja -S . -B build-rcss -DCMAKE_TOOLCHAIN_FILE=/usr/local/toolchain.cmake \
        -DNUCLEAR_ROLES_DIR:STRING=simulation/roles -DBUILD_TESTS=ON
    cmake --build build-rcss --target rcss TestplatformRCSSServerMJ -j "$1"
    ctest --test-dir build-rcss -R "^TestplatformRCSSServerMJ$" --output-on-failure
' build "${JOBS:-8}"
