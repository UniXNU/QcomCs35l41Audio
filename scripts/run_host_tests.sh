#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-2-Clause-Patent
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${BUILD_DIR:-${ROOT}/build}"
CC="${CC:-clang}"
SAN_FLAGS="${SAN_FLAGS--fsanitize=address,undefined -fno-omit-frame-pointer}"

mkdir -p "${OUT}"

echo "[1/2] Compiling and running C11 host unit tests (ASan + UBSan + pthreads)..."
${CC} -std=c11 -O1 -g -pthread ${SAN_FLAGS} -Wall -Wextra -Werror -Wpedantic \
    -I "${ROOT}/include" \
    "${ROOT}/src/QcomCs35l41.c" \
    "${ROOT}/src/QcomFuxiAudioRt.c" \
    "${ROOT}/tests/test_cs35l41_audio.c" \
    -o "${OUT}/test_cs35l41_audio"

"${OUT}/test_cs35l41_audio"

echo "[2/2] Checking freestanding ARM64e object compilation..."
${CC} -target arm64e-apple-darwin -std=c11 -O2 -ffreestanding -Wall -Wextra -Werror -Wpedantic \
    -DQCOM_FUXI_PROVIDE_UDIVTI3 \
    -I "${ROOT}/include" \
    -c "${ROOT}/src/QcomCs35l41.c" -o "${OUT}/QcomCs35l41.arm64e.o"
${CC} -target arm64e-apple-darwin -std=c11 -O2 -ffreestanding -Wall -Wextra -Werror -Wpedantic \
    -DQCOM_FUXI_PROVIDE_UDIVTI3 \
    -I "${ROOT}/include" \
    -c "${ROOT}/src/QcomFuxiAudioRt.c" -o "${OUT}/QcomFuxiAudioRt.arm64e.o"
echo "ARM64e freestanding build: OK"
