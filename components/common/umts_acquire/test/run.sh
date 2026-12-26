#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
set -eu
cd "$(dirname "$0")/../.."
exe=$(mktemp)
trap 'rm -f "$exe"' EXIT
"${CC:-cc}" -Wall -Wextra -Werror -O2 -std=gnu11 "$@" \
    -Iumts_acquire/include -Iumts_phy/include -Iumts_si/include \
    umts_acquire/acquire.c umts_phy/umts_bch.c umts_phy/umts_codes.c \
    umts_si/umts_si.c umts_acquire/test/test_acquire.c -lm -o "$exe"
cd ../../apps/umts_prach/host
"${PYTHON:-python3}" -B - <<'PY' | "$exe"
from test_beacon import codeword
import sys
for bad in (False, True):
    for i in range(129):
        symbols = codeword((4080 + (i & ~1)) % 4096, bad)[i % 2]
        sys.stdout.buffer.write(bytes(x & 255 for x in symbols))
PY
