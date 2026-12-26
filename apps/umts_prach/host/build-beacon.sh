#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
set -eu
cd "$(dirname "$0")"
common=../../../components/common
phy=$common/umts_phy
si=$common/umts_si
mkdir -p build
"${CC:-cc}" -std=c11 -O3 -Wall -Wextra -Werror -I"$phy/include" -I"$si/include" \
    beacon.c "$si/umts_si.c" "$phy/umts_bch.c" -lm -o build/beacon
