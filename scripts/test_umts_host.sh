#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# Run without ESP-IDF, a serial port, OpenBTS or a network beyond loopback.
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -f "$tmp/messages" "$tmp/bch" "$tmp/dch"; rmdir "$tmp"' EXIT
unset OPENBTS_ASN
common=components/common
ccch=$common/umts_ccch
prach=$common/umts_prach
phy=$common/umts_phy
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -O2 -I"$ccch/include" -I"$prach/include" \
    scripts/test_umts_lab.c "$ccch/registration.c" "$prach/prach.c" -lm -o "$tmp/messages"
"$tmp/messages"
"${CC:-cc}" -std=gnu11 -O2 -I"$phy/include" "$phy/test/test_bch.c" "$phy/umts_bch.c" -lm -o "$tmp/bch"
"$tmp/bch"
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -O2 -I"$prach/include" -I"$phy/include" \
    "$prach/test/test_dch_timing.c" "$prach/fach.c" "$phy/umts_codes.c" -lm -o "$tmp/dch"
"$tmp/dch"
sh "$common/umts_si/test/run.sh"
sh "$common/umts_acquire/test/run.sh"
cd apps/umts_prach/host
sh build-beacon.sh
"${PYTHON:-python3}" -B test_beacon.py
"${PYTHON:-python3}" -B -m unittest discover
