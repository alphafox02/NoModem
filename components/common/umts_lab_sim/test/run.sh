#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
u=../../../third_party/onomondo-uicc
tmp=$(mktemp -d)
trap 'rm -f "$tmp/test" "$tmp/peer.o"; rmdir "$tmp"' EXIT
# Do not let the local Milenage implementation override libosmogsm symbols.
compile() {
cc -std=gnu11 -O2 -Wall -Wextra -Werror -fvisibility=hidden -DCONFIG_USE_SYSTEM_HEAP \
    -Iinclude -I../lte_sec/include -I"$u/include" -I"$u/src/softsim" \
    lab_sim.c uia1.c security.c ../../../third_party/libosmocore/comp128.c ../../modem/lte_ue/s3_aes.c "$u/src/softsim/milenage/milenage.c" \
    "$u/src/softsim/crypto/aes-internal.c" "$u/src/softsim/crypto/aes-internal-enc.c" \
    "$@" -o "$tmp/test"
}
compile test/test_uia1.c
"$tmp/test"
compile test/interop.c $(pkg-config --cflags --libs libosmogsm)
"$tmp/test"
if [ "${1:-}" = --openbts ]; then
    o=${OPENBTS:-$HOME/Downloads/OpenBTS-UMTS}
    g++ -O2 -I"$o/ASN/o" -I"$o" -I"$o/UMTS" -I"$o/CommonLibs" -I"$o/GSM" -I"$o/Globals" \
        -c test/f9_peer.cpp -o "$tmp/peer.o"
    compile -isystem "$o/ASN/o" test/security.c "$tmp/peer.o" "$o/UMTS/.libs/libUMTS.a" \
        "$o/CommonLibs/.libs/libcommon.a" "$o/ASN/.libs/libRRCASN.a" -lstdc++ -lm -lpthread -lsqlite3
    "$tmp/test"
    compile -isystem "$o/ASN/o" -I../umts_prach/include test/transfer.c \
        ../umts_prach/rach_message.c ../umts_prach/prach.c "$o/ASN/.libs/libRRCASN.a" -lm
    "$tmp/test"
    "${PYTHON:-python3}" -B test/samples.py "$tmp/test"
fi
