#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
o=${OPENBTS:-$HOME/Downloads/OpenBTS-UMTS}
tmp=$(mktemp -d)
trap 'rm -f "$tmp/dch_rx.o" "$tmp/check-rx" "$tmp/code.o" "$tmp/dpdch.o" "$tmp/check"; rmdir "$tmp"' EXIT
cc -std=c11 -Wall -Wextra -Werror -Iinclude -O2 -c prach.c -o "$tmp/code.o"
cc -std=c11 -Wall -Wextra -Werror -Iinclude -O2 -c dpdch.c -o "$tmp/dpdch.o"
g++ -O2 -Iinclude -I"$o" -I"$o/UMTS" -I"$o/CommonLibs" -I"$o/GSM" -I"$o/Globals" \
    test/openbts.cpp "$tmp/code.o" "$tmp/dpdch.o" "$o/UMTS/.libs/libUMTS.a" "$o/CommonLibs/.libs/libcommon.a" -lpthread -lsqlite3 -o "$tmp/check"
"$tmp/check"

cc -std=c11 -Wall -Wextra -Werror -Iinclude -O2 -c dch_rx.c -o "$tmp/dch_rx.o"
g++ -O2 -Iinclude -I"$o" -I"$o/UMTS" -I"$o/CommonLibs" -I"$o/GSM" -I"$o/Globals" -I"$o/ASN/o" \
    test/dch_rx.cpp "$tmp/dch_rx.o" "$o/UMTS/.libs/libUMTS.a" "$o/CommonLibs/.libs/libcommon.a" -lpthread -lsqlite3 -o "$tmp/check-rx"
"$tmp/check-rx"
