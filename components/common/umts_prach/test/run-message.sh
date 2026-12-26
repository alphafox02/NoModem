#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
o=${OPENBTS:-$HOME/Downloads/OpenBTS-UMTS}
tmp=$(mktemp -d)
trap 'rm -f "$tmp/prach.o" "$tmp/code.o" "$tmp/check"; rmdir "$tmp"' EXIT
cc -std=c11 -Wall -Wextra -Werror -Iinclude -O2 -c rach_message.c -o "$tmp/code.o"
cc -std=c11 -Wall -Wextra -Werror -Iinclude -O2 -c prach.c -o "$tmp/prach.o"
g++ -O2 -I"$o/ASN/o" -Iinclude -I"$o" -I"$o/UMTS" -I"$o/CommonLibs" -I"$o/GSM" -I"$o/Globals" \
    test/rach_message.cpp "$tmp/code.o" "$tmp/prach.o" "$o/UMTS/.libs/libUMTS.a" "$o/CommonLibs/.libs/libcommon.a" -lpthread -lsqlite3 -o "$tmp/check"
"$tmp/check"
