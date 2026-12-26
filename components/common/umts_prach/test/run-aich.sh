#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
o=${OPENBTS:-$HOME/Downloads/OpenBTS-UMTS}
tmp=$(mktemp -d)
trap 'rm -f "$tmp/code.o" "$tmp/check"; rmdir "$tmp"' EXIT
cc -std=c11 -Wall -Wextra -Werror -Iinclude -O2 -c aich.c -o "$tmp/code.o"
g++ -O2 -Iinclude -I"$o" -I"$o/UMTS" -I"$o/CommonLibs" -I"$o/GSM" -I"$o/Globals" \
    test/aich.cpp "$tmp/code.o" "$o/UMTS/.libs/libUMTS.a" "$o/CommonLibs/.libs/libcommon.a" -lpthread -lsqlite3 -o "$tmp/check"
"$tmp/check"
