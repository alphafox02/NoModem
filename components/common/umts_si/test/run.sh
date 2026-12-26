#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -f "$tmp/test" "$tmp/ref" "$tmp/inspect"; rmdir "$tmp"' EXIT
build() {
    "${CC:-cc}" -std=c11 -Wall -Wextra -Werror -O2 ${CFLAGS:-} -Iinclude umts_si.c "$@"
}
build test/test_si.c -o "$tmp/test"
"$tmp/test"
build test/inspect.c -o "$tmp/inspect"
if [ -n "${OPENBTS_ASN:-}" ]; then
    build -isystem "$OPENBTS_ASN/o" test/openbts.c "$OPENBTS_ASN/.libs/libRRCASN.a" -lm -o "$tmp/ref"
    "$tmp/ref"
fi
