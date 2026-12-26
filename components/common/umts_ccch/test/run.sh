#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
o=${OPENBTS:-$HOME/Downloads/OpenBTS-UMTS}
tmp=$(mktemp -d)
trap 'rm -f "$tmp/ccch" "$tmp/complete" "$tmp/packet"; rmdir "$tmp"' EXIT
cc -std=gnu11 -O2 -Wall -Wextra -Werror -Iinclude -isystem "$o/ASN/o" \
    registration.c test/registration.c test/reference.c "$o/ASN/.libs/libRRCASN.a" -lm -o "$tmp/ccch"
"$tmp/ccch"
cc -std=gnu11 -O2 -Wall -Wextra -Werror -Iinclude -isystem "$o/ASN/o" \
    registration.c test/complete.c "$o/ASN/.libs/libRRCASN.a" -lm -o "$tmp/complete"
"$tmp/complete"
cc -std=gnu11 -O2 -Wall -Wextra -Werror -Iinclude -isystem "$o/ASN/o" \
    registration.c test/packet.c "$o/ASN/.libs/libRRCASN.a" -lm -o "$tmp/packet"
"$tmp/packet"
