#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-or-later
set -euo pipefail
cd "$(dirname "$0")/../../.."
exe=$(mktemp)
trap 'rm -f "$exe"' EXIT
for test in multi_sdu srb2_sink; do
  ${CC:-cc} -std=c11 -O2 -Wall -Wextra -Werror -Icomponents/modem/lte_ue \
    scripts/lab/srb1/$test.c components/modem/lte_ue/s3_lte_dl.c -o "$exe"
  "$exe"
done
