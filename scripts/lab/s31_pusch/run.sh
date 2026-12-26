#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-or-later
# Offline only. Requires development headers and libraries for FFTW3f and srsRAN 4G.
set -euo pipefail
cd "$(dirname "$0")/../../.."
test_dir=scripts/lab/s31_pusch
tmp=$(mktemp -d)
trap 'rm -f "$tmp"/{sdkconfig.h,esp_attr.h,esp_heap_caps.h,encode,decode,phich,downlink,crnti,frames.bin}; rmdir "$tmp"' EXIT
printf '#define CONFIG_IDF_TARGET_ESP32S31 1\n#define CONFIG_LTE_CELL_PCI 1\n' > "$tmp/sdkconfig.h"
echo '#define DRAM_ATTR' > "$tmp/esp_attr.h"
# The host uses sdr_malloc. vecstub.c includes this IDF header even with PSRAM disabled.
: > "$tmp/esp_heap_caps.h"
# Separate programs keep the ported PHY and the upstream reference symbols isolated.
"${CC:-cc}" -O2 -g -fno-strict-aliasing -ffunction-sections -fdata-sections -Wl,--gc-sections \
  -I"$tmp" -I"$test_dir" -Icomponents/common/lte_phy -Icomponents/common/lte_phy/include -Icomponents/modem/lte_ue \
  -Icomponents/common/esp_sdr/include -Icomponents/common/sdr_os/include -Ithird_party/srsran/include \
  "$test_dir/encode.c" components/modem/lte_ue/s3_lte_attach.c \
  components/common/lte_phy/{crc,sequence,cbsegm,tc_interl_lte,rm_turbo,ra,modem_table}.c \
  components/common/lte_phy/{zc_sequence,lte_tables,mac_pdu,vecstub,pucch1a,ul_precode,pie_ref,symbol_stream}.c \
  -lfftw3f -lm -o "$tmp/encode"
"${CC:-cc}" -O2 "$test_dir/decode.c" -lsrsran_phy -lfftw3f -lm -o "$tmp/decode"
"${CC:-cc}" -O2 -g -fno-strict-aliasing -ffunction-sections -fdata-sections -Wl,--gc-sections \
  -I"$tmp" -I"$test_dir" -Icomponents/common/lte_phy -Icomponents/common/lte_phy/include \
  -Icomponents/common/esp_sdr/include -Icomponents/common/sdr_os/include -Ithird_party/srsran/include \
  "$test_dir/phich.c" components/common/lte_phy/{vecstub,sequence}.c -lm -o "$tmp/phich"
"$tmp/phich"
"$tmp/encode" > "$tmp/frames.bin"
"$tmp/decode" < "$tmp/frames.bin"
"${CC:-cc}" -O2 "$test_dir/downlink.c" -lsrsran_phy -lfftw3f -lstdc++ -lm -o "$tmp/downlink"
"${CC:-cc}" -O2 -g -fno-strict-aliasing -ffunction-sections -fdata-sections -Wl,--gc-sections \
  -I"$tmp" -I"$test_dir" -Icomponents/common/lte_phy -Icomponents/common/lte_phy/include \
  -Icomponents/common/esp_sdr/include -Icomponents/common/sdr_os/include -Ithird_party/srsran/include \
  "$test_dir/crnti.c" components/common/lte_phy/{vecstub,sequence,ra,crc,cbsegm,tc_interl_lte,turbodecoder,turbodecoder_gen}.c \
  -lfftw3f -lm -o "$tmp/crnti"
"$tmp/downlink" | "$tmp/crnti"
