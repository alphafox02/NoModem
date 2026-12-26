# UMTS broadcast system information

This heap-free C component reads the OpenBTS subset of TS 25.331 SystemInformation-BCH using unaligned PER. It has no radio or ASN.1 runtime dependency. All vectors hold one bit per byte in transmission order.

1. Verify the BCH CRC and pass the 246 transport bits to umts_si_decode. The returned even frame number already includes the factor of two. Each part borrows the input buffer.
2. For segmented SIBs, give umts_si_append a separate zero-initialized assembly per cell and SIB type with caller-owned storage. Up to 16 segments of 222 bits fit in 3552 bytes. Supply segments in order. Check the schedule before combining observations. Reset after loss of timing or a changed value tag. Copy completed data before reusing its storage.
3. On a complete part use umts_si_read_mib for GSM-MAP PLMN, value tag and scheduling, or umts_si_read_identity for SIB1 LAC, SIB2 URAs and SIB3 cell identity. Types are SIB-Type ordinals. Positions and periods are in radio frames.

The decoder accepts the eleven non-spare BCH payload choices and requires zero spare padding. MIB extensions and complex occurrence or predefined configuration tags are unsupported. SIB1 and SIB3 readers only inspect the identity prefix. A successful parse cannot confirm a CRC or establish frame timing. Ignore outputs on error.

Run test/run.sh from this directory. To compare against an already built OpenBTS ASN library, run the following command.

    OPENBTS_ASN="$HOME/Downloads/OpenBTS-UMTS/ASN" test/run.sh

The optional host inspector accepts 62 hex digits. Use --scanner if the final six bits are right-aligned or --uper if left-aligned.

    cc -O2 -Iinclude test/inspect.c umts_si.c -o /tmp/si-inspect
