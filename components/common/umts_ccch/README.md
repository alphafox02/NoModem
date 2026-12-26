# Initial UMTS registration request

`umts_ccch_registration` writes one 32-byte transport block for the local OpenBTS TFCI 0 profile. It emits the FDD RACH CCCH target channel type, then an unaligned PER UL-CCCH RRC Connection Request using the decimal IMSI form of the initial identity. The cause is registration. The request includes no optional measurements or extensions and the remainder is zero-padded. A 15-digit input occupies 80 bits including the two MAC bits. The length check implements the ASN.1 grammar, not subscriber validation.

The firmware encoder uses only portable C. Test fixtures generate synthetic digits. The reference decoder stays on the host. The component has no SIM access and does not start radio operations.

## Verification

Set `OPENBTS` to a built OpenBTS-UMTS checkout containing the generated ASN.1 headers, libRRCASN, libUMTS and libcommon. The default is `$HOME/Downloads/OpenBTS-UMTS`. From the repository root run

    components/common/umts_ccch/test/run.sh
    components/common/umts_prach/test/run-gaps.sh
    components/common/umts_prach/test/run-gaps.sh --ccch

The first test uses OpenBTS's generated decoder and encoder on all supported digit lengths. It checks the decoded fields, exact bit consumption, padding and invalid input. The second runs the existing random transport blocks. The third uses synthetic registration requests in the same channel model, checks the recovered CRC and bytes, and passes the recovered block to the ASN.1 decoder. This model omits real radio switching and the live network state machine.

## Lab Setup Complete

`umts_setup_complete` packs a seven-byte UPER Setup Complete into SRB1 UM sequence zero with explicit SDU start, length and padding. The UE uses its new C-RNTI and the transaction from the current Setup. This synthetic first-access profile assumes fresh state in both CN domains and omits the optional capabilities. It does not implement a general RLC transmitter or NAS registration.

`sh test/run.sh` also compares all four transactions with the generated OpenBTS encoder. To validate a locally recovered Setup from the probe with the independent generated ASN.1 decoder, run from this component with OPENBTS set.

```sh
cc -std=gnu11 -O2 -isystem "$OPENBTS/ASN/o" test/verify_setup.c "$OPENBTS/ASN/.libs/libRRCASN.a" -lm -o /tmp/check-setup
/tmp/check-setup < /private/path/setup.bin
```

The checker verifies Release 3, the synthetic identity, CELL_FACH, the transaction and C-RNTI locations, and exact UPER round trip. Build it with assertions enabled.

## Synthetic packet request

The fixed lab encoder writes a packet-only GMM Attach Request following TS 24.008 sections 9.4.1 and 10.5.5.12a. It uses the same generated identity as the RRC exchange. Its old routing area field is a lab fixture, with no stored temporary identity. The unaligned PER Initial Direct Transfer is 269 bits, padded to 34 bytes. The first SRB3 acknowledged-mode PDU carries 27 bytes. The second carries seven bytes plus the length and padding indicators and requests status. This covers only the initial pair of sequence numbers on a fresh bearer.

The packet test in `sh test/run.sh` rebuilds the two blocks, checks their headers, decodes the RRC payload with the generated OpenBTS ASN.1 library, checks the PS domain and the synthetic NAS fields and compares the UPER re-encoding byte for byte.
