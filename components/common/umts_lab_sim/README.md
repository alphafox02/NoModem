# UMTS lab software SIM

This standalone component handles the exact packet-domain Authentication and Ciphering Request emitted by the local OpenBTS-UMTS fork. It has no radio, SIM reader, profile storage, shell or provisioned subscriber. The normal umts_prach probe still ends after the SRB3 acknowledgment check.

A caller supplies a RAM-only lab subscription and selects one algorithm explicitly. COMP128v1 matches the installed OpenBTS lab helper. GSM-Milenage uses the existing Onomondo implementation and needs an operator variant parameter as well as the subscription key. Do not mix the two algorithms. The message format alone cannot tell them apart.

The parser accepts the local 22-byte GMM request with a zero reference, no equipment identity request, RAND, and a zero key sequence number. It rejects other formats including UMTS AKA requests carrying AUTN. This profile does not authenticate the network. Keep it confined to an isolated lab with disposable test subscriptions. It is unsuitable for carrier profiles.

On success only the eight NAS bytes of the reply belong in an uplink Direct Transfer. Keep the session key local. Clear the reply and subscription with the API functions once finished. The caller must supply separate input and output buffers. No SIM data belongs in Git, command-line arguments or serial logs.

## Tests

On a Linux host with a C compiler, pkg-config and libosmocore-dev, run from the repository root.

```sh
sh components/common/umts_lab_sim/test/run.sh
```

For the separate radio-off test image, activate ESP-IDF with S31 support and run the following.

```sh
cd components/common/umts_lab_sim/test/board
IDF_TARGET=esp32s31 idf.py build
```

The build runs a host reference program linked against libosmogsm. It writes expected results only for deterministic synthetic inputs into the build directory. The board compares both the response and the session key for 256 cases per algorithm and prints only the pass count and elapsed time. The board test never opens a profile or starts the modem. The host test also checks truncation, extra fields, missing inputs, unselected algorithms, blank subscription fields and erasure after errors.

The reference uses libosmogsm from the same project as the bundled COMP128 code. Compare against the actual registrar implementation separately when selecting a lab algorithm.

## Release 3 SRB3 transfer

For the lab's initial packet signalling state, feed the private 45-byte block returned by `fach_packet_pair` to `umts_lab_sim_transfer` with the same current C-RNTI. The supported message fits a single padded SN 0 AM PDU. Only an unprotected Release 3 PS Downlink Direct Transfer with the exact lab challenge is accepted. The response is one 32-byte transport block with SN 2, a poll, the 85-bit Uplink Direct Transfer and a piggybacked ACK for downlink SN 0. Only the transport block goes to the PRACH encoder. Clear the result with `umts_lab_transfer_clear`. The one-shot probe discards the session key and does not implement the next security procedure.

For the full synthetic suite, set OPENBTS to an OpenBTS-UMTS source tree with its generated ASN library built and use Python with NumPy and SciPy.

```sh
PYTHON=/usr/bin/python3 sh components/common/umts_lab_sim/test/run.sh --openbts
```

The OpenBTS encoder checks the 199-bit downlink. Its decoder reads each reply, and re-encoding must reproduce the 85 meaningful bits and padding. Eight cases also synthesize and recover a pair of FACH waveforms before preparing the uplink and rendering 160050 samples. The stand-alone radio-off board image checks the transport wrapper alongside the existing 512 SIM cases.

## Initial SRB2 integrity check

The optional one-shot Security Mode test uses the first downlink and uplink RRC sequence numbers on SRB2 after a fresh lab Authentication and Ciphering Response. It assumes the zero START values sent in the synthetic Setup Complete, Release 3 PS signalling and the exact lab capability bitmap. It does not implement rekeying, ongoing counters, ciphering or persistent security state.

The lab cell encodes the downlink command as 116 bits and uses all 15 octets including the UPER pad bits for its integrity calculation. The command is authenticated with the new lab session key before a reply can be built. Security Mode Complete carries the matching transaction, an initial activation list of four zero sequence numbers and its own uplink MAC-I. The one-shot test clears its context on exit. A production UE would retain verified state and correctly advance the counters on subsequent protected transfers.

The C UIA1 implementation is adapted from [OpenBTS-UMTS IntegrityProtect.cpp](https://github.com/PentHertz/OpenBTS-UMTS/blob/e45141ec05e0e02d78605db5d4a4e3054876bcc6/UMTS/IntegrityProtect.cpp) under AGPL-3.0-or-later, with per-call working storage, explicit erasure and no MAC logging. See the [upstream notices](https://github.com/PentHertz/OpenBTS-UMTS/blob/e45141ec05e0e02d78605db5d4a4e3054876bcc6/NOTICE) and [legal file](https://github.com/PentHertz/OpenBTS-UMTS/blob/e45141ec05e0e02d78605db5d4a4e3054876bcc6/LEGAL). The basic host test includes the published [TS 35.203 section 5.3 vector](https://www.etsi.org/deliver/etsi_ts/135200_135299/135203/18.00.00_60/ts_135203v180000p.pdf#page=17). The extended test also uses the OpenBTS ASN, UMTS and CommonLibs static libraries. See [TS 25.331 section 8.1.12](https://www.etsi.org/deliver/etsi_ts/125300_125399/125331/10.07.00_60/ts_125331v100700p.pdf#page=142) for Security Mode operation.

## First protected SRB3 exchange

The optional packet registration test accepts the lab's first protected
DownlinkDirectTransfer on SRB3 after the SRB2 exchange. It verifies MAC-I over
all 26 octets including padding, then checks the GMM Attach Accept result,
routing area (001-01, LAC 132, RAC 100) and the expected temporary identity
element. The probe does not retain the assigned identity. The first protected
RRC sequence on each direction of this bearer starts at zero in this fixture.

The reply carries a 73-bit UplinkDirectTransfer padded to ten bytes with GMM
Attach Complete on AM sequence 3, plus a STATUS acknowledgment through
sequence 1. Tests cover valid peer encodings, changed bits and a correctly
authenticated message with a mismatched routing area. These fixed layouts
apply only to the disposable lab fixture.

## Packet data request on SRB3

After a clean ACK for Attach Complete, the optional PDP probe requests
dynamic IETF IPv4 with TI 0 and NSAPI 5. It uses the peer's short three-byte
QoS profile with peak throughput code 5 (16000 octets/s). This chooses a
physical channel that fits both of the lab's configured transport block sizes.
The request uses AM sequence 4, a 145-bit UplinkDirectTransfer padded to
19 bytes and the second protected SRB3 uplink COUNT-I. The first SRB2
reply after Security Mode uses its own next counter. The verifier checks
the authenticated R3 header and state only. It supports a single contiguous
AM SDU of at most 512 bytes with no early optional fields before the state.

Host tests compare the request to the peer's generated ASN.1 decoder and
independent integrity implementation. They also encode a minimal Radio
Bearer Setup for each transaction, check a longer synthetic integrity input,
and reject incorrect sequence numbers and mutated or truncated messages.
