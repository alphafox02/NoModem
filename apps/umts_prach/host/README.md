# Host tools for the S31 UMTS lab

## Offline checks

From the repository root, run `sh scripts/test_umts_host.sh` with a GNU C11 compiler, Python 3, NumPy, SciPy and pyserial. The UDP relay tests use IPv4 loopback. No board, radio, OpenBTS tree or ESP-IDF installation is needed. This builds the host decoder and runs the C and Python regression tests. The fixed lab vectors cover selected messages and the preamble. The optional OpenBTS comparisons cover more cases and check interoperability independently.

To run only the broadcast decoder checks from this directory, use the following commands.

    ./build-beacon.sh
    python3 -B test_beacon.py
    sh ../../../components/common/umts_si/test/run.sh

Use `build/beacon SINGLE_SCAN.log` on a saved scan. The input contains individual slot observations with a common, unwrapped frame origin. A folded dump cannot preserve the original frame number. The decoder links the BCH and system information readers from this checkout. The optional cross-check with the OpenBTS encoder is documented in the umts_si README.

## Conducted lab only

The scripts in `fixtures/` serve the isolated lab address 192.0.2.2. Run one matching script in the existing test namespace. They do not provision a subscriber or configure routing. The UDP echo and segmentation tests share UDP port 39031. The DNS responder uses UDP 53. TCP echo, TCP stream and HTTP share TCP port 39033. The HTTP server allows six connections within 20 minutes and checks request formatting. Restart it when exhausted.

The live test requires a shielded, attenuated connection, a provisioned test cell, an opt-in probe build and an idle channel. Set PORT to the board USB serial device and UART to the independent UART0 adapter on the same board. The host needs pyserial and the dependencies of the capture scripts. This command transmits and creates a fresh recording directory.

    python3 -B trace.py NEW_RECORDING build/beacon --one-release-conducted-test

The release test checks 16 HTTP 200 responses with matching tokens on one TCP connection, EOF, the final ACK and an authenticated release exchange. Confirm the peer also received Release Complete, disconnected the bearer and stopped dedicated-channel processing while its clock continued. Stop between attempts if the cell holds the channel. Keep raw captures, subscriber profiles and full logs out of the repository.
