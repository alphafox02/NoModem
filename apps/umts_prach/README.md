# S31 Band VII PRACH probe

Experimental host-assisted test for the isolated, attenuated OpenBTS lab. It uses a fixed downlink at 2680 MHz and uplink at 2560 MHz with primary scrambling code 469, scrambling word 0, signature 13 and subchannel 1. The default build omits the software SIM. An opt-in build runs a full data-plane probe over 3G against a public test fixture: packet attach, an assigned IPv4 bearer, ICMP, UDP, DNS, TCP, HTTP over a single connection, an orderly radio release, and an experimental bounded UDP sensor-relay mode. A full UE would read the PRACH parameters from SIB5. This lab implementation uses the values checked in the local OpenBTS configuration and requires the broadcast SIB5 to reassemble.

The separate S31 Ethernet relay can opt into [on-board acquisition](../../components/common/umts_acquire/README.md).
That build queues one Ethernet packet and uses the board's own broadcast decoder
and clock to start a lab session. The relay can optionally rearm after a clean
release. This app retains the host-controlled shell.

## Build and validate

Run `sh scripts/test_umts_host.sh` from the repository root for the [offline suite](host/README.md#offline-checks).
For the default S31 firmware, load ESP-IDF master and run the following from the same root.

    cd apps/umts_prach
    idf.py --preview -DIDF_TARGET=esp32s31 build

For the optional C++ comparison, set `OPENBTS` to a built OpenBTS-UMTS tree and run
`sh components/common/umts_prach/test/run.sh` from the repository root. This checks all signatures at three scrambling indexes against the library and public sequence data. It verifies every pulse-shaped sample against an independent floating point calculation. The 25/6 interpolator includes a 25-sample group delay. Full playback uses 17,117 contiguous words, including the shaped edges. The shorter diagnostic covers the detector window only.

## Receive first

Use a unique device path for PORT. Host tools need pyserial, numpy and scipy, and a host build of beacon with the corrected BCH CRC order. The second USB port UART refers to the same board's CP2102N bridge. Opening the ports may reset the board. From this directory, the following command is receive-only and uses a new output directory.

    python3 host/survey.py output-directory /path/to/beacon 192

The console command stat reports waveform hash, current frequency and cycle counter. The iq command streams a checksum-protected, timestamped 2.88 ms snapshot. The host correlates code 469 in short coherent windows, recovers frame timing and CFO, and feeds individual SI slots to beacon. Frame numbers are valid within one uninterrupted boot only.

## Single test behavior

Only use explicit TX mode in a coordinated, isolated RF setup. host/one.py defaults to receive only. The explicit --one-conducted-test option authorizes one attempt, optionally shortened with --short. host/trace.py uses --one-short-conducted-test to require UART proof before the shorter attempt. There is no retransmission loop. A reset clears the device latch. The output directory is never reused. The board's TX driver briefly keys a calibration tone before the requested burst.

The target includes a lab-specific 42-chip offset inside OpenBTS's 100-chip search. Progress markers PR1 through PR6 indicate request accepted, entering TX setup, TX setup returned, ready to call playback, playback call returned and receive restored. PR0 is an independent UART test. A successful driver return only confirms the local operation. Verify the predicted signature, slot and frame in the receiver log. The detector can report signature 13 even with the S31 idle. These original modes stop after the preamble. The AICH extension below adds a separate mode.

## On-device acquisition indicator

The AICH extension checks Cch,256,2 at PSC 469. The first slot holds ten QPSK symbols and the second holds six. An independent CPICH timing search aligns the received chips, a pilot estimate removes phase per symbol, and projections against all 16 signatures distinguish positive, negative and absent indicators. The minimum pilot fraction, amplitude relative to pilot and squared coherence are empirical lab settings. The AICH log reports these three quantities scaled by 1000. A missing indication has sig=-1 and ai=0.

The observed lab OpenBTS scheduler defers AICH by multiples of 24 slots after the nominal five. This probe checks the two common landings at +149 and +173. It does not handle arbitrary scheduling. At 16 MS/s the 18,432-word receive span begins 512 samples before the expected start. Sample offset is relative to that lead. The timing command uses the unshifted preamble only. The device computes the AICH slots itself before receiving any network logs.

Run components/common/umts_prach/test/run-aich.sh from the repository root for the OpenBTS-based host comparison. It covers all signatures, both polarities, absent responses, noise, changing phase and frame rollover.

For receive-only verification use host/trace.py with a new output directory, the beacon path and --listen-aich. The device records 256 consecutive opportunities. The separately gated --one-full-aich-conducted-test mode issues a single full preamble in an isolated, attenuated and coordinated setup. It switches back to 2680 MHz and checks two downlink slots. Both modes use PORT and UART and require the separate UART marker. The reply command never schedules any message-part transmission.

## Receive timing

The conducted preamble test still uses the full 16-symbol decoder with a 1.152 ms capture. It cannot meet the message deadline three slots after AICH begins.

The receive-only `--listen-aich` test prepares the reference before each opportunity, captures 11,400 words into RX scratch and decodes the first ten symbols. It uses the preceding pilot offset to center the next search. The log reports decoder time in `us`, elapsed time from the nominal AICH start in `total` and the remaining portion of the 2,000 µs interval in `margin`. All three values are in microseconds. The margin excludes retuning and TX startup. A positive margin alone cannot establish that the board can send the message on time.

## Offline RACH message encoding

Run `components/common/umts_prach/test/run-message.sh` from the repository root with the same OpenBTS build. The lab TFCI 0 profile carries one 32-byte transport block per 10 ms. The encoder adds CRC and channel coding, rate matches to 600 data bits, interleaves, spreads and scrambles. It packs the resulting 38,400 complex chip phases into 9,600 bytes. The host test compares 48 frames with the OpenBTS reference and checks the recovered payload and CRC.

The caller supplies the transport block. No RRC request is constructed by the encoder. The offline `rach_render_slice` API turns packed phases into 16 MS/s signed I10/Q10 words. Sample zero is the beginning of the leading filter edge. The first chip is centered at sample 25. The 160,000-sample interval with both filter edges occupies 160,050 words. Request successive slices by absolute sample number to preserve the pulse shape across boundaries.

The host test renders a complete frame and compares it with six slices of at most 31,744 words, the current S31 reserved playback capacity. It independently evaluates the floating-point pulse, matched-filters the quantized words and recovers the coded data for the OpenBTS Viterbi and CRC comparison.

This test assumes consecutive samples with no time gaps. The current S31 driver takes ownership of the window for the entire burst. It cannot refill that window during playback. Six independent fires would introduce unmeasured gaps. Neither probe mode transmits the message part.

## Offline refill experiment

Run `components/common/umts_prach/test/run-gaps.sh` with the OpenBTS host libraries. The test compares a full frame with deliberately incomplete alternatives. The `rach_slice_plan` candidate keeps eight slices on the original 16 MS/s timeline. The first has 15,200 words, the next six have 12,800 each and the last reaches the end of the filter tail. Each 8,533 or 8,534 word gap represents about 533 µs of silence. Concatenating slices would shift the scrambling sequence relative to the cell.

The host model uses the local OpenBTS codes, TFCI selection, inverse rate matching and Viterbi decoder. It approximates the pilot search at integer chip resolution. The impaired cases include additive noise at 0 dB active sample SNR, 150 Hz residual frequency offset, random phase and up to 0.5 µs of timing error per burst. The test verifies payload and CRC. It omits gain settling, analog switching, multipath and actual playback. This is a lab experiment with missing samples. The probe does not schedule it for transmission.

## Measuring turnaround without a message part

The optional `--one-turnaround-conducted-test` mode of `host/trace.py` sends one full preamble on the isolated lab path. A positive early AICH for signature 13 at a predicted opportunity permits one additional TX initialization, including the PHY calibration tone. The session then returns to RX without starting message playback. A missing or negative response does not start that second initialization. This test is not receive-only.

The firmware records cycle counts during the second setup instead of printing UART checkpoints while timing it. `remaining_us` measures time left from the nominal 2 ms budget before any waveform copy or playback overhead. Only use a result with successful setup and RX return. Stage A includes the first tune, B pauses the ring, C and D cover the PHY reset, E and F cover the calibration tone, G through I restore front-end settings, and J completes the final tune. The host-only `python3 host/test_commands.py` checks dispatch and incompatible command combinations without opening a serial port.

## Experimental RACH message part

The standalone probe supports one explicitly requested preamble followed by at most one registration request on the isolated test cell. The mode is `--one-registration-conducted-test` in `host/trace.py`. It requires working PSRAM, the two board ports, receive timing and SIB5 checks, a fresh boot and the expected synthetic waveform digest. Reconfigure from the app defaults if an older sdkconfig has PSRAM disabled. The test has no access to a SIM or NAS credentials.

In this mode the preamble and message use digital amplitudes 10 and 12 respectively. The host checks both values at preparation time. The boot checksum still covers the original amplitude-80 standalone preamble. The firmware verifies the reduced preamble against `7e22c69e` and the concatenated eight slices against `577fb4bc`. These checks cover sample memory only. Actual RF power depends on the analog path.

The encoder prepares the slices before the timing fit. Once the preamble has played, the first slice is staged in the shared window. AICH uses a separate scratch bank. A positive signature-13 ACK in a predicted window triggers a single return to TX using the preamble calibration. This mode preserves the absolute sample positions and intentionally leaves gaps. It does not provide gapless playback. The driver extension is compiled only for this lab probe.

The REQUEST log reports setup time, tune time, successful slice count and time remaining before each scheduled start. A lost first-slice guard, insufficient time or a playback error stops the sequence. Coverage requires receiver-side logs. Completing all eight slices alone does not establish that the network received a valid request. No downlink setup processing or NAS attach follows.

## Receiving RRC Connection Setup in the isolated lab

These two additional `host/trace.py` modes require the same explicit lab coordination, synthetic identity, fresh boot, verified ports and serving cell checks as the registration mode. Both reserve about 9.3 MiB of PSRAM before arming. They were tested on the 16 MiB PSRAM board at 320 MHz with the I/Q-corrected OpenBTS receiver. Use a fresh SDK configuration as described above.

* `--one-setup-conducted-test` adds downlink capture and decoding after one successful request. It stops after the response.
* `--one-complete-conducted-test` also permits one follow-up access after a matching Setup. That second access includes another tone warm-up and preamble. It sends the SRB1 message only after its own positive AICH. There is no retry or NAS traffic. The original registration-only mode still stops after the first message.

The probe records 152 timestamped pages of 15,872 samples starting 13 ms after the first message starts. The driver can return late. The decoder uses the measured times and leaves sample gaps as erasures. It searches for CPICH near predicted frame boundaries and demodulates Cch,64,2 using a pilot estimate per 256 chips. This profile expects PSC 469, TFCI 1, a 10 ms TTI, 360 transport bits, a 12-bit CRC and rate-1/2 convolutional coding. A valid pair must be consecutive with matching RLC sequence numbers and length indicators. The board recognizes only the lab Release 3 option bitmap, fixed synthetic identity and CELL_FACH state. It extracts the transaction and temporary identifiers. Full ASN.1 verification runs on the host.

For an independent local replay, substitute the directory containing the captured pages. The optional output file contains identifiers and must stay private.

```sh
python3 -B host/test_commands.py
python3 -B host/test_fach.py
python3 -B host/fach.py /path/to/run/fach --output /private/path/setup.bin
```

The replay verifies both transport blocks independently. Compare the 58 bytes with the corresponding OpenBTS send record, or run the ASN.1 verification in the umts_ccch component. An application checksum alone cannot establish that the cell accepted Setup Complete. Confirm the cell's own RRC log for that step.

## Packet-domain request in the isolated lab

The opt-in `--one-packet-conducted-test` mode of `host/trace.py` extends the synthetic exchange through an Initial Direct Transfer. It is only for the isolated OpenBTS lab profile with the local loopback registrar. The lab uses PLMN 001-01, LAC 132, RAC 100 and a single synthetic UE. This mode never reads a SIM.

The four possible accesses are the RRC Connection Request, Setup Complete, and two separate SRB3 segments. Each includes its own calibration tone, PRACH preamble and positive AICH check before the message. Setup must match the current identity and both downlink CRCs. A missed reply, stale time prediction, failed copy or incomplete local playback stops the sequence. A completed playback only permits the next access. Check the receiver for decoded RRC and GMM messages.

The final downlink window reuses the Setup pages and exposes only counts. A positive `SRB3 ack=1` requires a CRC-valid FACH block addressed to the current C-RNTI on bearer 3 with a standalone cumulative ACK SUFI and LSN 2. Other control reports are not interpreted. The probe has no retransmission queue, no persistent connection loop and no authentication response. Raw page download is disabled in packet mode. The host tests cover missing CRCs, partial acknowledgments, other bearers and other destinations.

## Optional public lab subscriber

The default build keeps the packet probe at four accesses. An isolated test build can also reply once to the private lab's authentication request. It uses only the deterministic public COMP128v1 fixture 260. Anyone with the fixture can impersonate that test identity. Never use a personal profile or enable this option for an operational network.

To build a separate image, start in this app directory with the ESP-IDF environment active. Choose an unused build directory and configuration file.

```sh
mkdir build-public && cp sdkconfig.public-test build-public/sdkconfig &&
    idf.py --preview -B build-public -DSDKCONFIG="$PWD/build-public/sdkconfig" -DIDF_TARGET=esp32s31 build
```

Check that the new sdkconfig has CONFIG_UMTS_PUBLIC_LAB_SIM=y. For the existing isolated lab harness only, the explicit host option is `--one-public-sim-conducted-test`. The board must confirm `arm-public-sim`. Raw FACH downloads are disabled. This mode can initiate up to five separate preambles and messages. A positive AICH is required for each message.

The fifth access requires the matching initial Setup, both earlier SRB3 segments sent, a CRC-valid cumulative ACK for them and a matching CRC-valid challenge in the same receive window. A different destination, unexpected sequence, conflicting data, unrecognized control report, unsupported challenge or expired timing cancels it. Only counters and local send status are logged. Neither a local send nor an RLC ACK means the registrar accepted the response. The test ends before Security Mode and packet bearer setup.

After local playback of the public fixture response, a final receive window counts an addressed SRB3 ACK with LSN 3 and SRB2 data blocks. A positive `smc_candidate` count means only that a CRC-valid block matches the expected lab Security Mode Command framing. The probe neither authenticates this command nor changes security state. It exports no received payload and sends no further messages.

## One-shot Security Mode exchange

Only the public test build recognizes the additional host option `--one-security-conducted-test`. It requires the board to confirm `arm-security`. The five-message option retains its previous receive-only behavior after authentication. The additional mode can send a sixth AICH-gated message on SRB2, only after receiving a valid SRB3 ACK for the authentication response and verifying a matching integrity-protected command. It records aggregate downlink counters after sending Security Mode Complete. The subsequent data is not decoded. This lab mode does not complete GMM attachment or activate a packet data context.

## One-shot packet registration

The public test build also supports `--one-attach-conducted-test` with board
confirmation `arm-attach`. This mode permits a seventh AICH-gated access.
It requires Security Mode Complete, an addressed SRB2 acknowledgment and a
verified SRB3 Attach Accept for the lab routing area. A mismatch stops the
exchange. The board reports `POST_ATTACH` after playing Attach Complete.
An acknowledgment there confirms RLC delivery only. Check the SGSN for
registration before reporting a successful attach.

This probe ends after the acknowledgment window and clears session state.
It does not maintain registration, activate a PDP context or exchange IP packets.
The shorter modes retain their original stopping points.

## One-shot PDP request

On the public lab build only, `--one-pdp-conducted-test` requires the exact
`arm-pdp` confirmation. After the same seven exchanges as the attach test,
a clean SRB3 ACK (LSN 4) permits one more AICH-gated PRACH message. This
requests a dynamically assigned IPv4 address on NSAPI 5 from the lab SGSN.

`POST_PDP` reports the SRB3 acknowledgment and the first SRB2 message.
`RAB_HEADER` requires a contiguous CRC-valid reassembly, a valid MAC-I with
the next SRB2 counter and a Release 3 Radio Bearer Setup header targeting
CELL_DCH. The transaction and state are the only decoded RRC fields reported.
The probe does not apply the dedicated-channel parameters, send Radio Bearer
Setup Complete or activate a data bearer. It discards its session on exit.

## Dedicated channel measurement

After PDP activation is requested, the SF32 uplink / SF64 downlink profile
can be recognized from the integrity-verified 96-byte Radio Bearer Setup.
The receiver reads the assigned OVSF code, scrambling code, frame offset,
primary scrambling code and transaction. It counts dedicated pilot matches
on the assigned code and a comparison code using the existing FACH capture.

The public fixture also accepts `--one-dch-conducted-test` with exact board
confirmation `arm-dch`. A verified profile and matching pilot measurements
permit one contiguous 1.33 ms control transmission, using the allocated long
uplink scrambling code. The first two slots of an SF256 DPCCH format 0 frame
carry the six pilot bits, zero TFCI and alternating TPC commands. The trigger
uses the most recently measured CPICH frame boundary plus the assigned offset
and 1024 chips. The transmitter returns to downlink immediately afterward.
The remaining dedicated bearer steps require ongoing control, transport block
processing and the Radio Bearer Setup Complete transaction.

The opt-in conducted tests `--one-train-conducted-test` and
`--one-data-conducted-test` use the same assignment and pilot checks.
Their board confirmations are `arm-train` and `arm-data`. They schedule
180 slot starts over 120 ms and return to downlink. At 16 Msps the slots
alternate between 7360 and 4800 active samples. The remaining samples
are silent while the CPU refills playback SRAM. Each slot includes the
dedicated pilot search interval used by this OpenBTS receiver.

The data test places one integrity-protected Radio Bearer Setup Complete
on SRB2 in the fifth frame. The assigned uplink profile carries a 380-bit
transport block with a 16-bit CRC, rate-1/3 turbo coding, SF32 data and
SF256 control. The host test compares composite chips with OpenBTS and
runs its TFCI and turbo decoders on 32 payloads with the refill gaps.
The simulation assumes perfect synchronization and zero energy in the
gaps. On hardware, check the number of windows sent, the receiver's DCH
payload CRC and its RRC transaction result separately.

After the data sequence the probe records 152 ms of downlink and decodes
format 12 at SF64 with zero timing offset. It deinterleaves 900 soft bits,
combines 12 repetitions, decodes the turbo code and checks the 16-bit CRC.
The expected reply is a 33-byte protected SRB3 Direct Transfer in two
34-byte AM PDUs, with sequence numbers zero and one. The first carries 32
bytes and the second terminates the SDU with one byte and padding.
`PDP_ACCEPT verified=1` requires the RRC integrity check, transaction zero
and the expected IPv4 address element in Activate PDP Context Accept.
The one-data test ends after reporting the address. The packet interface
and ongoing DCH operation are separate work.

## One ICMP exchange on the lab packet bearer

The public lab build accepts `--one-echo-conducted-test` with exact device
confirmation `arm-echo`. The fixed destination is the isolated Linux
namespace at 192.0.2.2. Before use, verify that the lab has a direct veth
route to 192.0.2.0/30, with a return route for the UE pool 192.168.99.0/24
through the host. This fixture requires only local forwarding.

In echo mode each DCH sequence occupies 90 ms. Capture starts 122.5 ms
after the sequence's frame boundary. The post-TX receiver scores the
common pilot across three slots, searching up to 512 samples from the
first predicted boundary and 32 on later frames. The probe reports pilot
energy in parts per thousand and the offset in 16 MS/s samples.

After PDP integrity and pool checks the probe uses the last received
frame boundary to time the second sequence. It sends one
28-byte IPv4 ICMP Echo Request using RB5, AM sequence zero, and no PDCP
header. The probe checks the downlink transport CRC, bearer and AM framing,
both addresses, IP and ICMP checksums, Echo Reply type, identifier and
sequence. Only a matching reply produces `ICMP_ECHO matched=1`. The test
ends after the reply window. It uses one request per fresh bearer.


With the public test build and the isolated setup described above, run

    python3 host/trace.py new-output-directory /path/to/beacon --one-echo-conducted-test

This command exits with an error if the board does not report a matching
reply. The probe ends without releasing the dedicated channel. Check the
lab cell for a leftover allocation before trying another fresh session.

## Ten pings on a single bearer

In the same isolated lab, the separate opt-in series command requires a
fresh output directory and the exact board confirmation for `arm-series`.

    python3 host/trace.py new-output-directory /path/to/beacon --one-series-conducted-test

After one verified PDP accept, the board sends up to ten requests to
192.0.2.2. Each uses a new ICMP sequence and RLC sequence number. Each
verified reply permits exactly one next step. A missing reply stops the
test. The board never reattaches within this command.

The first request sequence includes an SRB3 STATUS in frame 6 for the
two PDP accept segments. Each subsequent request includes a cumulative
RB5 ACK in the space after its IP packet. A final dedicated sequence
carries RB5 STATUS after all ten replies. The host checks ten matches
and a successful local send of the final STATUS. Check the cell log to
confirm that STATUS reached the peer. The test assumes one unsegmented
AM PDU per packet in both directions. It has no retransmission queue
or channel release procedure.

## One UDP datagram using lwIP

The public lab build also accepts `--one-udp-conducted-test`. This mode
requires exact confirmation of `arm-udp`. In the isolated echo namespace,
start a single-use two-byte echo service bound to 192.0.2.2 port 39031.
Allow the UE pool on source port 39032. Use the same routing as the ping
test. With that service ready, run

    python3 host/trace.py new-output-directory /path/to/beacon --one-udp-conducted-test

After verifying the PDP address the probe adds a temporary raw IPv4
lwIP interface and binds a UDP socket on the assigned local address.
The interface accepts only the expected two-byte lab datagram from
sendto. The complete packet takes 30 bytes, which fits in one RB5
downlink PDU. The probe checks the incoming packet and checksums
before passing it to lwIP, then verifies the payload and peer returned
by recvfrom. A successful reply permits one final RB5 STATUS.

The test owns the standalone app's default route until it removes the
interface. It does not coexist with other active interfaces. The same
DCH cleanup requirements apply as for the ping test.

## Four UDP datagrams on one socket

For the isolated lab, use the same UDP endpoint with a responder that
echoes 12, 32, 64 and 128 payload bytes on port 39031. The separate
`arm-segments` option is available only in the public fixture build.

    python3 host/trace.py new-output-directory /path/to/beacon --one-segments-conducted-test

The probe binds a single socket on port 39032. Each verified reply allows
the next send. The RLC AM headers leave 45 uplink or 32 downlink bytes
before any length indicators. A full packet may span multiple radio frames.

| UDP bytes | IPv4 bytes | Uplink blocks | Downlink blocks |
|---:|---:|---:|---:|
| 12 | 40 | 1 | 2 |
| 32 | 60 | 2 | 2 |
| 64 | 92 | 3 | 3 |
| 128 | 156 | 4 | 5 |

Uplink data uses frames 4, 6, 8 and 10 as needed. The alternating
slot lengths repeat every two frames, so each data block starts with
the longer window. The four-block sequence lasts 110 ms. Shorter
sequences last 90 ms. An RB5 STATUS for the previous verified reply
goes in frame 2 of the next request. Only the first request carries
the separate SRB3 STATUS, in frame 6. The last reply gets a dedicated
STATUS sequence. The receiver allows out-of-order blocks and matching
duplicates within a single capture. It checks the length indicators,
sequence numbers and complete IP packet before handing it to lwIP.

This test allows one outstanding packet, a known reply length, one SDU
per group of PDUs and no concatenation or loss recovery across captures.
The original two-byte command is still available.

## Isolated DNS lookup with the lwIP resolver

On the public lab build only, use the isolated namespace and a DNS
responder at 192.0.2.2 port 53. The fixture answers the A question for
`s31.test` with 192.0.2.2, one compressed answer, zero TTL and no
forwarding. This test uses a fresh boot and owns the board's lwIP
instance, route and DNS cache until the test ends.

    python3 host/trace.py new-output-directory /path/to/beacon --one-dns-conducted-test

The board must confirm `arm-dns`. After the protected PDP accept,
`dns_gethostbyname` runs on the tcpip thread. Only one actual outgoing
query for the lab name can be transmitted. The probe holds its two
uplink blocks in frames 4 and 6, with the SRB3 STATUS in frame 2.
It infers the response size from the terminal RLC length indicator,
checks it against the IPv4 total length, then validates both checksums,
the endpoints, transaction ID, and question. The lwIP resolver callback
must return the expected address before the probe acknowledges RB5.
The host expects a 54-byte IPv4 query and 70-byte IPv4 reply for this
fixture. It rejects missing or cached results. The earlier UDP modes
remain available. The same channel cleanup requirements apply.

## One TCP echo on the isolated UMTS bearer

Use the opt-in public lab firmware, a fresh attachment and the existing
conducted timing setup. The TCP fixture in the s31-echo namespace listens
only on 192.0.2.2 port 39033. Run from the app directory.

    python3 host/trace.py new-output-directory /path/to/beacon --one-tcp-conducted-test

The board must confirm `arm-tcp`. After verifying PDP acceptance, it
runs one lwIP raw TCP connection from port 39034. The first turn sends
a SYN. The connected callback queues a four-byte value and half-closes
the write side, so the handshake ACK also carries data and FIN. The
read side must receive exactly the original bytes and peer EOF. The
last turn sends lwIP's final ACK and RB5 STATUS. The host requires
`TCP_ECHO matched=4 eof=1`, `TCP_FINAL_ACK tx=0` and `TCP_RESULT rc=0`.

This is a small, single-connection test. The radio only schedules those
three TCP turns. It supports consecutive AM blocks, including an ACK
and the start of another packet sharing a block. A sequence gap fails
the test. Continuous traffic, general TCP retransmission scheduling
and automatic channel release are outside this probe. Clear the DCH
on the cell after each run.

## Six round trips on one TCP connection

The separate `arm-stream` mode uses the same isolated endpoint and
requires the six-round responder in place of the one-shot helper.
Start it in the s31-echo namespace. Use the public lab firmware on a
fresh attachment and the same clock and attenuation setup as above.

    python3 host/trace.py new-output-directory /path/to/beacon --one-stream-conducted-test

The client sends 4, 12, 32, 48, 64 and 96 bytes in order. Each write
depends on the complete previous echo. The data pattern changes on
every round. The receiver compares bytes as lwIP delivers them, so
a partial read cannot advance the test. Only the last write sends FIN.
The host checks all six round markers, 256 matching bytes, EOF and the
final ACK transmission. The original `arm-tcp` mode still runs the
single four-byte test with its own responder.

This is a bounded test with one outstanding write and one outgoing
TCP segment per radio turn. If the peer window or MSS is too small,
the probe fails with EMSGSIZE. Any AM sequence gap stops the test.
The lab operator must still clear the DCH after the run.

## HTTP/1.1 on one 3G connection

Run the HTTP fixture in the s31-echo namespace on the isolated test
network in place of the TCP echo fixture. Use a fresh public lab boot
with the same conducted setup, valid beacon and cleared cell.

    python3 host/trace.py new-output-directory /path/to/beacon --one-http-conducted-test

The host requires `arm-http` confirmation. After PDP acceptance the
S31 sends sixteen different GET requests to 192.0.2.2 port 39033 on
one lwIP TCP connection. The URL contains a new eight-digit hexadecimal
value each time. The probe verifies the exact HTTP/1.1 200 OK status
line, Content-Type and Content-Length fields, header terminator and
20-byte body containing that value. The final exchange also requires
Connection: close, EOF and a successful final ACK transmission.
Only the HTTP SYN-ACK capture is shortened to 72 pages to leave
time for the first two-block GET.

The isolated HTTP mode applies the measured clock correction to
follow-up access scheduling and a two-sample offset to the message
part. It adds six pilot frames before later data turns so the peer
can reacquire the uplink. It sends two copies of each AM data block
with the same sequence number and advances the receive window by
the extra time before the first copy of the last block. This is a
bounded redundancy experiment. The period, number of copies and
capture length were selected for this peer. Check IP packet counts
at the gateway independently.

This is a fixed HTTP fixture. It requires exactly the expected headers
in order, one outbound segment per turn and in-order radio blocks.
It does not implement redirects, chunked encoding, TLS or public
Internet access.

## Experimental UDP sensor relay

The public lab image also supports a USB bridge. The PC passes a local UDP datagram to the S31 over USB.
The board uses its 3G bearer to reach the isolated responder. Each session accepts up to eight requests,
1–52 bytes each, with replies up to 128 bytes. It carries one outstanding request at a time.

Follow the [conducted setup](host/README.md#conducted-lab-only) and run the matching
`host/fixtures/ue_relay_lab.py` responder in the isolated namespace. From the host directory,
`--one-relay-conducted-test` selects the simulated sensor and verifies every transformed reply.
`--one-sensor-conducted-test` instead takes local UDP input on 127.0.0.1 port 39035.
Both options transmit. Check the release result separately from the number of delivered datagrams.
