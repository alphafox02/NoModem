# On-board acquisition for the wired UMTS fixture

This receiver replaces the USB timing loop in the opt-in S31 wired relay.
The regular PRACH app still starts in its command shell. Enabling the wired
mode allows a single Ethernet datagram to trigger RF access on a matching
broadcast. Use only on the isolated, attenuated lab setup with the public
test subscriber. The broadcast checks help avoid mistakes. They do not
authenticate a cell or establish permission to transmit.

The radio task owns the receiver. Supply an eight-byte aligned PSRAM block
of `acq_bytes()` bytes, plus 92,160 bytes for one interleaved signed IQ span.
The S31 allocator can return four-byte alignment by default. The task must
also own the shared BCH decoder. Free the temporary workspace before access.
The worker stack is 16 KiB in the automatic build only.

1. Capture 46,080 complex samples at 16 MS/s. Use the same filtered sample
   timestamp and signed 8-bit conversion as the host IQ dump.
2. Search the known pilot (PSC 469) over one radio frame, then track the
   peak around the predicted offset. Correct the local oscillator and
   combine data from complete slots across discontinuous captures.
3. Recover the frame numbering from the BCH header, including rollover.
   Require a unique native orientation, valid BCH CRCs, a 001-01 MIB,
   and a three-part 466-bit SIB5 at positions 10, 12 and 14 every 16 frames.
   This checks framing and scheduling. Access parameters still come from
   the fixed OpenBTS lab profile.
4. Fit the last 12 uninterrupted pilot observations. Reject stale samples,
   excessive frequency error, drift or fit residual. Predict one absolute
   target using the lab slot phase and filter delay. The regular request
   path independently checks freshness and lead time.

Run `sh components/common/umts_acquire/test/run.sh` from the NoModem root.
The test generates signed IQ with an independent Python BCH encoder and
checks the predicted timestamp, SFN rollover and rejection paths. No radio
or OpenBTS checkout is required. To exercise the C decoder under sanitizers,
append `-fsanitize=address,undefined -fno-sanitize-recover=all`.

For a private saved run with `host.log` and `capture/*-320.iq`, run
`python3 components/common/umts_acquire/test/replay.py /path/to/run`.
It reconstructs the clock query from the recorded lead time, then checks
the recovered SFN origin, slot and target against the original host log.
Keep captures and subscriber logs outside the repository.
