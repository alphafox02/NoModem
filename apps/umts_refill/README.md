# S31 memory-only RACH timing experiment

This standalone ESP-IDF app runs on a PSRAM-equipped ESP32-S31 at 320 MHz. It reserves the same CPU-accessible SRAM as the PRACH lab app. No Wi-Fi or SDR driver is required. It does not change window ownership or issue a radio command.

The source tree must include `rach_slice_plan` from the refill experiment. Load ESP-IDF master and build in this directory with `idf.py --preview -DIDF_TARGET=esp32s31 build`. The results appear on the USB serial console. The test starts automatically on boot. Installing this app replaces the current app on a single-partition board.

## Interpreting the result

The app prepares eight slices in external RAM before the test. The synthetic payload is 32 bytes, each equal to 37 times the zero-based index plus 13 modulo 256. The expected host digest over the slices is `8baa397e`. Each prefix is run separately to check the last copy byte for byte. The timed trials omit those checks. They leave interrupts enabled and leave the window untouched until the simulated preceding slice ends.

The first deadline assumes 812 µs available, the median observed in a prior receive-only AICH run. Other deadlines use absolute sample positions at 16 MS/s. The two memory layouts differ only in the location of the first slice. The internal option uses an additional 60,800 bytes of contiguous internal RAM, whose availability with the radio active has not been established.

`missed` counts trials with any nonpositive copy margin. `min_slack_us` is the smallest remaining time at that slice across all 64 trials. The timer covers the copies only. This does not simulate RF tuning, ownership changes, playback startup, analog settling or radio driver memory pressure. Even zero misses would only establish that the copy schedule fits in this isolated benchmark.

## Registration payload

After the baseline trials the app reuses the allocations to render a registration request using a synthetic 15-digit counting pattern. The expected host digest is `a3ba997d`. A digest mismatch stops the test. The registration trial uses the external-only layout and leaves RF off. Both payloads are generated locally.
