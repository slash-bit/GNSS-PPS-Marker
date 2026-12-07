# GNSS-PPS-Marker

[![Version](https://img.shields.io/github/v/tag/slash-bit/GNSS-PPS-Marker?label=version&sort=semver)](https://github.com/slash-bit/GNSS-PPS-Marker/tags)
[![License: GPL v3](https://img.shields.io/badge/license-GPLv3-blue.svg)](LICENSE)
[![PlatformIO](https://img.shields.io/badge/built%20with-PlatformIO-orange?logo=platformio)](https://platformio.org)
[![Platform: ESP32](https://img.shields.io/badge/platform-ESP32-E7352C?logo=espressif&logoColor=white)](https://www.espressif.com/en/products/socs/esp32)
[![Board: LilyGO T-Beam v1.1](https://img.shields.io/badge/board-LilyGO%20T--Beam%20v1.1-2ea44f)](https://github.com/Xinyuan-LilyGO/LilyGo-LoRa-Series)
[![Band: 868 MHz](https://img.shields.io/badge/band-868%20MHz%20SRD-lightgrey)](#regulatory-note)
[![Ko-fi](https://img.shields.io/badge/Ko--fi-buy%20me%20a%20coffee-FF5E5B?logo=ko-fi&logoColor=white)](https://ko-fi.com/vladbelayev)

A GNSS-locked time marker for SDR recordings. On every GNSS PPS (pulse-per-second) edge, a LilyGO T-Beam transmits one short FSK packet that carries the UTC second of that edge. An RTL-SDR that records the device under test picks up the markers in the same capture. Every burst in the recording can then be timed against UTC **to about 1 µs, from the I/Q samples alone**. The PC clock, NTP and USB buffering drop out of the measurement.

## Why it exists

This marker is part of an SDR test bench for **electronic conspicuity (EC) devices**: the small 868 MHz transmitters that gliders, paragliders, light aircraft and drones carry so they can see each other. Examples are FLARM, ADS-L (EASA SRD860), OGN, FANET and the open-source SoftRF family of firmware (for example on the Seeed T1000-E and MeshTracker X1).

These protocols share the 868 MHz band by **time slots locked to GNSS time**. For FLARM and ADS-L, slot 0 is 400–800 ms after the UTC second on 868.2 MHz, and slot 1 is 800–1200 ms on 868.4 MHz. A device that opens its slot a few tens of milliseconds early or late collides with traffic it should avoid and breaks the protocol, so slot timing has to be checked on air.

The test bench records the band with an RTL-SDR and decodes every burst: sync word, CRC, decoded fields, carrier frequency and slot timing. Without a time reference in the recording, slot phase was only known to about ±20 ms. The I/Q samples carry no timestamps, the capture start is known only from the PC clock, and USB buffering adds tens of milliseconds of uncertainty. Sending PPS to the PC over serial does not help, for the same reason. The reference has to be **inside the RF recording**, and that is what this transmitter provides.

Any SDR that records 868.05 MHz along with the device under test can use the markers: an RTL-SDR with `rtl_sdr`, an Airspy, a HackRF or similar. The analysis tool used with this project will be published in its own repository; until then, [Using the markers in your own analysis](#using-the-markers-in-your-own-analysis) describes the steps. With two or more markers in a capture, the analysis:

- fits sample index to UTC, so every burst gets an exact UTC time and slot phase, and the slot tolerance tightens from ±20 ms to ±2 ms;
- measures the SDR's own clock error in ppm from the sample count between markers. On the RTL-SDR Blog V3 the RTL2832U sample clock and the R820T tuner LO share one 28.8 MHz TCXO, so the same figure corrects the measured **carrier frequency** of the device under test to about ±0.1–0.2 ppm;
- detects and corrects samples dropped by USB overruns (they show as a step in the marker times).

Typical results it produced on the bench:

- one board's slot timing measured 36.7 ms early (its slots were timed from NMEA sentence arrival). After a firmware fix it measured +3.8 ms;
- another device's ADS-L bursts were seen alternating between slot 0 and slot 1, with margins of 24 ms or more from every slot edge.

## Hardware

| part | details |
|---|---|
| board | [LilyGO T-Beam v1.1](https://github.com/Xinyuan-LilyGO/LilyGo-LoRa-Series): ESP32-D0WDQ6, Semtech SX1276 radio, AXP192 power management |
| GNSS | u-blox NEO-M8N (UBX-M8030, tested) or NEO-6M, which LilyGO also fitted. The firmware identifies the chip at boot from its banner and a UBX-MON-VER poll |
| PPS source | the GNSS module's timepulse output, wired on the T-Beam PCB to **GPIO37**. The rising edge is the start of the UTC second, as labelled by the following `$GxRMC` sentence |
| GNSS UART | RX GPIO34, TX GPIO12. 9600 baud by default; 38400, 115200, 57600 and 4800 are tried at boot in case another firmware saved a different rate |
| SX1276 | SCK 5, MISO 19, MOSI 27, NSS 18, RST 23, DIO0 26; PA_BOOST output |
| power | AXP192: LDO2 = radio, LDO3 = GNSS. The GNSS is power-cycled at boot so it prints its banner |
| antenna | 868 MHz antenna or, better on the bench, a 50 Ω dummy load or attenuator (see [Regulatory note](#regulatory-note)) |

The receiving side used with it is an **RTL-SDR Blog V3** (R820T2 tuner, 1 ppm TCXO) with a 50 Ω dummy load on its input. It is tuned to 868.8 MHz at 2.4 MS/s, so one capture covers 868.05 (marker), 868.2, 868.4 and 869.525 MHz. The T-Beam sits about a metre from the stick, next to the device under test. Any SDR that covers 868.05 MHz with about 200 kHz of bandwidth will receive the marker.

## What it transmits

| | |
|---|---|
| frequency | **868.050 MHz** (`MARKER_FREQ_HZ`). Inside the SDR capture, clear of the 868.2 / 868.4 / 869.525 MHz EC channels and of the SDR's DC spike at the centre |
| modulation | **2-FSK, NRZ** (no Manchester, no whitening), **100 kbit/s**, deviation **±25 kHz**, no Gaussian shaping |
| frame | preamble `AA AA AA`, sync word `2D D4 50 4D`, 14-byte payload. 21 bytes = 168 bits = **1.68 ms** on air |
| rate | one packet per PPS edge (1 per second), 0.17 % duty cycle |
| power | **2 dBm** on PA_BOOST (`MARKER_PA_DBM`, 2–17 dBm) |

A marker is sent only when the last `$GxRMC` sentence has status `A` (valid fix) and a whole-second time (`hhmmss.00`). The firmware never transmits a marker without a valid UTC label.

### Payload

Little-endian unless stated.

| byte | field |
|---|---|
| 0–1 | `'P' 'M'` |
| 2 | payload format version (currently 1) |
| 3 | flags: bit 0 = UTC valid, bit 1 = GNSS fix |
| 4–7 | UTC of **this** PPS edge, unix seconds |
| 8–9 | edge counter since boot |
| 10 | satellites used |
| 11 | edge-to-RF delay in µs, **measured on the previous packet** (255 = unknown) |
| 12–13 | CRC-16/CCITT (poly 0x1021, init 0xFFFF) over bytes 0–11, big-endian |

The RMC sentence that follows edge *n* labels edge *n*, so edge *n*+1 is that time + 1 s.

## Timing: how soon after the PPS edge, and how variable

**The RF starts 80 µs after the PPS rising edge (79 or 81 µs), with a spread of about ±1 µs.** The delay is measured on every packet and sent in the next one, so a receiver can remove it edge by edge.

How the firmware keeps the path short and fixed:

1. After each edge the next packet is built and written to the SX1276 FIFO. The radio is put in FSTX mode (synthesizer on, PLL locked) and waits.
2. 10 ms before the expected edge, interrupts are disabled on that ESP32 core and GPIO37 is polled in a tight loop (the timestamp is the CPU cycle counter, 240 MHz).
3. On the rising edge, one SPI write sets RegOpMode = TX. That takes 3–5 µs after the edge.
4. The SX1276 then ramps up: datasheet 5 µs + 1.25 × PaRamp (40 µs) + ½ bit, about 60 µs. Measured, it is a fixed **76 µs** from the end of the SPI write to the first preamble bit.
5. DIO0 (PacketSent) is polled. (PacketSent − edge − 1680 µs air time) is the edge-to-RF delay. It goes into byte 11 of the next packet and onto the serial line.

Measured on 63 consecutive packets (7 Dec 2026):

| | value |
|---|---|
| edge → RF start | 81 µs ×32, 79 µs ×29, 78 µs ×2; mean 79.98 µs, standard deviation 1.05 µs |
| pattern | alternates every second: 81, 79, 81, 79… |
| edge → SPI write done | 5 µs ×32, 3 µs ×31, in lockstep with the line above |
| ESP32 clock vs GNSS | +3 to +4 ppm (from the cycle count between edges) |

The 2 µs alternation comes entirely from the ESP32 side, before the SPI write completes; after that the radio adds a constant delay. It is real: the SDR sees it on air too.

Seen from the SDR, after each marker's own measured delay is removed, the UTC fit has a residual of **0.5–1.1 µs rms (1.4 µs max)** over 15–60 s captures. Measurement limits:

- the delay is measured with 1 µs resolution (rounded down);
- the last marker in a capture has no following packet to carry its delay, so a receiver should use the median (about 1 µs extra error);
- any error in the computed 1680 µs air time would be a fixed offset common to all markers. It moves every UTC time by the same amount and does not affect intervals.

For slot-timing work, where the tolerances are milliseconds, the marker is about 1000 times finer than needed.

## Serial output (115200 baud)

```
$PPSM,<edge>,<UTC>,<utc valid>,<sats>,<edge->RF us>,<SPI us>,<ESP32 clock ppm>,<RMC ms after edge>
$PPSE,<edge>,<UTC>,<sats>,<ESP32 ppm>,<why no marker>
# ...   comments: version banner, GNSS banner, MON-VER, status
```

`$PPSM` is printed for every marker sent, and `$PPSE` for an edge without a marker (no fix yet, TX off, radio fault).

Keys: `?` status, `x` TX on/off, `n` NMEA echo on/off, `v` poll GNSS version.

Open the port **without DTR/RTS** (for example `pio device monitor --dtr 0 --rts 0`, or pyserial with `dtr=False, rts=False` set before `open()`). Otherwise opening the port resets the ESP32 and the markers stop until the GNSS has a fix again.

## Build and flash

The project uses [PlatformIO](https://platformio.org) (Arduino framework on `espressif32@6.12.0`). It runs from the VS Code extension or the `pio` command line.

```
git clone https://github.com/slash-bit/GNSS-PPS-Marker.git
cd GNSS-PPS-Marker
pio run -t upload                    # PlatformIO picks the serial port; add --upload-port <port> to choose
pio device monitor --dtr 0 --rts 0   # add --port <port> to choose
```

Build options in `platformio.ini`:

| flag | default | meaning |
|---|---|---|
| `MARKER_FREQ_HZ` | `868050000UL` | marker carrier frequency |
| `MARKER_PA_DBM` | `2` | output power on PA_BOOST, 2–17 dBm |
| `FW_VERSION` | `"1.0.0"` | version printed at boot |

`tool-esptoolpy@1.40501.0` is pinned, because esptool 4.9 needs the `intelhex` Python module, which PlatformIO's bundled Python does not include.

Tip: before flashing, back up the T-Beam's existing firmware with `esptool.py read_flash 0 0x400000 backup.bin`.

## Using the markers in your own analysis

1. Channelise the capture to 868.05 MHz and FM-demodulate it. Correlate against the sync word `2D D4 50 4D` (NRZ, 10 samples per bit at 1 MS/s), taking the sub-sample peak position.
2. Slice the 14 payload bytes and check the CRC. Keep the UTC (bytes 4–7) and the delay of the *previous* marker (byte 11).
3. For each marker, RF start sample = sync position − 56 bits (preamble + sync). The edge's sample is that minus its own delay, which is carried in the next packet. Its UTC is bytes 4–7.
4. Fit sample → UTC with a straight line. The slope gives the SDR clock error in ppm, and the residual should be about 1 µs. A step of tens to hundreds of µs between two markers means the SDR dropped samples; fit one rate with a separate offset per segment.

## Versioning

The firmware follows [semantic versioning](https://semver.org). The version is set by `FW_VERSION` in `platformio.ini`, printed on the first serial line at boot, and tagged in git as `vX.Y.Z`. Changes are listed in [CHANGELOG.md](CHANGELOG.md).

The on-air payload has its own **format version** (byte 2). It changes only when the payload layout changes, and a receiver should reject format versions it doesn't know.

## Regulatory note

In Europe, 868.0–868.6 MHz (ERC/REC 70-03 band h1.4) allows 25 mW e.r.p. at a 1 % duty cycle; this transmitter sends 1.68 ms per second (0.17 %) at 2 dBm. With ±25 kHz deviation at 100 kbit/s the signal is about 150 kHz wide, so its lower edge reaches just below 868.0 MHz. **Keep it on the bench:** lowest power, and a dummy load, an attenuator or a short wire next to the SDR. Check your own local regulations before transmitting.

## Support

If this project is useful to you, you can [buy me a coffee on Ko-fi](https://ko-fi.com/vladbelayev).

## License

Copyright (C) 2026 slash-bit.

This program is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version. See [LICENSE](LICENSE).
