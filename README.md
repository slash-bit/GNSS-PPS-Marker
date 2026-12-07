# GNSS-PPS-Marker

A LilyGO T-Beam v1.1 sends one short FSK packet on every GNSS PPS edge. An RTL-SDR recording the board under test picks it up in the same capture, so every burst can be timed against UTC from the I/Q samples alone. USB buffering and the PC clock no longer matter.

The SoftRF-PlatformIO SDR tool (`tools/sdr/sdr.py analyze`) finds the markers automatically. It fits sample index to UTC and gives:

- **slot phase** of each burst to a few µs (instead of ±20 ms from PC clock + NTP);
- **the SDR's clock error** in ppm, from the sample count between markers. The RTL2832U and the R820T share one 28.8 MHz crystal, so this also corrects the carrier ppm of the board under test (used unless `--sdr-ppm` / `SDR_PPM` is given).

## Hardware

| | |
|---|---|
| board | T-Beam v1.1 (ESP32, SX1276, AXP192, u-blox NEO-6M or NEO-M8N) |
| PPS | GPIO37 (wired on the board) |
| GNSS UART | RX 34, TX 12, 9600 baud (other rates are tried at boot) |
| SX1276 | SCK 5, MISO 19, MOSI 27, NSS 18, RST 23, DIO0 26; PA_BOOST |
| power | AXP192: LDO2 = radio, LDO3 = GNSS (power-cycled at boot so the GNSS prints its banner) |

The GNSS chip is identified at boot from its banner (`$GPTXT ... HW UBX-G60xx 00040007` = u-blox 6) and from a UBX-MON-VER poll (hw `00040007` = NEO-6M, `00080000` = M8).

## On air

| | |
|---|---|
| frequency | 868.050 MHz (`MARKER_FREQ_HZ`): inside the SDR capture (868.8 ± 1.2 MHz), clear of 868.2 / 868.4 / 869.525 and of the DC spike |
| modulation | 2-FSK NRZ, 100 kbit/s, deviation ±25 kHz |
| frame | preamble `AA AA AA`, sync `2D D4 50 4D`, 14-byte payload: 168 bits = 1.68 ms |
| power | 2 dBm on PA_BOOST (`MARKER_PA_DBM`, 2..17). Use a dummy load or attenuator on the bench |
| timing | the packet starts about 60–70 µs after the PPS rising edge, well before the FLARM / ADS-L slots (400–1200 ms) |

Payload (little-endian unless stated):

| byte | field |
|---|---|
| 0–1 | `'P' 'M'` |
| 2 | format version (1) |
| 3 | flags: bit 0 UTC valid, bit 1 GNSS fix |
| 4–7 | UTC (unix seconds) of **this** PPS edge |
| 8–9 | edge counter since boot |
| 10 | satellites used |
| 11 | edge → first preamble bit in µs, measured on the previous packet (255 = unknown) |
| 12–13 | CRC-16/CCITT (init 0xFFFF) over bytes 0–11, big-endian |

A marker is sent only when the last `$GxRMC` has status `A` and a whole second (`hhmmss.00`). The RMC that follows edge *n* labels edge *n*, so edge *n*+1 = that time + 1 s.

## How the timing works

1. After each edge the next packet is built, written to the FIFO, and the radio is put in FSTX (synthesizer on, PLL locked).
2. 10 ms before the expected edge, interrupts are disabled on that core and GPIO37 is polled.
3. On the rising edge, one SPI write sets RegOpMode = TX (about 3 µs). The SX1276 starts in 5 µs + 1.25 × PaRamp + ½ bit, about 60 µs in total.
4. DIO0 (PacketSent) is polled. (PacketSent − edge − airtime) is the edge-to-RF latency. It goes into byte 11 of the next packet, so the SDR fit corrects for it.

Jitter of the edge-to-RF delay should be a few µs. Check the spread of byte 11 on the serial log.

## Serial output (115200)

```
$PPSM,<edge>,<UTC>,<utc valid>,<sats>,<edge->RF us>,<SPI us>,<ESP32 clock ppm>,<RMC ms after edge>
$PPSE,<edge>,<UTC>,<sats>,<ESP32 ppm>,<why no marker>
# ...   comments, GNSS banner, MON-VER
```

Keys: `?` status, `x` TX on/off, `n` NMEA echo, `v` poll GNSS version.

## Build / flash

```
pio run -t upload        # COM5 in platformio.ini
pio device monitor
```

## Regulatory note

868.0–868.6 MHz allows 1 % duty cycle at 25 mW; this sends 1.68 ms per second (0.17 %). With ±25 kHz deviation at 100 kbit/s the signal is about 150 kHz wide, so its lower edge reaches just below 868.0 MHz. Keep it to the bench: lowest power, a dummy load or a short wire next to the SDR.
