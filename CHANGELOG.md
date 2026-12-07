# Changelog

All notable changes are listed here. The project follows [semantic versioning](https://semver.org). The on-air payload format version (byte 2 of the packet) is tracked separately and noted where it changes.

## [1.0.0] - 2026-12-07

First public release. Payload format version 1.

- One 2-FSK packet (868.050 MHz, 100 kbit/s, ±25 kHz, 1.68 ms) on every GNSS PPS rising edge. It carries the UTC of the edge, the edge counter, the satellite count and the edge-to-RF delay measured on the previous packet, protected by CRC-16/CCITT.
- The radio waits in FSTX and starts on a single SPI write from a polled, interrupts-off edge catch. The edge-to-RF delay is 79/81 µs with a spread of about ±1 µs.
- The GNSS chip (u-blox 6 / M8) is identified from its boot banner and UBX-MON-VER. The GNSS baud rate is auto-detected.
- `$PPSM` / `$PPSE` serial lines, plus serial commands for status, TX on/off, NMEA echo and GNSS version.
- The firmware version (`FW_VERSION`) is printed at boot.

[1.0.0]: https://github.com/slash-bit/GNSS-PPS-Marker/releases/tag/v1.0.0
