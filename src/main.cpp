// GNSS PPS marker transmitter (LilyGO T-Beam v1.1: ESP32 + SX1276 + u-blox NEO-6M / NEO-M8N)
// Copyright (C) 2026 slash-bit. GPL-3.0-or-later, see LICENSE.
//
// On every GNSS PPS rising edge the SX1276 sends one short FSK packet that
// carries the UTC second of that edge. An RTL-SDR records it next to the
// board under test, so every burst in the capture can be timed against UTC
// from the samples alone (no USB / NTP uncertainty). Format: README.md.
//
// Timing path: the packet is loaded into the FIFO and the radio waits in
// FSTX (PLL locked). About 10 ms before the expected edge, interrupts are
// disabled on this core and the PPS pin is polled; on the edge one SPI
// write switches FSTX -> TX. DIO0 (PacketSent) is then polled, so the
// edge-to-RF latency is measured on every packet and sent in the next one.

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include "soc/gpio_reg.h"
#include "soc/gpio_struct.h"

#ifndef FW_VERSION
#define FW_VERSION "dev"
#endif
#ifndef MARKER_FREQ_HZ
#define MARKER_FREQ_HZ 868050000UL
#endif
#ifndef MARKER_PA_DBM
#define MARKER_PA_DBM 2
#endif

// ---------------------------------------------------------------- T-Beam v1.1 pins
static const int PIN_SDA = 21, PIN_SCL = 22;
static const int PIN_GPS_RX = 34, PIN_GPS_TX = 12;
static const int PIN_PPS = 37;
static const int PIN_SCK = 5, PIN_MISO = 19, PIN_MOSI = 27, PIN_NSS = 18, PIN_RST = 23;
static const int PIN_DIO0 = 26;

static const uint8_t AXP192_ADDR = 0x34;

// ---------------------------------------------------------------- marker format
static const uint32_t BITRATE = 100000;          // NRZ 2-FSK
static const uint32_t FDEV_HZ = 25000;
static const uint8_t PREAMBLE_LEN = 3;           // 0xAA bytes
static const uint8_t SYNC[4] = {0x2D, 0xD4, 0x50, 0x4D};
static const uint8_t PAYLOAD_LEN = 14;
static const uint32_t AIR_BITS = (PREAMBLE_LEN + sizeof(SYNC) + PAYLOAD_LEN) * 8;
static const uint32_t AIR_US = AIR_BITS * 1000000UL / BITRATE;

static const uint32_t ARM_BEFORE_US = 10000;     // start polling 10 ms before the edge
static const uint32_t SPIN_MAX_US = 40000;       // give up 30 ms after the expected edge

// ---------------------------------------------------------------- state
static bool axp_ok = false, radio_ok = false, tx_on = true, nmea_echo = false;
static bool have_edge = false;
static uint32_t edge_n = 0;                      // edges seen since boot
static uint32_t edge_us = 0;                     // micros() at the last edge
static uint32_t edge_cc = 0;                     // CPU cycle count at the last edge
static int32_t edge_dt_ppm = 0;                  // ESP32 clock vs GNSS (from the edge period)
static uint32_t last_lat_us = 0xFFFF;            // edge -> RF start, measured on the last packet
static uint32_t last_spi_us = 0;
static uint32_t sent = 0, missed = 0;

// time of the last good RMC and which edge it labels
static bool rmc_valid = false, rmc_whole = false;
static uint32_t rmc_epoch = 0, rmc_edge_n = 0, rmc_ms_after_edge = 0;
static uint8_t sats = 0, fixq = 0;
static uint32_t nmea_lines = 0;

static String gps_hw = "?", gps_sw = "?", gps_mod = "";

// ---------------------------------------------------------------- AXP192
static void axp_write(uint8_t reg, uint8_t v) {
    Wire.beginTransmission(AXP192_ADDR);
    Wire.write(reg);
    Wire.write(v);
    Wire.endTransmission();
}

static uint8_t axp_read(uint8_t reg) {
    Wire.beginTransmission(AXP192_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom((int)AXP192_ADDR, 1);
    return Wire.available() ? Wire.read() : 0;
}

// LDO2 = SX1276, LDO3 = GNSS, DCDC1 = 3V3 rail; DCDC3 (ESP32) is left alone.
static void power_up() {
    Wire.begin(PIN_SDA, PIN_SCL);
    Wire.beginTransmission(AXP192_ADDR);
    axp_ok = Wire.endTransmission() == 0;
    if (!axp_ok) {
        Serial.println("# AXP192 not found (T-Beam v0.7?): assuming rails are on");
        return;
    }
    axp_write(0x28, 0xFF);                       // LDO2 = LDO3 = 3.3 V
    uint8_t r = axp_read(0x12);
    axp_write(0x12, (r | 0x05) & ~0x08);         // radio on, GNSS off ...
    delay(300);
    axp_write(0x12, r | 0x0D);                   // ... and on: its boot banner names the chip
    Serial.printf("# AXP192 ok, power reg 0x12 = 0x%02X\n", axp_read(0x12));
}

// ---------------------------------------------------------------- SX1276 (FSK, raw registers)
static uint8_t rf_read(uint8_t reg) {
    SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
    digitalWrite(PIN_NSS, LOW);
    SPI.transfer(reg & 0x7F);
    uint8_t v = SPI.transfer(0);
    digitalWrite(PIN_NSS, HIGH);
    SPI.endTransaction();
    return v;
}

static void rf_write(uint8_t reg, uint8_t v) {
    SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
    digitalWrite(PIN_NSS, LOW);
    SPI.transfer(reg | 0x80);
    SPI.transfer(v);
    digitalWrite(PIN_NSS, HIGH);
    SPI.endTransaction();
}

static void rf_write_fifo(const uint8_t *d, size_t n) {
    SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
    digitalWrite(PIN_NSS, LOW);
    SPI.transfer(0x80);
    for (size_t i = 0; i < n; i++) SPI.transfer(d[i]);
    digitalWrite(PIN_NSS, HIGH);
    SPI.endTransaction();
}

enum { MODE_SLEEP = 0, MODE_STDBY = 1, MODE_FSTX = 2, MODE_TX = 3 };

static void rf_mode(uint8_t m) { rf_write(0x01, m); }   // FSK, HF port, LowFrequencyModeOn = 0

static bool radio_init() {
    pinMode(PIN_NSS, OUTPUT);
    digitalWrite(PIN_NSS, HIGH);
    pinMode(PIN_RST, OUTPUT);
    digitalWrite(PIN_RST, LOW);
    delay(2);
    digitalWrite(PIN_RST, HIGH);
    delay(10);
    SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_NSS);
    uint8_t ver = rf_read(0x42);
    Serial.printf("# SX127x RegVersion = 0x%02X%s\n", ver, ver == 0x12 ? " (SX1276)" : " (unexpected)");
    if (ver != 0x12) return false;

    rf_mode(MODE_SLEEP);                         // LongRangeMode can only change in sleep
    rf_mode(MODE_SLEEP);
    rf_mode(MODE_STDBY);

    uint16_t br = 32000000UL / BITRATE;
    rf_write(0x02, br >> 8);
    rf_write(0x03, br & 0xFF);
    rf_write(0x5D, 0);                           // BitRateFrac
    uint16_t fd = (uint16_t)(((uint64_t)FDEV_HZ << 19) / 32000000ULL);
    rf_write(0x04, fd >> 8);
    rf_write(0x05, fd & 0xFF);
    uint32_t frf = (uint32_t)(((uint64_t)MARKER_FREQ_HZ << 19) / 32000000ULL);
    rf_write(0x06, frf >> 16);
    rf_write(0x07, frf >> 8);
    rf_write(0x08, frf);

    int p = constrain(MARKER_PA_DBM, 2, 17);
    rf_write(0x09, 0x80 | (p - 2));              // PA_BOOST, Pout = 2 + OutputPower
    rf_write(0x0A, 0x09);                        // no shaping, PaRamp 40 us

    rf_write(0x25, 0);                           // preamble length
    rf_write(0x26, PREAMBLE_LEN);
    rf_write(0x27, 0x10 | (sizeof(SYNC) - 1));   // SyncOn, preamble 0xAA, 4-byte sync
    for (size_t i = 0; i < sizeof(SYNC); i++) rf_write(0x28 + i, SYNC[i]);
    rf_write(0x30, 0x00);                        // fixed length, no whitening, no CRC (ours)
    rf_write(0x31, 0x40);                        // packet mode
    rf_write(0x32, PAYLOAD_LEN);
    rf_write(0x35, 0x80 | 0x0F);                 // TxStartCondition = FifoNotEmpty
    rf_write(0x40, 0x00);                        // DIO0 = PacketSent

    rf_write(0x3B, rf_read(0x3B) | 0x40);        // image calibration at this frequency
    uint32_t t0 = millis();
    while ((rf_read(0x3B) & 0x20) && millis() - t0 < 20) {}
    Serial.printf("# radio: %.3f MHz, %u kbit/s, dev %u kHz, %d dBm PA_BOOST, %u bits = %u us on air\n",
                  MARKER_FREQ_HZ / 1e6, (unsigned)(BITRATE / 1000), (unsigned)(FDEV_HZ / 1000), p,
                  (unsigned)AIR_BITS, (unsigned)AIR_US);
    return true;
}

// ---------------------------------------------------------------- CRC / time helpers
static uint16_t crc_ccitt(const uint8_t *d, size_t n) {
    uint16_t c = 0xFFFF;
    while (n--) {
        c ^= (uint16_t)(*d++) << 8;
        for (int i = 0; i < 8; i++) c = (c & 0x8000) ? (c << 1) ^ 0x1021 : c << 1;
    }
    return c;
}

static int32_t days_from_civil(int y, unsigned m, unsigned d) {
    y -= m <= 2;
    const int era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = (unsigned)(y - era * 400);
    const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + (int32_t)doe - 719468;
}

static void fmt_utc(uint32_t e, char *out) {
    int32_t z = e / 86400 + 719468;
    uint32_t s = e % 86400;
    int era = z / 146097;
    unsigned doe = z - era * 146097;
    unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    int y = yoe + era * 400;
    unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    unsigned mp = (5 * doy + 2) / 153;
    unsigned d = doy - (153 * mp + 2) / 5 + 1;
    unsigned m = mp + (mp < 10 ? 3 : -9);
    y += m <= 2;
    sprintf(out, "%04d-%02u-%02uT%02u:%02u:%02uZ", y, m, d, s / 3600, (s / 60) % 60, s % 60);
}

// UTC second of edge n, from the last RMC (which labels the edge before it)
static bool utc_of_edge(uint32_t n, uint32_t *e) {
    if (!rmc_valid || !rmc_whole || n < rmc_edge_n || n - rmc_edge_n > 3) return false;
    *e = rmc_epoch + (n - rmc_edge_n);
    return true;
}

// ---------------------------------------------------------------- GNSS input (NMEA + UBX)
static char line[128];
static size_t line_n = 0;

static int split(char *s, char **f, int max) {
    int n = 0;
    f[n++] = s;
    for (; *s && n < max; s++)
        if (*s == ',' || *s == '*') { *s = 0; f[n++] = s + 1; }
    return n;
}

static void on_nmea(char *s) {
    // checksum
    char *star = strrchr(s, '*');
    if (!star || strlen(star) < 3) return;
    uint8_t c = 0;
    for (char *p = s + 1; p < star; p++) c ^= (uint8_t)*p;
    if (c != strtoul(star + 1, nullptr, 16)) return;
    nmea_lines++;
    if (nmea_echo) Serial.println(s);
    if (strstr(s, "TXT,")) {                     // boot banner: "HW UBX-G60xx 00040007" etc.
        Serial.print("# GNSS ");
        Serial.println(s);
        const char *hw = strstr(s, "HW UBX-");
        if (hw && gps_hw == "?") {
            const char *sp = strchr(hw + 3, ' ');
            if (sp) gps_hw = String(sp + 1).substring(0, 8);
        }
        const char *mod = strstr(s, "MOD=");
        if (mod) {
            gps_mod = String(mod + 4);
            int st = gps_mod.indexOf('*');
            if (st >= 0) gps_mod = gps_mod.substring(0, st);
        }
    }
    char buf[128];
    strncpy(buf, s, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = 0;
    char *f[24];
    int n = split(buf, f, 24);
    const char *type = f[0] + 3;                 // skip "$GP" / "$GN"
    if (!strcmp(type, "RMC") && n >= 10) {
        bool ok = f[2][0] == 'A' && strlen(f[1]) >= 6 && strlen(f[9]) == 6;
        rmc_valid = ok;
        if (!ok) return;
        int hh = (f[1][0] - '0') * 10 + f[1][1] - '0', mm = (f[1][2] - '0') * 10 + f[1][3] - '0';
        int ss = (f[1][4] - '0') * 10 + f[1][5] - '0';
        int frac = (f[1][6] == '.') ? atoi(f[1] + 7) : 0;
        int dd = (f[9][0] - '0') * 10 + f[9][1] - '0', mo = (f[9][2] - '0') * 10 + f[9][3] - '0';
        int yy = (f[9][4] - '0') * 10 + f[9][5] - '0';
        rmc_epoch = (uint32_t)days_from_civil(2000 + yy, mo, dd) * 86400UL + hh * 3600 + mm * 60 + ss;
        rmc_whole = frac == 0;
        rmc_edge_n = edge_n;
        rmc_ms_after_edge = have_edge ? (micros() - edge_us) / 1000 : 0;
    } else if (!strcmp(type, "GGA") && n >= 8) {
        fixq = atoi(f[6]);
        sats = atoi(f[7]);
    }
}

// UBX-MON-VER reply: swVersion[30], hwVersion[10], extensions[30]*n
static uint8_t ubx[256];
static size_t ubx_n = 0, ubx_len = 0;

static void on_ubx() {
    if (ubx[2] != 0x0A || ubx[3] != 0x04) return;
    const uint8_t *p = ubx + 6;
    gps_sw = String((const char *)p).substring(0, 30);
    gps_hw = String((const char *)p + 30).substring(0, 10);
    for (size_t o = 40; o + 30 <= ubx_len; o += 30) {
        String ext = String((const char *)p + o).substring(0, 30);
        if (ext.startsWith("MOD=")) gps_mod = ext.substring(4);
    }
    const char *gen = gps_hw.startsWith("00040007") ? "u-blox 6 (NEO-6M)"
                    : gps_hw.startsWith("00080000") ? "u-blox M8 (NEO-M8N)"
                    : gps_hw.startsWith("00070000") ? "u-blox 7"
                    : "unknown";
    Serial.printf("# GNSS MON-VER: sw '%s' hw '%s' mod '%s' -> %s\n", gps_sw.c_str(), gps_hw.c_str(),
                  gps_mod.c_str(), gen);
}

static void gps_byte(uint8_t b) {
    // UBX frame
    if (ubx_n == 0 && b == 0xB5) { ubx[ubx_n++] = b; return; }
    if (ubx_n == 1) { if (b == 0x62) { ubx[ubx_n++] = b; return; } ubx_n = 0; }
    else if (ubx_n > 1) {
        ubx[ubx_n++] = b;
        if (ubx_n == 6) {
            ubx_len = ubx[4] | (ubx[5] << 8);
            if (ubx_len + 8 > sizeof(ubx)) ubx_n = 0;
        } else if (ubx_n > 6 && ubx_n == ubx_len + 8) {
            uint8_t a = 0, c = 0;
            for (size_t i = 2; i < ubx_n - 2; i++) { a += ubx[i]; c += a; }
            if (a == ubx[ubx_n - 2] && c == ubx[ubx_n - 1]) on_ubx();
            ubx_n = 0;
        }
        return;
    }
    // NMEA line
    if (b == '$') line_n = 0;
    if (b == '\r' || b == '\n') {
        if (line_n > 6 && line[0] == '$') { line[line_n] = 0; on_nmea(line); }
        line_n = 0;
    } else if (line_n < sizeof(line) - 1) {
        line[line_n++] = (char)b;
    }
}

static void gps_poll_version() {
    static const uint8_t mon_ver[] = {0xB5, 0x62, 0x0A, 0x04, 0x00, 0x00, 0x0E, 0x34};
    Serial1.write(mon_ver, sizeof(mon_ver));
}

static void gps_pump() {
    while (Serial1.available()) gps_byte(Serial1.read());
}

// Find the baud rate (u-blox default 9600; Meshtastic etc. may have saved another)
static void gps_begin() {
    static const uint32_t bauds[] = {9600, 38400, 115200, 57600, 4800};
    for (uint32_t b : bauds) {
        Serial1.begin(b, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
        uint32_t n0 = nmea_lines, t0 = millis();
        while (millis() - t0 < 2500 && nmea_lines - n0 < 2) gps_pump();
        if (nmea_lines - n0 >= 2) {
            Serial.printf("# GNSS NMEA at %u baud\n", (unsigned)b);
            for (int i = 0; i < 3 && gps_hw == "?"; i++) {
                gps_poll_version();
                t0 = millis();
                while (millis() - t0 < 700 && gps_hw == "?") gps_pump();
            }
            if (gps_hw == "?") Serial.println("# GNSS: chip not identified (no banner, no MON-VER reply)");
            else Serial.printf("# GNSS hw %s %s\n", gps_hw.c_str(), gps_mod.c_str());
            return;
        }
        Serial1.end();
    }
    Serial.println("# GNSS: no NMEA at any baud rate");
    Serial1.begin(9600, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
}

// ---------------------------------------------------------------- marker
static void build_packet(uint8_t *pkt, uint32_t n, bool *valid) {
    uint32_t e = 0;
    *valid = utc_of_edge(n, &e);
    pkt[0] = 'P';
    pkt[1] = 'M';
    pkt[2] = 1;                                  // format version
    pkt[3] = (*valid ? 0x01 : 0) | (fixq ? 0x02 : 0);
    memcpy(pkt + 4, &e, 4);                      // UTC unix seconds of this edge, LE
    pkt[8] = n & 0xFF;
    pkt[9] = (n >> 8) & 0xFF;
    pkt[10] = sats;
    pkt[11] = last_lat_us > 255 ? 255 : last_lat_us;   // measured on the previous marker
    uint16_t c = crc_ccitt(pkt, 12);
    pkt[12] = c >> 8;
    pkt[13] = c & 0xFF;
}

static inline bool pps_high() { return REG_READ(GPIO_IN1_REG) & (1UL << (PIN_PPS - 32)); }
static inline bool dio0_high() { return REG_READ(GPIO_IN_REG) & (1UL << PIN_DIO0); }

static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// Called ~ARM_BEFORE_US before the expected edge. Returns true if the edge was caught.
static bool catch_edge() {
    uint32_t next = edge_n + 1;
    bool valid = false, send = false;
    uint8_t pkt[PAYLOAD_LEN];
    if (radio_ok && tx_on) {
        build_packet(pkt, next, &valid);
        send = valid;                            // never put an unlabelled marker on air
    }
    if (send) {
        rf_mode(MODE_STDBY);
        rf_write(0x3F, 0x10);                    // clear FifoOverrun (also flushes the FIFO)
        rf_write_fifo(pkt, PAYLOAD_LEN);
        rf_mode(MODE_FSTX);                      // PLL locks in ~60 us
    }

    const uint32_t cps = ESP.getCpuFreqMHz();    // cycles per us
    const uint32_t spin_max = SPIN_MAX_US * cps;
    bool caught = false;
    uint32_t c_edge = 0, c_tx = 0, c_done = 0;

    SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
    portENTER_CRITICAL(&mux);
    uint32_t c0 = ESP.getCycleCount();
    // a high level now means the pulse already started: too late for this one
    if (!pps_high()) {
        while (!pps_high()) {
            if (ESP.getCycleCount() - c0 > spin_max) goto out;
        }
        c_edge = ESP.getCycleCount();
        caught = true;
        if (send) {
            GPIO.out_w1tc = 1UL << PIN_NSS;
            SPI.transfer(0x81);                  // RegOpMode <- TX
            SPI.transfer(MODE_TX);
            GPIO.out_w1ts = 1UL << PIN_NSS;
            c_tx = ESP.getCycleCount();
            while (!dio0_high()) {
                if (ESP.getCycleCount() - c_edge > 5000 * cps) break;
            }
            c_done = ESP.getCycleCount();
        }
    }
out:
    portEXIT_CRITICAL(&mux);
    SPI.endTransaction();
    if (send) rf_mode(MODE_STDBY);

    if (!caught) return false;

    uint32_t now_us = micros();
    if (have_edge) {
        uint32_t d = c_edge - edge_cc;           // cycles per GNSS second
        edge_dt_ppm = (int32_t)((int64_t)d - (int64_t)cps * 1000000) / (int32_t)cps;
    }
    edge_n = next;
    edge_cc = c_edge;
    edge_us = now_us - (ESP.getCycleCount() - c_edge) / cps;
    have_edge = true;

    char ts[24] = "-";
    uint32_t e;
    if (utc_of_edge(edge_n, &e)) fmt_utc(e, ts);
    if (send) {
        uint32_t done_us = (c_done - c_edge) / cps;
        last_spi_us = (c_tx - c_edge) / cps;
        last_lat_us = done_us > AIR_US ? done_us - AIR_US : 0;   // edge -> first preamble bit
        sent++;
        Serial.printf("$PPSM,%u,%s,%u,%u,%u,%u,%d,%u\n", (unsigned)edge_n, ts, valid, sats,
                      (unsigned)last_lat_us, (unsigned)last_spi_us, (int)edge_dt_ppm,
                      (unsigned)rmc_ms_after_edge);
    } else {
        Serial.printf("$PPSE,%u,%s,%u,%d,%s\n", (unsigned)edge_n, ts, sats, (int)edge_dt_ppm,
                      !tx_on ? "tx off" : !radio_ok ? "no radio" : "no UTC/fix");
    }
    return true;
}

// ---------------------------------------------------------------- main
static void status() {
    Serial.printf("# status: axp %d radio %d tx %d | GNSS hw '%s' %s | fix %u sats %u rmc %d whole %d"
                  " | edges %u sent %u missed %u | lat %u us spi %u us | ESP32 clock %+d ppm\n",
                  axp_ok, radio_ok, tx_on, gps_hw.c_str(), gps_mod.c_str(), fixq, sats, rmc_valid,
                  rmc_whole, (unsigned)edge_n, (unsigned)sent, (unsigned)missed, (unsigned)last_lat_us,
                  (unsigned)last_spi_us, (int)edge_dt_ppm);
}

void setup() {
    Serial.begin(115200);
    delay(200);
    Serial.println("\n# GNSS-PPS-Marker v" FW_VERSION " (" __DATE__ " " __TIME__ ")");
    Serial.println("# commands: ? status, x toggle TX, n toggle NMEA echo, v poll GNSS version");
    pinMode(PIN_PPS, INPUT);
    pinMode(PIN_DIO0, INPUT);
    power_up();
    radio_ok = radio_init();
    if (radio_ok) rf_mode(MODE_STDBY);
    gps_begin();
    status();
}

void loop() {
    gps_pump();

    while (Serial.available()) {
        switch (Serial.read()) {
            case '?': status(); break;
            case 'x': tx_on = !tx_on; Serial.printf("# TX %s\n", tx_on ? "on" : "off"); break;
            case 'n': nmea_echo = !nmea_echo; break;
            case 'v': gps_hw = "?"; gps_poll_version(); break;
        }
    }

    if (!have_edge) {
        // first edge: plain polling is enough to get the phase
        static bool prev = true;
        bool h = pps_high();
        if (h && !prev) {
            edge_us = micros();
            edge_cc = ESP.getCycleCount();
            edge_n++;
            have_edge = true;
            Serial.printf("# first PPS edge (n=%u)\n", (unsigned)edge_n);
        }
        prev = h;
        return;
    }

    uint32_t since = micros() - edge_us;
    if (since >= 1000000UL - ARM_BEFORE_US) {
        if (!catch_edge()) {
            missed++;
            have_edge = false;                   // lost the phase (no fix / pulse stopped): re-acquire
            Serial.println("# PPS edge missed: re-acquiring");
        }
    }
}
