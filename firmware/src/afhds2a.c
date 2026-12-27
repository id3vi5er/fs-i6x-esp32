/* Siehe afhds2a.h.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Herkunft der Protokolldetails:
 *  - Hamming-Tabelle, CRC-Startwert, Bitreihenfolge: nepeee/TinyHawkFlyskyRx (GPL-3.0)
 *  - Sprungtabelle, Paketaufbau: OpenI6X/opentx, AFHDS2A_a7105.cpp (GPL-3.0) und DIY-Multiprotocol-TX-Module (GPL-3.0) */
#include "afhds2a.h"

#include <math.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_attr.h"
#else
#define IRAM_ATTR
#endif

#define SYNC_WORD 0x5475C52Au
#define TURN      1024  /* Tabellenschritte je Umdrehung */
#define DEVIATION 6095  /* 186 kHz als Phase je Wert, 65536 = 1 Umdrehung */

typedef struct { int32_t re, im; } c32;

static int16_t cosine[TURN]; /* Q14 */
static const uint8_t hamming[16] = {0x00, 0x0b, 0x16, 0x1d, 0x27, 0x2c, 0x31, 0x3a,
                                    0x45, 0x4e, 0x53, 0x58, 0x62, 0x69, 0x74, 0x7f};

void af_init(void) {
    for (int i = 0; i < TURN; i++) cosine[i] = (int16_t)lrintf(16384 * cosf(6.2831853f * i / TURN));
}
static inline af_c16 unit(int32_t phase) { /* 65536 = 1 Umdrehung */
    const int32_t p = (phase + 32) >> 6;
    return (af_c16){cosine[p & (TURN - 1)], cosine[(p - TURN / 4) & (TURN - 1)]};
}

/* Vier Samples summieren und dabei den Kanal von +4 MHz auf 0 schieben. Der Chip liefert das
 * Spektrum gespiegelt, deshalb wird konjugiert: Summe von conj(s[k]) * (-j)^k. Gleichspannung und
 * LO-Rest liegen genau in einer Nullstelle. */
static inline c32 block(const uint32_t *w) {
    const uint32_t flip = 0x80200, q = 0xffc00;
    const uint32_t a = w[0] ^ flip, b = w[1] ^ flip, c = w[2] ^ flip, d = w[3] ^ flip;
    const int32_t i0 = (int32_t)(a & 0x3ff) - (int32_t)(c & 0x3ff), q0 = (int32_t)(a & q) - (int32_t)(c & q);
    const int32_t i1 = (int32_t)(b & 0x3ff) - (int32_t)(d & 0x3ff), q1 = (int32_t)(b & q) - (int32_t)(d & q);
    return (c32){i0 - (q1 >> 10), -(q0 >> 10) - i1};
}

uint32_t IRAM_ATTR af_frontend(const uint32_t *iq, uint32_t n, af_c16 *out) {
    const uint32_t count = n / AF_DECIM;
    c32 before = {0, 0};
    for (uint32_t m = 0; m < count; m++, iq += AF_DECIM) {
        const c32 a = block(iq), b = block(iq + 4);
        out[m].re = (int16_t)(before.re + 2 * a.re + b.re);
        out[m].im = (int16_t)(before.im + 2 * a.im + b.im);
        before = b;
    }
    return count;
}

static inline unsigned ones(uint32_t v) {
    v -= v >> 1 & 0x55555555u;
    v = (v & 0x33333333u) + (v >> 2 & 0x33333333u);
    return ((v + (v >> 4)) & 0x0f0f0f0fu) * 0x01010101u >> 24;
}

/* Winkel von a * conj(b), 65536 = 1 Umdrehung, Fehler unter 0,3 Grad. */
static int32_t angle(af_c16 a, af_c16 b) {
    const int32_t re = (a.re * b.re + a.im * b.im) >> 4, im = (a.im * b.re - a.re * b.im) >> 4;
    const int32_t x = re < 0 ? -re : re, y = im < 0 ? -im : im;
    if (!(x | y)) return 0;
    const bool steep = y > x;
    int32_t top = steep ? x : y, bottom = steep ? y : x;
    while (top >= 1 << 16) { top >>= 1; bottom >>= 1; }
    const int32_t r = (top << 14) / bottom; /* Q14 */
    int32_t t = r * (8192 + (2847 * (16384 - r) >> 14)) >> 14; /* pi/4 r + 0,273 r (1 - r) */
    if (steep) t = 16384 - t;
    if (re < 0) t = 32768 - t;
    return im < 0 ? -t : t;
}

/* Kennung um at herum genau einpassen: Zeit, Frequenzablage und Güte. */
static bool refine(const af_c16 *y, uint32_t count, int32_t at, bool inverted, af_sync_t *s) {
    enum { REACH = 3, SPAN = AF_SYNC_BITS * AF_SPB };
    int32_t turn[SPAN + 2 * REACH];
    if (at < REACH || (uint32_t)(at + SPAN + REACH + 1) > count) return false;
    for (int k = 0; k < SPAN + 2 * REACH; k++) turn[k] = angle(y[at - REACH + k + 1], y[at - REACH + k]);
    int32_t best = INT32_MIN, total = 0;
    int place = 0;
    for (int off = 0; off <= 2 * REACH; off++) {
        int32_t match = 0, all = 0;
        for (int b = 0; b < AF_SYNC_BITS; b++) {
            const int32_t *t = turn + off + b * AF_SPB, v = t[0] + t[1] + t[2];
            match += (SYNC_WORD >> (31 - b) & 1) ? v : -v;
            all += v;
        }
        if (inverted) match = -match;
        if (match > best) {
            best = match;
            total = all;
            place = off;
        }
    }
    s->at = at - REACH + place;
    s->inverted = inverted;
    s->quality = best / (AF_SYNC_BITS * 3 * DEVIATION / 100);
    /* Die Kennung hat 15 Einsen und 17 Nullen. */
    s->cfo = (total + (inverted ? -6 : 6) * DEVIATION) / (AF_SYNC_BITS * 3);
    return s->quality >= 50;
}

bool IRAM_ATTR af_sync(const af_c16 *y, uint32_t count, int32_t from, int32_t to, unsigned max_errors, af_sync_t *s) {
    const int32_t span = (AF_SYNC_BITS - 1) * AF_SPB; /* erstes bis letztes Bit */
    uint32_t bits[AF_SPB] = {0};
    bool found = false;
    if (from < 0) from = 0;
    int32_t end = to + span;
    if (end > (int32_t)count - AF_SPB) end = (int32_t)count - AF_SPB;
    for (int32_t m = from; m < end; m++) {
        /* Drehung vom ersten zum letzten Wert eines Bits: über 0 ist eine Eins. */
        const af_c16 a = y[m + 3], b = y[m];
        uint32_t *w = &bits[m & (AF_SPB - 1)];
        *w = *w << 1 | (a.im * b.re - a.re * b.im > 0);
        if (m < from + span) continue;
        const unsigned wrong = ones(*w ^ SYNC_WORD);
        if (wrong > max_errors && wrong < AF_SYNC_BITS - max_errors) continue;
        af_sync_t t;
        if (!refine(y, count, m - span, wrong > AF_SYNC_BITS / 2, &t) || (found && t.quality <= s->quality)) continue;
        /* Die Präambel (1010...) sieht der Kennung bis auf 4 Bits ähnlich. Deshalb noch eine
         * Kennungslänge weiter nach einer besseren Stelle suchen. */
        if (!found && end > m + AF_SYNC_BITS * AF_SPB) end = m + AF_SYNC_BITS * AF_SPB;
        *s = t;
        found = true;
    }
    return found;
}

static inline c32 turned(c32 v, af_c16 r) {
    return (c32){(v.re * r.re - v.im * r.im) >> 14, (v.re * r.im + v.im * r.re) >> 14};
}
static inline int32_t power(c32 a, c32 b, c32 c) {
    const int32_t re = (a.re + b.re + c.re) >> 3, im = (a.im + b.im + c.im) >> 3;
    return (re * re + im * im) >> 6;
}

/* Jedes Bit mit seinen Nachbarn zusammen beurteilen: Bei fester Phase im Paket ist das etwa 2 dB
 * besser, als jedes Bit für sich zu betrachten. Ausgabe über 0 heißt Eins. */
static void IRAM_ATTR demodulate(const af_c16 *y, const af_sync_t *s, int32_t soft[AF_CODED], int32_t *level) {
    af_c16 rotor[2][AF_SPB], left[2][2], right[2][2];
    const int32_t dev = s->inverted ? -DEVIATION : DEVIATION;
    const int32_t step[2] = {s->cfo - dev, s->cfo + dev};
    for (int v = 0; v < 2; v++) {
        for (int j = 0; j < AF_SPB; j++) rotor[v][j] = unit(-(step[v] * (2 * j - 3)) / 2);
        for (int u = 0; u < 2; u++) {
            left[u][v] = unit(2 * (step[u] + step[v]));   /* voriges Bit u nach vorn drehen */
            right[v][u] = unit(-2 * (step[u] + step[v])); /* nächstes Bit u zurückdrehen */
        }
    }
    /* now ist Bit b, dazu das vorige und das nächste. Vor dem ersten Bit steht das Ende der Kennung. */
    c32 before[2], now[2], next[2];
    uint32_t sum = 0;
    y += s->at + (AF_SYNC_BITS - 1) * AF_SPB;
#define CORRELATE(out)                                                                        \
    for (int v = 0; v < 2; v++) {                                                             \
        int32_t re = 0, im = 0;                                                               \
        for (int j = 0; j < AF_SPB; j++) {                                                    \
            re += (y[j].re * rotor[v][j].re - y[j].im * rotor[v][j].im) >> 8;                 \
            im += (y[j].re * rotor[v][j].im + y[j].im * rotor[v][j].re) >> 8;                 \
        }                                                                                     \
        out[v] = (c32){re >> 6, im >> 6};                                                     \
    }                                                                                         \
    y += AF_SPB;
    CORRELATE(before)
    CORRELATE(now)
    for (int b = 0; b < AF_CODED; b++) {
        if (b < AF_CODED - 1) {
            CORRELATE(next)
        } else
            next[0] = next[1] = (c32){0, 0};
        int32_t best[2];
        for (int v = 0; v < 2; v++) {
            const c32 l0 = turned(before[0], left[0][v]), l1 = turned(before[1], left[1][v]);
            const c32 r0 = turned(next[0], right[v][0]), r1 = turned(next[1], right[v][1]);
            const int32_t p0 = power(l0, now[v], r0), p1 = power(l0, now[v], r1);
            const int32_t p2 = power(l1, now[v], r0), p3 = power(l1, now[v], r1);
            const int32_t a = p0 > p1 ? p0 : p1, c = p2 > p3 ? p2 : p3;
            best[v] = a > c ? a : c;
        }
        soft[b] = best[1] - best[0];
        sum += (uint32_t)(best[1] > best[0] ? best[1] : best[0]) >> 4;
        before[0] = now[0];
        before[1] = now[1];
        now[0] = next[0];
        now[1] = next[1];
    }
#undef CORRELATE
    *level = (int32_t)(sum / AF_CODED);
}

bool af_decode(const af_c16 *y, uint32_t count, const af_sync_t *s, af_packet_t *p) {
    static int32_t soft[AF_CODED];
    if (s->at < 0 || (uint32_t)(s->at + AF_AFTER) > count) return false;
    demodulate(y, s, soft, &p->level);
    uint8_t bytes[AF_BYTES + 2];
    unsigned fixed = 0;
    for (unsigned k = 0; k < 2 * sizeof(bytes); k++) {
        const int32_t *t = soft + 7 * k;
        int64_t best = INT64_MIN;
        unsigned pick = 0, hard = 0;
        for (unsigned j = 0; j < 7; j++) hard |= (unsigned)(t[j] > 0) << (6 - j);
        for (unsigned d = 0; d < 16; d++) {
            int64_t sum = 0;
            if (hamming[d] == hard) { pick = d; break; }
            for (unsigned j = 0; j < 7; j++) sum += hamming[d] >> (6 - j) & 1 ? t[j] : -t[j];
            if (sum > best) {
                best = sum;
                pick = d;
            }
        }
        fixed += ones(hamming[pick] ^ hard);
        if (k & 1)
            bytes[k / 2] |= (uint8_t)pick;
        else
            bytes[k / 2] = (uint8_t)(pick << 4);
    }
    memcpy(p->data, bytes, AF_BYTES);
    p->fixed = (uint8_t)(fixed > 255 ? 255 : fixed);
    return af_crc(bytes, AF_BYTES) == (bytes[AF_BYTES] << 8 | bytes[AF_BYTES + 1]);
}

void af_encode(const uint8_t data[AF_BYTES], uint8_t bits[AF_AIR_BITS / 8]) {
    static const uint8_t head[8] = {0xaa, 0xaa, 0xaa, 0xaa, SYNC_WORD >> 24, SYNC_WORD >> 16 & 255, SYNC_WORD >> 8 & 255, SYNC_WORD & 255};
    const uint16_t crc = af_crc(data, AF_BYTES);
    memset(bits, 0, AF_AIR_BITS / 8);
    memcpy(bits, head, sizeof(head));
    unsigned at = 8 * sizeof(head);
    for (unsigned k = 0; k < 2 * (AF_BYTES + 2); k++) {
        const uint8_t byte = k / 2 < AF_BYTES ? data[k / 2] : k / 2 == AF_BYTES ? crc >> 8 : crc & 255;
        const uint8_t code = hamming[k & 1 ? byte & 15 : byte >> 4];
        for (int j = 6; j >= 0; j--, at++) bits[at / 8] |= (uint8_t)((code >> j & 1) << (7 - at % 8));
    }
}

uint16_t af_crc(const uint8_t *data, unsigned n) {
    uint16_t crc = 0x1d0f;
    while (n--) {
        crc ^= (uint16_t)(*data++ << 8);
        for (int b = 0; b < 8; b++) crc = (uint16_t)(crc & 0x8000 ? crc << 1 ^ 0x1021 : crc << 1);
    }
    return crc;
}

void af_hop_table(const uint8_t id[4], uint8_t hop[AF_HOPS]) {
    uint32_t rnd = id[0] | id[1] << 8 | id[2] << 16 | (uint32_t)id[3] << 24;
    for (unsigned k = 0; k < AF_HOPS;) {
        const unsigned band = ((k << 1 | (k >> 1 & 1)) + id[3]) & 3;
        rnd = rnd * 0x0019660Du + 0x3C6EF35Fu;
        const int next = (int)(band * 41 + 1 + (rnd >> k) % 41);
        unsigned i = 0;
        while (i < k && (next > hop[i] ? next - hop[i] : hop[i] - next) >= 5) i++;
        if (i == k) hop[k++] = (uint8_t)next;
    }
}

void af_channels(const uint8_t data[AF_BYTES], uint16_t channel[AF_CHANNELS]) {
    for (unsigned c = 0; c < AF_CHANNELS; c++) {
        const uint16_t v = data[9 + 2 * c] | (data[10 + 2 * c] & 0x0f) << 8;
        channel[c] = v == 0xfff ? 0 : v;
    }
}
