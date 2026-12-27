/* AFHDS 2A (FlySky FS-i6X, Funkchip A7105) aus rohen I/Q-Samples dekodieren.
 * Reines C ohne ESP-Abhängigkeiten, damit derselbe Code am PC getestet werden kann.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Eingang: 16 MS/s, je 32-Bit-Wort I in Bit 0-9 und Q in Bit 10-19 (vorzeichenbehaftet), so wie
 * der ESP32-C3 sie ablegt. Der Empfangsoszillator steht 4 MHz unter dem Kanal.
 * Danach: 2 MS/s, 4 Werte je Bit (500 kbit/s). Zeiten hier zählen in diesen Werten (0,5 us). */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define AF_BYTES     38                    /* Nutzdaten ohne CRC */
#define AF_CODED     560                   /* Bits nach Hamming (7,4), mit CRC */
#define AF_SPB       4                     /* Werte je Bit */
#define AF_SYNC_BITS 32
#define AF_AFTER     ((AF_SYNC_BITS + AF_CODED) * AF_SPB) /* Kennungsanfang bis Paketende */
#define AF_HOPS      16
#define AF_CHANNELS  14
#define AF_DECIM     8                     /* Eingangssamples je Wert */

typedef struct { int16_t re, im; } af_c16;

typedef struct {
    int32_t at;      /* erster Wert der Kennung 54 75 C5 2A */
    int32_t cfo;     /* Frequenzablage, Phase je Wert, 65536 = 1 Umdrehung (30,5 Hz je Einheit) */
    int32_t quality; /* 0 bis etwa 100: wie gut die Kennung passt */
    bool inverted;   /* 1-Bits liegen unten statt oben */
} af_sync_t;

typedef struct {
    uint8_t data[AF_BYTES];
    uint8_t fixed;  /* korrigierte Bits von 560 */
    int32_t level;  /* mittlere Amplitude der Werte */
} af_packet_t;

void af_init(void);

/* n Samples zu n / 8 Werten. out darf auf iq liegen (Rückgabe: Anzahl der Werte). */
uint32_t af_frontend(const uint32_t *iq, uint32_t n, af_c16 *out);

/* Erste passende Kennung, deren Anfang in [from, to) liegt. */
bool af_sync(const af_c16 *y, uint32_t count, int32_t from, int32_t to, unsigned max_errors, af_sync_t *s);

/* Paket hinter einer gefundenen Kennung. true nur bei gültiger CRC. */
bool af_decode(const af_c16 *y, uint32_t count, const af_sync_t *s, af_packet_t *p);

/* Paket mit Präambel und Kennung zum Senden, höchstes Bit zuerst. */
#define AF_AIR_BITS (32 + AF_SYNC_BITS + AF_CODED)
void af_encode(const uint8_t data[AF_BYTES], uint8_t bits[AF_AIR_BITS / 8]);

uint16_t af_crc(const uint8_t *data, unsigned n);

/* Sprungtabelle, wie OpenI6X sie aus der Sender-ID berechnet (Paket-Byte 1 bis 4). */
void af_hop_table(const uint8_t id[4], uint8_t hop[AF_HOPS]);
/* Kanalwerte in us aus einem 0x58- oder 0x56-Paket. 0: keine Angabe. */
void af_channels(const uint8_t data[AF_BYTES], uint16_t channel[AF_CHANNELS]);
