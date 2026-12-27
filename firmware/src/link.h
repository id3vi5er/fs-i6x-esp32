/* Verbindung zu einem AFHDS-2A-Sender halten: anlernen, finden, Kanalsprüngen folgen.
 * SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "afhds2a.h"

typedef struct {
    uint8_t id[4];        /* Kennung des Senders */
    uint8_t hop[AF_HOPS]; /* seine Sprungtabelle */
} link_key_t;

typedef struct {
    uint16_t channel[AF_CHANNELS]; /* us, 1000 bis 2000; 0: noch nichts empfangen */
    int64_t heard_us;              /* letztes gültiges Paket, 0: noch keins */
    int64_t channels_us;           /* letztes Paket mit Kanalwerten */
    uint8_t quality;               /* Prozent der letzten 100 abgehörten Pakete */
    bool locked;                   /* folgt gerade den Sprüngen */
    /* Diagnose */
    unsigned packets, listened, skipped, locks;
    int32_t period_q8, cfo_hz, gain, level, fixed; /* level: Amplitude am Wandler, höchstens 511 */
    unsigned tune_us, decode_us;   /* größte gemessene Zeiten */
    unsigned replies, late, asked, confirmed; /* Antworten, zu spät, davon Rückfragen, von der Fernbedienung beantwortet */
    unsigned scans, syncs, scan_us; /* Suche: volle Fenster, gefundene Kennungen, Dauer je Fenster */
} link_state_t;
extern link_state_t link_state;

/* Messwerte für die Anzeige der Fernbedienung (Sensor-IDs in PROTOKOLL.md). Empfangsqualität und Pegel sendet der
 * C3 immer mit. Ein Wert mit gleicher id und instance wird ersetzt. false: kein Platz mehr (höchstens 5). */
bool link_sensor(uint8_t id, uint8_t instance, uint16_t value);
/* Antworten ein- oder ausschalten. Aus, wenn ein echter Empfänger an derselben Fernbedienung hängt. */
extern bool link_reply;
/* Nur zum Einmessen: Abstand der Antwort in us, und ob jede Antwort eine Rückfrage ist. */
extern int link_reply_us;
extern bool link_ask_always;

/* Kanalwerte sind verwendbar. Sonst muss die Anwendung in ihren sicheren Zustand gehen. */
bool link_alive(void);

/* Beide rufen step() laufend auf und enden, sobald es false liefert. step() muss kurz sein. */
void link_run(const link_key_t *key, bool (*step)(void));
/* Sucht einen Sender und füllt key. found_channel: wo er zuerst gehört wurde. */
bool link_learn(link_key_t *key, unsigned *found_channel, bool (*step)(void));

/* Zur Fehlersuche: einen Kanal lang us abhören und jede gefundene Kennung melden. p: NULL ohne gültige CRC. */
void link_trace(unsigned channel, int64_t us, bool (*step)(void),
                void (*report)(unsigned channel, int64_t at_q8, unsigned gain, const af_sync_t *s, const af_packet_t *p));

/* Bis zu 3 s auf ein Signal warten; danach stehen die Rohdaten an RADIO_IQ. Rückgabe: Samples. */
unsigned link_raw(unsigned channel, bool *with_sync);
